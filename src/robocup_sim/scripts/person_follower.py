#!/usr/bin/env python3
# Robot nasleduje jedneho konkretneho cloveka. Ludi berie z TF agent_<id>, ktore
# publikuje dynamic_obstacle_predictor pre kazdu pohybujucu sa stopu.
#
# Kym ho vidi, posiela jeho stopu (kade presiel) priamo controlleru (akcia follow_path),
# bez globalneho planu: ten pri kazdom novom cieli zastavoval a cloveka vo dverach bral ako
# zavretu cestu. Ked ho strati, ide na miesto odhadu cez navigate_to_pose.
# Medzera follow_distance je medzi predkom robota a telom cloveka (person_radius od stredu).
# Koniec cesty je o goal_tolerance blizsie, lebo controller konci uz v tejto vzdialenosti.
# Kym clovek ide, je koniec este o moving_lead blizsie, aby robot pri kazdom cieli nebrzdil,
# a medzeru drzi rychlost: rychlost cloveka + speed_gain * (medzera - moving_distance),
# poslana ako /speed_limit (Nav2). Pri zastaveni a strate sa limit zrusi.
#
#   idle   -> vyberie najblizsieho agenta do acquire_radius od robota
#   track  -> drzi sa jeho ID a ide po jeho stope; ak clovek stoji a robot je pri nom,
#             zastavi
#   lost   -> agent zmizol (napr. za dverami): ciel tam, kam clovek podla poslednej
#             rychlosti dosiel za pursuit_time; noveho agenta prijme len blizko tohto
#             odhadu (gate_radius + gate_growth * rychlost cloveka * cas od straty),
#             falosne stopy inde
#             ignoruje
#             agent, ktory naraz skoci dalej, nez clovek dojde (jump_gate +
#             max_speed * dt; predictor niekedy prehodi ID na stenu, s ktorou sa
#             clovek vo dverach zlial), sa berie ako strateny a jeho ID sa ignoruje
#             rychlost cloveka sa berie z poslednej 1 s stopy a je orezana na
#             max_person_speed, bod prenasledovania je najviac max_pursuit od
#             poslednej polohy; noveho agenta prijme len pred clovekom v smere jeho
#             pohybu (alebo do near_radius od poslednej polohy)
#             ak clovek pred stratou stal (< stop_speed za 1.5 s, napr. dosiel do
#             ciela), robot zastane pred nim v odstupe follow_distance,
#             stop_wait s caka a prijme len agenta do near_radius,
#             potom hlada normalne
#   search -> na mieste odhadu ho nevidi: otocka na mieste (Nav2 spin)
#   po give_up_after bez cloveka -> idle
import math

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose, Spin
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

IDLE, TRACK, LOST, SEARCH = 'idle', 'track', 'lost', 'search'


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.follow_distance = p('follow_distance', 0.4)
        self.robot_front = p('robot_front', 0.28)
        self.person_radius = p('person_radius', 0.2)
        self.goal_tolerance = p('goal_tolerance', 0.2)
        self.tolerance = p('tolerance', 0.1)
        self.latency = p('latency', 0.1)
        self.moving_lead = p('moving_lead', 0.05)
        self.moving_distance = p('moving_distance', 0.5)
        self.speed_gain = p('speed_gain', 1.5)
        self.min_speed = p('min_speed', 0.2)
        self.robot_max_speed = p('robot_max_speed', 1.0)
        self.controller_id = p('controller_id', 'FollowPath')
        self.goal_checker_id = p('goal_checker_id', 'general_goal_checker')
        self.acquire_radius = p('acquire_radius', 3.0)
        self.lost_after = p('lost_after', 0.5)
        self.gate_radius = p('gate_radius', 1.0)
        self.gate_growth = p('gate_growth', 1.5)
        self.max_gate = p('max_gate', 4.0)
        self.jump_gate = p('jump_gate', 0.8)
        self.max_speed = p('max_speed', 1.5)
        self.max_person_speed = p('max_person_speed', 1.3)
        self.max_pursuit = p('max_pursuit', 1.0)
        self.near_radius = p('near_radius', 0.8)
        self.stop_speed = p('stop_speed', 0.1)
        self.stop_wait = p('stop_wait', 4.0)
        self.pursuit_time = p('pursuit_time', 1.5)
        self.give_up_after = p('give_up_after', 20.0)
        self.tf_prefix = p('agent_tf_prefix', 'agent_')
        self.frame = p('frame', 'odom')

        self.state = IDLE
        self.robot = None
        self.agents = {}
        self.target = None
        self.history = []
        self.lost_since = None
        self.pursuit = None
        self.moved = None
        self.trail = []
        self.drive = None
        self.handles = {}
        self.spin_handle = None
        self.ignored = set()
        self.lost_speed = 0.0

        self.drives = {'path': ActionClient(self, FollowPath, 'follow_path'),
                       'nav': ActionClient(self, NavigateToPose, 'navigate_to_pose')}
        self.spin = ActionClient(self, Spin, 'spin')
        self.limit_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_timer(0.2, self.update)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.robot = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_tf(self, msg):
        now = self.now()
        for tr in msg.transforms:
            if tr.header.frame_id == self.frame and tr.child_frame_id.startswith(self.tf_prefix):
                t = tr.transform.translation
                self.agents[tr.child_frame_id[len(self.tf_prefix):]] = (now, t.x, t.y)

    def velocity(self, window=1.0):
        if len(self.history) < 2:
            return 0.0, 0.0
        t1, x1, y1 = self.history[-1]
        t0, x0, y0 = next(h for h in self.history if t1 - h[0] <= window)
        dt = t1 - t0
        if dt < 0.25:
            return (0.0, 0.0) if window >= 1.0 else self.velocity(1.0)
        vx, vy = (x1 - x0) / dt, (y1 - y0) / dt
        speed = math.hypot(vx, vy)
        if speed > self.max_person_speed:
            vx, vy = vx * self.max_person_speed / speed, vy * self.max_person_speed / speed
        return vx, vy

    def predicted(self, now):
        t, x, y = self.history[-1]
        vx, vy = self.velocity()
        dt = min(now - t, 3.0)
        return x + vx * dt, y + vy * dt

    def set_target(self, aid, state):
        if aid != self.target:
            self.get_logger().info(f'{state}: following agent_{aid}')
        self.target = aid
        self.history = []
        self.trail = []
        self.state = state

    def update(self):
        if self.robot is None:
            return
        now = self.now()
        fresh = {k: v for k, v in self.agents.items()
                 if now - v[0] < self.lost_after and k not in self.ignored}

        if self.target in fresh and self.history:
            t, x, y = fresh[self.target]
            t0 = self.history[-1][0]
            px, py = self.predicted(t)
            jump = math.hypot(x - px, y - py)
            if t > t0 and jump > self.jump_gate + self.max_speed * (t - t0):
                self.get_logger().info(f'agent_{self.target} jumped {jump:.2f} m to '
                                       f'({x:.2f}, {y:.2f}), ignoring it')
                self.ignored.add(self.target)
                del fresh[self.target]

        if self.target in fresh:
            t, x, y = fresh[self.target]
            if not self.history or t > self.history[-1][0]:
                self.history = (self.history + [(t, x, y)])[-30:]
            if self.state != TRACK:
                self.get_logger().info(f'agent_{self.target} back, tracking')
                self.stop_spin()
                self.state = TRACK
            self.follow(x, y)
            return

        if self.state == TRACK and not self.history:
            self.target = None
            self.state = IDLE
            return
        if self.state == TRACK:
            self.state = LOST
            self.lost_since = now
            self.start_pursuit(now)
            return

        if self.state in (LOST, SEARCH):
            if self.lost_speed < self.stop_speed and now - self.lost_since > self.stop_wait:
                # cakal, clovek sa neobjavil: asi predsa sel dalej, hladaj normalne
                self.lost_speed = self.stop_speed
            cand = self.gated(fresh, now)
            if cand is not None:
                self.stop_spin()
                self.set_target(cand, TRACK)
                return
            if now - self.lost_since > self.give_up_after:
                self.get_logger().info('person lost, giving up')
                self.stop_spin()
                self.ignored.clear()
                self.stop_drive()
                self.target = None
                self.state = IDLE
                return
            if self.state == LOST and self.lost_speed >= self.stop_speed and self.pursuit_done(now):
                self.state = SEARCH
                self.stop_drive()
                self.start_spin()
            return

        near = [(math.dist(self.robot, v[1:]), k) for k, v in fresh.items()]
        near = [n for n in near if n[0] < self.acquire_radius]
        if near:
            self.set_target(min(near)[1], TRACK)

    def gated(self, fresh, now):
        px, py = self.predicted(now)
        _, lx, ly = self.history[-1]
        vx, vy = self.velocity()
        speed = math.hypot(vx, vy)
        # oblast rastie tak rychlo, ako mohol clovek ist, nie pevnou rychlostou: inak
        # robot prevezme stopu daleko pred pomalym clovekom a predbehne ho
        growth = max(self.gate_growth * self.lost_speed, 0.3)
        gate = min(self.gate_radius + growth * (now - self.lost_since), self.max_gate)
        if self.lost_speed < self.stop_speed:
            gate = self.near_radius
        best = None
        for k, (_, x, y) in fresh.items():
            d = math.hypot(x - px, y - py)
            if d >= gate:
                continue
            ahead = (x - lx) * vx + (y - ly) * vy
            if speed > 0.2 and ahead < 0 and math.hypot(x - lx, y - ly) > self.near_radius:
                continue
            if best is None or d < best[0]:
                best = (d, k)
        return None if best is None else best[1]

    def start_pursuit(self, now):
        t, x, y = self.history[-1]
        # smer z poslednej pol sekundy: clovek, ktory za dverami zaboci, uz zabacal
        vx, vy = self.velocity(0.5)
        speed = math.hypot(vx, vy)
        self.lost_speed = math.hypot(*self.velocity(1.5))
        if speed > 0.1:
            step = min(speed * self.pursuit_time, self.max_pursuit)
            gx, gy, yaw = x + vx / speed * step, y + vy / speed * step, math.atan2(vy, vx)
        else:
            yaw = math.atan2(y - self.robot[1], x - self.robot[0])
            stand = min(self.robot_front + self.person_radius + self.follow_distance,
                        math.dist(self.robot, (x, y)))
            gx, gy = x - stand * math.cos(yaw), y - stand * math.sin(yaw)
        self.get_logger().info(f'agent_{self.target} lost at ({x:.2f}, {y:.2f}), '
                               f'pursuing to ({gx:.2f}, {gy:.2f})')
        self.pursuit = (gx, gy)
        self.moved = (now, *self.robot)
        if math.dist(self.robot, self.pursuit) < self.goal_tolerance:
            self.stop_drive()
            return
        self.send_goal(gx, gy, yaw)

    def pursuit_done(self, now):
        if math.dist(self.robot, self.pursuit) < 0.5:
            return True
        if math.dist(self.robot, self.moved[1:]) > 0.1:
            self.moved = (now, *self.robot)
            return False
        return now - self.moved[0] > 3.0

    def follow(self, x, y):
        if not self.trail or math.dist(self.trail[-1], (x, y)) > 0.1:
            self.trail = (self.trail + [(x, y)])[-200:]
        vx, vy = self.velocity(0.4)
        moving = math.hypot(*self.velocity()) > self.stop_speed
        body = self.robot_front + self.person_radius
        gap = math.dist(self.robot, (x, y)) - body
        if not moving and gap < self.follow_distance + self.tolerance:
            self.stop_drive()
            return
        # kde je clovek teraz: poloha z predictora je o latency starsia
        end = (x + vx * self.latency, y + vy * self.latency)
        stand = body + self.follow_distance - self.goal_tolerance
        path = self.path_to(end, stand - self.moving_lead if moving else stand)
        if path is None:
            return
        gap = math.dist(self.robot, end) - body
        self.limit_speed(math.hypot(vx, vy) + self.speed_gain * (gap - self.moving_distance))
        goal = FollowPath.Goal(controller_id=self.controller_id,
                               goal_checker_id=self.goal_checker_id)
        goal.path = Path(poses=[self.pose(*q) for q in path])
        goal.path.header = goal.path.poses[0].header
        self.send_drive('path', goal)

    def path_to(self, end, stand):
        """Od robota na stopu cloveka a po nej az stand pred bod end."""
        near = [i for i, q in enumerate(self.trail) if math.dist(q, self.robot) < 0.5]
        first = near[-1] if near else min(range(len(self.trail)),
                                          key=lambda i: math.dist(self.trail[i], self.robot))
        points = [self.robot] + self.trail[first + 1:] + [end]
        while len(points) > 1:
            (x0, y0), (x1, y1) = points[-2:]
            step = math.dist((x0, y0), (x1, y1))
            if step > stand:
                k = (step - stand) / step
                points[-1] = (x0 + (x1 - x0) * k, y0 + (y1 - y0) * k)
                break
            stand -= step
            points.pop()
        if len(points) < 2:
            return None
        out = []
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            n = max(1, math.ceil(math.dist((x0, y0), (x1, y1)) / 0.05))
            yaw = math.atan2(y1 - y0, x1 - x0)
            out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, yaw) for k in range(n)]
        return out + [(*points[-1], out[-1][2])]

    def pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def send_goal(self, gx, gy, yaw):
        self.send_drive('nav', NavigateToPose.Goal(pose=self.pose(gx, gy, yaw)))

    def send_drive(self, kind, goal):
        if not self.drives[kind].server_is_ready():
            return
        if self.drive != kind:
            self.stop_drive()
            self.drive = kind
        self.drives[kind].send_goal_async(goal).add_done_callback(
            lambda future: self.on_drive_accepted(kind, future.result()))

    def on_drive_accepted(self, kind, handle):
        if not handle.accepted:
            return
        if self.drive == kind:
            self.handles[kind] = handle
        else:
            handle.cancel_goal_async()

    def limit_speed(self, speed):
        """Limit pre controller [m/s]; od robot_max_speed vyssie ziadny (0)."""
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.speed_limit = 0.0 if speed >= self.robot_max_speed else max(speed, self.min_speed)
        self.limit_pub.publish(msg)

    def stop_drive(self):
        self.limit_speed(self.robot_max_speed)
        self.drive = None
        for handle in self.handles.values():
            handle.cancel_goal_async()
        self.handles = {}

    def start_spin(self):
        if not self.spin.server_is_ready():
            self.get_logger().warn('spin action not available, waiting in place')
            return
        self.get_logger().info('searching: spinning in place')
        goal = Spin.Goal(target_yaw=2 * math.pi, time_allowance=Duration(sec=20))
        self.spin.send_goal_async(goal).add_done_callback(self.on_spin_accepted)

    def on_spin_accepted(self, future):
        handle = future.result()
        self.spin_handle = handle if handle.accepted else None
        if self.state != SEARCH:
            self.stop_spin()

    def stop_spin(self):
        if self.spin_handle is not None:
            self.spin_handle.cancel_goal_async()
            self.spin_handle = None


def main():
    rclpy.init()
    try:
        rclpy.spin(PersonFollower())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
