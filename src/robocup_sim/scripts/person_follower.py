#!/usr/bin/env python3
# Robot nasleduje jedneho konkretneho cloveka. Ludi berie z TF agent_<id>, ktore
# publikuje dynamic_obstacle_predictor pre kazdu pohybujucu sa stopu, a Nav2 posiela
# ciele na /goal_pose (bt_navigator novym cielom nahradi predosly).
#
#   idle   -> vyberie najblizsieho agenta do acquire_radius od robota
#   track  -> drzi sa jeho ID; ciel na spojnici s robotom tak, aby predok robota
#             (robot_front od stredu) bol follow_distance od cloveka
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
#             ciela), robot stop_wait s caka a prijme len agenta do near_radius,
#             potom hlada normalne
#   search -> na mieste odhadu ho nevidi: otocka na mieste (Nav2 spin)
#   po give_up_after bez cloveka -> idle
import math

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

IDLE, TRACK, LOST, SEARCH = 'idle', 'track', 'lost', 'search'


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.follow_distance = p('follow_distance', 0.5)
        self.robot_front = p('robot_front', 0.28)
        self.tolerance = p('tolerance', 0.15)
        self.min_goal_shift = p('min_goal_shift', 0.1)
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
        self.last_goal = None
        self.moved = None
        self.spin_handle = None
        self.ignored = set()
        self.lost_speed = 0.0

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.spin = ActionClient(self, Spin, 'spin')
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
                self.target = None
                self.state = IDLE
                return
            if self.state == LOST and self.lost_speed >= self.stop_speed and self.pursuit_done(now):
                self.state = SEARCH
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
            gx, gy, yaw = x, y, math.atan2(y - self.robot[1], x - self.robot[0])
        self.get_logger().info(f'agent_{self.target} lost at ({x:.2f}, {y:.2f}), '
                               f'pursuing to ({gx:.2f}, {gy:.2f})')
        self.pursuit = (gx, gy)
        self.moved = (now, *self.robot)
        self.send_goal(gx, gy, yaw)

    def pursuit_done(self, now):
        if math.dist(self.robot, self.pursuit) < 0.5:
            return True
        if math.dist(self.robot, self.moved[1:]) > 0.1:
            self.moved = (now, *self.robot)
            return False
        return now - self.moved[0] > 3.0

    def follow(self, x, y):
        dx, dy = x - self.robot[0], y - self.robot[1]
        dist = math.hypot(dx, dy)
        behind = self.follow_distance + self.robot_front
        if dist < behind + self.tolerance:
            return
        gx = x - behind * dx / dist
        gy = y - behind * dy / dist
        if self.last_goal and math.dist((gx, gy), self.last_goal) < self.min_goal_shift:
            return
        self.send_goal(gx, gy, math.atan2(dy, dx))

    def send_goal(self, gx, gy, yaw):
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(goal)
        self.last_goal = (gx, gy)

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
