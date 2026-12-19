#!/usr/bin/env python3
# Escort: robot vedie cloveka do ciela. Ide cez Nav2 (akcia navigate_to_pose) a
# cloveka za sebou sleduje z TF agent_<id>, ktore publikuje dynamic_obstacle_predictor.
#
#   wait  -> caka, kym niekto nestoji/neide do acquire_radius od robota aspon
#            confirm_time; toho bude viest
#   lead  -> ide do ciela (parameter goal "x,y,yaw" v ramci goal_frame). Viac bodov oddelenych
#            medzerou ("4,0 4,4 0,4 0,0") prejde postupne; bod bez yaw je natoceny
#            k dalsiemu bodu (posledny v smere prichodu)
#   pause -> clovek je dalej nez max_gap alebo ho lost_after nevidno: robot zrusi
#            ciel a stoji, kym nie je clovek blizsie nez resume_gap
#   done  -> robot je v poslednom bode
# Clovek sa drzi podla ID. Ked jeho ID zmizne (predictor ho prehodi na novu stopu),
# prijme agenta najblizsie k poslednej polohe cloveka do gate_radius + gate_growth * cas
# od straty (najviac max_gate), alebo agenta za robotom do behind_radius.
# lost_after je par sekund: clovek tesne za robotom sa vo dverach zlieva so zarubnou a
# predictor ho strati. Keby robot hned zastal, clovek zastane vo dverach a uz sa
# neodlisi; robot preto ide dalej, kym clovek z dveri nevyjde.
# Stojaceho cloveka pri stene predictor casto nepublikuje. Ked ho robot pri cakani
# nevidi blind_wait s, pohne sa dalej (a po lost_after znova zastane): clovek, ktory
# ide za nim, sa pohybom zase ukaze.
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

WAIT, LEAD, PAUSE, DONE = 'wait', 'lead', 'pause', 'done'


class Escort(Node):
    def __init__(self):
        super().__init__('escort')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.goals = self.parse_goals(p('goal', '-1.929,2.481,3.008'))
        self.goal_index = 0
        self.acquire_radius = p('acquire_radius', 2.5)
        self.confirm_time = p('confirm_time', 1.0)
        self.max_gap = p('max_gap', 2.5)
        self.resume_gap = p('resume_gap', 1.8)
        self.lost_after = p('lost_after', 3.0)
        self.behind_radius = p('behind_radius', 2.0)
        self.blind_wait = p('blind_wait', 6.0)
        self.fresh_age = p('fresh_age', 0.5)
        self.gate_radius = p('gate_radius', 0.8)
        self.gate_growth = p('gate_growth', 1.0)
        self.max_gate = p('max_gate', 2.5)
        self.tf_prefix = p('agent_tf_prefix', 'agent_')
        self.frame = p('frame', 'odom')
        self.goal_frame = p('goal_frame', self.frame)

        self.state = WAIT
        self.robot = None
        self.heading = (1.0, 0.0)
        self.agents = {}
        self.target = None
        self.person = None
        self.candidate = None
        self.goal_handle = None
        self.goal_seq = 0
        self.state_since = 0.0

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_timer(0.2, self.update)

    @staticmethod
    def parse_goals(text):
        points = [[float(v) for v in item.split(',')] for item in text.split()]
        goals = []
        for i, pt in enumerate(points):
            if len(pt) == 3:
                goals.append(tuple(pt))
                continue
            a, b = (pt, points[i + 1]) if i + 1 < len(points) else (points[i - 1] if i else pt, pt)
            goals.append((pt[0], pt[1], math.atan2(b[1] - a[1], b[0] - a[0])))
        return goals

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.robot = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.heading = (math.cos(yaw), math.sin(yaw))

    def on_tf(self, msg):
        now = self.now()
        for tr in msg.transforms:
            if tr.header.frame_id == self.frame and tr.child_frame_id.startswith(self.tf_prefix):
                t = tr.transform.translation
                self.agents[tr.child_frame_id[len(self.tf_prefix):]] = (now, t.x, t.y)

    def track(self, fresh, now):
        """Aktualizuje self.person (t, x, y); vrati True, ak cloveka prave vidi."""
        if self.target in fresh:
            self.person = fresh[self.target]
            return True
        lost = now - self.person[0]
        gate = min(self.gate_radius + self.gate_growth * lost, self.max_gate)
        near = []
        for k, (_, x, y) in fresh.items():
            dx, dy = x - self.robot[0], y - self.robot[1]
            behind = dx * self.heading[0] + dy * self.heading[1] < 0
            d = math.dist((x, y), self.person[1:])
            if d < gate or (behind and math.hypot(dx, dy) < self.behind_radius):
                near.append((d, k))
        if not near:
            return False
        aid = min(near)[1]
        self.get_logger().info(f'person agent_{self.target} -> agent_{aid} '
                               f'({min(near)[0]:.2f} m from last position)')
        self.target = aid
        self.person = fresh[aid]
        return True

    def update(self):
        if self.robot is None or self.state == DONE:
            return
        now = self.now()
        fresh = {k: v for k, v in self.agents.items() if now - v[0] < self.fresh_age}

        if self.state == WAIT:
            near = [(math.dist(self.robot, v[1:]), k) for k, v in fresh.items()]
            near = [n for n in near if n[0] < self.acquire_radius]
            if not near:
                self.candidate = None
                return
            aid = min(near)[1]
            if self.candidate is None or self.candidate[0] != aid:
                self.candidate = (aid, now)
                return
            if now - self.candidate[1] < self.confirm_time:
                return
            self.target = aid
            self.person = fresh[aid]
            self.get_logger().info(f'leading agent_{aid} through {len(self.goals)} point(s)')
            self.lead(now)
            return

        seen = self.track(fresh, now)
        gap = math.dist(self.robot, self.person[1:])
        unseen = now - max(self.person[0], self.state_since)
        if self.state == LEAD:
            if not seen and unseen > self.lost_after:
                self.pause('person not visible', now)
            elif seen and gap > self.max_gap:
                self.pause(f'person {gap:.1f} m behind', now)
        elif self.state == PAUSE:
            if seen and gap < self.resume_gap:
                self.get_logger().info(f'person {gap:.1f} m behind, continuing')
                self.lead(now)
            elif not seen and unseen > self.blind_wait:
                self.get_logger().info(f'person not visible for {unseen:.0f} s, moving on')
                self.lead(now)

    def lead(self, now):
        self.state = LEAD
        self.state_since = now
        self.send_goal()

    def pause(self, why, now):
        self.get_logger().info(f'waiting: {why}')
        self.state = PAUSE
        self.state_since = now
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def send_goal(self):
        if not self.nav.server_is_ready():
            self.get_logger().warn('navigate_to_pose not available yet')
            self.state = WAIT
            return
        x, y, yaw = self.goals[self.goal_index]
        self.get_logger().info(f'goal {self.goal_index + 1}/{len(self.goals)}: {x:.2f}, {y:.2f}')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.goal_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_seq += 1
        seq = self.goal_seq
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_accepted(f, seq))

    def on_accepted(self, future, seq):
        handle = future.result()
        if seq != self.goal_seq or self.state != LEAD:
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().warn('goal rejected')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_result(self, future, seq):
        if seq != self.goal_seq or self.state != LEAD:
            return
        self.goal_handle = None
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.goal_index += 1
            if self.goal_index < len(self.goals):
                self.send_goal()
                return
            self.get_logger().info('goal reached')
            self.state = DONE
        else:
            # Nav2 to vzdal (napr. TEB recovery): skusi znova
            self.get_logger().warn(f'navigation ended with status {future.result().status}, retrying')
            self.send_goal()


def main():
    rclpy.init()
    try:
        rclpy.spin(Escort())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
