#!/usr/bin/env python3
import threading
import time
import uuid

import rclpy
import roslibpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

SUFFIX = ['s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2']
URDF = {
    'right': ['torso_right_upper_shoulder', 'right_upper_shoulder_lower_shoulder',
              'right_lower_shoulder_upper_elbow', 'right_upper_elbow_lower_elbow',
              'right_lower_elbow_upper_forearm', 'right_upper_forearm_lower_forearm',
              'right_lower_forearm_wrist'],
    'left': ['torso_left_upper_shoulder', 'left_upper_shoulder_lower_shoulder',
             'left_lower_shoulder_upper_elbow', 'left_upper_elbow_lower_elbow',
             'left_lower_elbow_upper_forearm', 'left_upper_forearm_lower_forearm',
             'left_lower_forearm_wrist'],
}
URDF_TO_REAL, REAL_TO_URDF = {}, {}
for side, names in URDF.items():
    for suf, urdf in zip(SUFFIX, names):
        URDF_TO_REAL[urdf] = f'{side}_{suf}'
        REAL_TO_URDF[f'{side}_{suf}'] = urdf

REAL_TO_URDF['head_pan'] = 'torso_head'
REAL_TO_URDF['l_gripper_l_finger_joint'] = 'l_gripper_l_finger_joint'
REAL_TO_URDF['r_gripper_l_finger_joint'] = 'r_gripper_l_finger_joint'

ZERO = {'secs': 0, 'nsecs': 0}


class BaxterBridge(Node):
    def __init__(self):
        super().__init__('baxter_bridge')
        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 9090)
        self.declare_parameter('max_start_error', 0.15)
        self.max_start_error = self.get_parameter('max_start_error').value
        self.declare_parameter('extra_joints', '')
        self.extra = [j for j in self.get_parameter('extra_joints').value.split(',') if j]

        self.lock = threading.Lock()
        self.state = {}
        self.pending = {}
        self.cb = ReentrantCallbackGroup()

        self.ros1 = roslibpy.Ros(host=self.get_parameter('host').value,
                                 port=self.get_parameter('port').value)
        self.ros1.run(timeout=10)
        self.get_logger().info('conectado a rosbridge')

        js = roslibpy.Topic(self.ros1, '/robot/joint_states', 'sensor_msgs/JointState')
        js.subscribe(self.on_real_js)
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(0.02, self.publish_js)

        self.topics, self.servers = {}, []
        for side in ('right', 'left'):
            base = f'/robot/limb/{side}/follow_joint_trajectory'
            goal_t = roslibpy.Topic(self.ros1, base + '/goal',
                                    'control_msgs/FollowJointTrajectoryActionGoal')
            cancel_t = roslibpy.Topic(self.ros1, base + '/cancel', 'actionlib_msgs/GoalID')
            res_t = roslibpy.Topic(self.ros1, base + '/result',
                                   'control_msgs/FollowJointTrajectoryActionResult')
            goal_t.advertise()
            cancel_t.advertise()
            res_t.subscribe(self.on_real_result)
            self.topics[side] = (goal_t, cancel_t)
            self.servers.append(ActionServer(
                self, FollowJointTrajectory,
                f'/{side}_arm_controller/follow_joint_trajectory',
                execute_callback=lambda gh, s=side: self.execute(gh, s),
                goal_callback=lambda req, s=side: self.on_goal(req, s),
                cancel_callback=lambda gh: CancelResponse.ACCEPT,
                callback_group=self.cb))

    def on_real_js(self, m):
        upd = {REAL_TO_URDF[n]: p for n, p in zip(m['name'], m['position'])
               if n in REAL_TO_URDF}
        if upd:
            with self.lock:
                self.state.update(upd)

    def publish_js(self):
        with self.lock:
            if not self.state:
                return
            names = list(self.state)
            pos = [self.state[n] for n in names]
            for n in self.extra:
                if n not in self.state:
                    names.append(n)
                    pos.append(0.0)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = names, pos
        self.js_pub.publish(msg)

    def on_real_result(self, m):
        gid = m['status']['goal_id']['id']
        with self.lock:
            entry = self.pending.get(gid)
        if entry:
            entry['result'] = m
            entry['event'].set()

    def on_goal(self, req, side):
        t = req.trajectory
        ok = set(t.joint_names) == set(URDF[side]) and len(t.points) > 0
        if not ok:
            self.get_logger().error(f'goal rechazado para {side}: joints o puntos invalidos')
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    def execute(self, gh, side):
        traj = gh.request.trajectory
        names = list(traj.joint_names)
        result = FollowJointTrajectory.Result()
        goal_t, cancel_t = self.topics[side]

        with self.lock:
            cur = dict(self.state)
        err = max(abs(p - cur.get(n, float('inf')))
                  for n, p in zip(names, traj.points[0].positions))
        if err > self.max_start_error:
            msg = f'el primer punto esta a {err:.3f} rad de la pose real, se aborta'
            self.get_logger().error(msg)
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = msg
            gh.abort()
            return result

        points = [{'positions': list(p.positions),
                   'time_from_start': {'secs': p.time_from_start.sec,
                                       'nsecs': p.time_from_start.nanosec}}
                  for p in traj.points]
        gid = f'ros2_{side}_{uuid.uuid4().hex[:12]}'
        entry = {'event': threading.Event(), 'result': None}
        with self.lock:
            self.pending[gid] = entry

        goal_t.publish(roslibpy.Message({
            'header': {'stamp': ZERO, 'frame_id': ''},
            'goal_id': {'stamp': ZERO, 'id': gid},
            'goal': {'trajectory': {
                'header': {'stamp': ZERO, 'frame_id': ''},
                'joint_names': [URDF_TO_REAL[n] for n in names],
                'points': points}}}))
        self.get_logger().info(f'goal {gid} enviado ({len(points)} puntos)')

        end = traj.points[-1].time_from_start
        timeout = end.sec + end.nanosec * 1e-9 + 10.0
        t0 = time.time()
        try:
            while not entry['event'].wait(0.1):
                stop = gh.is_cancel_requested
                if stop or time.time() - t0 > timeout:
                    cancel_t.publish(roslibpy.Message({'stamp': ZERO, 'id': gid}))
                    if stop:
                        gh.canceled()
                    else:
                        gh.abort()
                    return result
            m = entry['result']
            code = m['result']['error_code']
            if m['status']['status'] == 3 and code == 0:
                gh.succeed()
            else:
                self.get_logger().error(f'fallo en el robot, error_code {code}')
                gh.abort()
            result.error_code = code
            return result
        finally:
            with self.lock:
                self.pending.pop(gid, None)


def main():
    rclpy.init()
    node = BaxterBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.ros1.terminate()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

