"""Sim reset service: /maze_sim/reset stops the team, teleports it to spawn, releases it."""

import json
import math
import time
import uuid

import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Pose
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from std_srvs.srv import Trigger

STOP_SETTLE_SECONDS = 0.5   # every solver sends a zero Twist and stands still
SET_POSE_TIMEOUT_SECONDS = 2.0
# Whole reset, wall clock: the backend gives up after 10 s.
TOTAL_DEADLINE_SECONDS = 8.0


class SimReset(Node):
    def __init__(self):
        super().__init__('sim_reset')
        self.declare_parameter('world_name', 'mbot2_seed7_maze')
        self.declare_parameter('robot_names', ['mbot1'])
        self.declare_parameter('spawn_x', [0.0])
        self.declare_parameter('spawn_y', [0.0])
        self.declare_parameter('spawn_yaw', [0.0])
        self.declare_parameter('spawn_z', 0.06)
        self.declare_parameter('release_interval_s', 8.0)
        world = str(self.get_parameter('world_name').value)
        self.names = [str(n) for n in self.get_parameter('robot_names').value]
        xs = [float(v) for v in self.get_parameter('spawn_x').value]
        ys = [float(v) for v in self.get_parameter('spawn_y').value]
        yaws = [float(v) for v in self.get_parameter('spawn_yaw').value]
        if not (len(self.names) == len(xs) == len(ys) == len(yaws)):
            raise ValueError('robot_names/spawn_x/spawn_y/spawn_yaw length mismatch')
        self.spawns = {n: (x, y, yaw) for n, x, y, yaw in zip(self.names, xs, ys, yaws)}
        self.spawn_z = float(self.get_parameter('spawn_z').value)
        interval = float(self.get_parameter('release_interval_s').value)
        self.release_delay = {n: index * interval for index, n in enumerate(self.names)}
        self.busy = False
        # Wall clock: the sim may run slow or be paused (use_sim_time).
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.group = group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.reset_pub = self.create_publisher(String, '/maze_team/reset', qos)
        self.client = self.create_client(
            SetEntityPose, f'/world/{world}/set_pose', callback_group=group)
        self.create_service(Trigger, '/maze_sim/reset', self._on_reset,
                            callback_group=group)
        self.get_logger().info(f'sim_reset ready: {len(self.names)} robots in {world}')

    def _publish(self, payload):
        msg = String()
        msg.data = json.dumps(payload)
        self.reset_pub.publish(msg)

    def _pose_request(self, name):
        x, y, yaw = self.spawns[name]
        request = SetEntityPose.Request()
        request.entity = Entity(name=name, type=Entity.MODEL)
        request.pose = Pose()
        request.pose.position.x = x
        request.pose.position.y = y
        request.pose.position.z = self.spawn_z
        request.pose.orientation.z = math.sin(yaw / 2.0)
        request.pose.orientation.w = math.cos(yaw / 2.0)
        return request

    async def _await(self, future, timeout):
        """Await an rclpy future for at most `timeout` s; None when it timed out."""
        timer = self.create_timer(timeout, future.cancel, callback_group=self.group,
                                  clock=self.steady)
        try:
            return await future
        finally:
            self.destroy_timer(timer)

    async def _set_pose(self, name, timeout=SET_POSE_TIMEOUT_SECONDS):
        """True when Gazebo confirmed the teleport of `name` within the timeout."""
        if not self.client.service_is_ready():
            return False
        future = self.client.call_async(self._pose_request(name))
        result = await self._await(future, timeout)
        return bool(result is not None and result.success)

    async def _sleep(self, seconds):
        future = Future()
        timer = self.create_timer(seconds, lambda: future.done() or future.set_result(None),
                                  callback_group=self.group, clock=self.steady)
        try:
            await future
        finally:
            self.destroy_timer(timer)

    async def _on_reset(self, request, response):
        if self.busy:
            response.success = False
            response.message = 'busy'
            return response
        # Every solver and the coordinator must already listen, or one would
        # miss stop/go (solvers start 8 s apart) and walk off on its own.
        if self.reset_pub.get_subscription_count() < len(self.names) + 1:
            response.success = False
            response.message = 'หุ่นยังออกไม่ครบ'
            return response
        self.busy = True
        started = time.monotonic()
        try:
            reset_id = uuid.uuid4().hex
            self._publish({'phase': 'stop', 'reset_id': reset_id})
            await self._sleep(STOP_SETTLE_SECONDS)
            for name in reversed(self.names):  # last in line first, then the leader
                left = TOTAL_DEADLINE_SECONDS - (time.monotonic() - started)
                if left <= 0 or not await self._set_pose(
                        name, min(SET_POSE_TIMEOUT_SECONDS, left)):
                    response.success = False
                    response.message = f'set_pose {name} ไม่สำเร็จ'
                    return response  # no `go`: robots stay still
            if time.monotonic() - started > TOTAL_DEADLINE_SECONDS:
                response.success = False
                response.message = 'reset หมดเวลา'
                return response
            self._publish({'phase': 'go', 'reset_id': reset_id,
                           'release_delay_s': dict(self.release_delay)})
            response.success = True
            response.message = f'reset {reset_id}'
            return response
        finally:
            self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = SimReset()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
