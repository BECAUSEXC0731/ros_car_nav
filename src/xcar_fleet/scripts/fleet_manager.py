#!/usr/bin/python3
"""按优先级和车型筛选任务，分配给最近的空闲车；目标过近时串行执行。"""
import json
import math
import os
import threading

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class FleetManager(Node):
    def __init__(self):
        super().__init__('fleet_manager')
        self.declare_parameter('config', os.path.join(
            get_package_share_directory('xcar_fleet'), 'config', 'fleet.yaml'))
        self.declare_parameter('robots_yaml', os.path.join(
            get_package_share_directory('xcar_nav'), 'config', 'robots.yaml'))
        self.declare_parameter('tasks_yaml', os.path.join(
            get_package_share_directory('xcar_fleet'), 'config', 'tasks.yaml'))

        cfg_path = self.get_parameter('config').value
        robots_path = self.get_parameter('robots_yaml').value
        tasks_path = self.get_parameter('tasks_yaml').value
        with open(cfg_path, 'r') as f:
            cfg = yaml.safe_load(f) or {}
        with open(robots_path, 'r') as f:
            self.robots = yaml.safe_load(f)['robots']
        with open(tasks_path, 'r') as f:
            raw_tasks = yaml.safe_load(f)['tasks']

        fleet_cfg = cfg.get('fleet', {})
        self.status_rate = float(fleet_cfg.get('status_rate', 1.0))
        self.task_retry = int(fleet_cfg.get('task_retry', 1))
        self.min_sep = float(fleet_cfg.get('min_task_separation', 1.0))

        self.tasks = []
        for t in raw_tasks:
            self.tasks.append({
                'id': t['id'],
                'x': float(t['pose']['x']),
                'y': float(t['pose']['y']),
                'yaw': float(t['pose'].get('yaw', 0.0)),
                'capability': t.get('capability', 'any'),
                'priority': int(t.get('priority', 0)),
                'state': 'pending',
                'robot': None,
                'retry': 0,
                'cancel_requested': False,
            })

        self.cb_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.action_clients = {}
        self.robot_state = {}
        for r in self.robots:
            name = r['name']
            self.action_clients[name] = ActionClient(
                self, NavigateToPose, f'/{name}/navigate_to_pose',
                callback_group=self.cb_group)
            self.robot_state[name] = {
                'state': 'idle', 'task': None, 'goal_handle': None}

        self.status_pub = self.create_publisher(String, 'fleet/status', 10)
        self.cancel_srv = self.create_service(
            Trigger, 'fleet/cancel', self.cancel_cb,
            callback_group=self.cb_group)

        self.create_timer(0.5, self.assign_loop, callback_group=self.cb_group)
        self.create_timer(
            1.0 / max(self.status_rate, 0.2), self.status_cb,
            callback_group=self.cb_group)
        self.get_logger().info(
            f'fleet_manager: robots={list(self.action_clients.keys())}, '
            f'tasks={[t["id"] for t in self.tasks]}, min_sep={self.min_sep:.2f}m')

    def _robot_pose(self, name):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', f'{name}/base_footprint', Time(),
                timeout=Duration(seconds=0.0))
            return (tf.transform.translation.x, tf.transform.translation.y)
        except Exception:
            return None

    def _dist(self, name, x, y):
        p = self._robot_pose(name)
        if p is None:
            return float('inf')
        return math.hypot(p[0] - x, p[1] - y)

    def _capable(self, robot, task):
        cap = task['capability']
        if cap == 'any':
            return True
        return cap in robot.get('capabilities', [])

    def _too_close_to_running(self, task):
        for name, st in self.robot_state.items():
            if st['state'] != 'busy' or st['task'] is None:
                continue
            other = st['task']
            if other['id'] == task['id']:
                continue
            if math.hypot(other['x'] - task['x'], other['y'] - task['y']) < self.min_sep:
                return True
        return False

    def assign_loop(self):
        with self.lock:
            pending = sorted(
                [t for t in self.tasks if t['state'] == 'pending'],
                key=lambda t: t['priority'])
            for task in pending:
                if self._too_close_to_running(task):
                    continue
                candidates = []
                for r in self.robots:
                    name = r['name']
                    st = self.robot_state[name]
                    if st['state'] != 'idle':
                        continue
                    if not self._capable(r, task):
                        continue
                    client = self.action_clients[name]
                    if not client.server_is_ready():
                        continue
                    candidates.append((self._dist(name, task['x'], task['y']), name))
                if not candidates:
                    continue
                candidates.sort()
                _, name = candidates[0]
                self._assign(name, task)

    def _assign(self, name, task):
        task['state'] = 'assigned'
        task['robot'] = name
        self.robot_state[name] = {
            'state': 'busy', 'task': task, 'goal_handle': None}
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = task['x']
        goal.pose.pose.position.y = task['y']
        qx, qy, qz, qw = yaw_to_quat(task['yaw'])
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        future = self.action_clients[name].send_goal_async(goal)
        future.add_done_callback(
            lambda f, n=name, t=task: self._goal_response_cb(f, n, t))
        self.get_logger().info(
            f'assign {task["id"]} -> {name} '
            f'({task["x"]:.2f},{task["y"]:.2f})')

    def _goal_response_cb(self, future, name, task):
        try:
            handle = future.result()
        except Exception:
            handle = None
        with self.lock:
            st = self.robot_state[name]
            if handle is None or not handle.accepted:
                self.get_logger().warn(f'{name} rejected goal {task["id"]}')
                task['state'] = 'pending'
                task['robot'] = None
                st['state'] = 'idle'
                st['task'] = None
                st['goal_handle'] = None
                return
            st['goal_handle'] = handle
            handle.get_result_async().add_done_callback(
                lambda f, n=name, t=task: self._result_cb(f, n, t))

    def _result_cb(self, future, name, task):
        try:
            status = future.result().status
        except Exception:
            status = -1
        with self.lock:
            st = self.robot_state[name]
            st['state'] = 'idle'
            st['task'] = None
            st['goal_handle'] = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                task['state'] = 'done'
                self.get_logger().info(f'task {task["id"]} done by {name}')
            elif task.get('cancel_requested'):
                task['cancel_requested'] = False
                task['state'] = 'pending'
                task['robot'] = None
            elif task['retry'] < self.task_retry:
                task['retry'] += 1
                task['state'] = 'pending'
                task['robot'] = None
                self.get_logger().warn(
                    f'task {task["id"]} failed on {name}, retry {task["retry"]}')
            else:
                task['state'] = 'failed'
                self.get_logger().warn(f'task {task["id"]} failed on {name}')

    def status_cb(self):
        with self.lock:
            payload = {
                'robots': {
                    n: {'state': st['state'],
                        'task': st['task']['id'] if st['task'] else None}
                    for n, st in self.robot_state.items()
                },
                'tasks': [
                    {'id': t['id'], 'state': t['state'], 'robot': t['robot']}
                    for t in self.tasks
                ],
            }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def cancel_cb(self, request, response):
        # 取消后任务回到待分配状态，不会从队列删除。
        with self.lock:
            for name, st in self.robot_state.items():
                if st['state'] == 'busy' and st['task'] is not None:
                    st['task']['cancel_requested'] = True
                    if st['goal_handle'] is not None:
                        st['goal_handle'].cancel_goal_async()
            for t in self.tasks:
                if t['state'] in ('assigned', 'pending'):
                    t['state'] = 'pending'
                    t['robot'] = None
            for st in self.robot_state.values():
                st['state'] = 'idle'
                st['task'] = None
                st['goal_handle'] = None
        response.success = True
        response.message = 'cancelled all active goals'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FleetManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
