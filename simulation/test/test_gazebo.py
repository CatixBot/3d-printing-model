"""Exercise the free robot, local meshes, gravity and ROS clock without a GUI."""

import math
import os
import signal
import subprocess
import time
import uuid

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def test_free_robot_physics(tmp_path, monkeypatch):
    domain = 100 + os.getpid() % 100
    monkeypatch.setenv('GZ_PARTITION', 'catixbot-test-' + uuid.uuid4().hex)
    monkeypatch.setenv('GZ_IP', '127.0.0.1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    poses = []
    errors = []

    def receive(message):
        robot = next((p for p in message.pose if p.name == 'catixbot'), None)
        if robot is None:
            return
        for pose in message.pose:
            values = [pose.position.x, pose.position.y, pose.position.z,
                      pose.orientation.x, pose.orientation.y, pose.orientation.z,
                      pose.orientation.w]
            if not all(math.isfinite(value) for value in values):
                errors.append(pose.name)
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        hip = next((p for p in message.pose if p.name == 'forearm_2_1'), None)
        angle = 0
        if hip is not None:
            # CAD-to-ROS zero orientation is a +90-degree roll.
            dot = abs((hip.orientation.x + hip.orientation.w) / math.sqrt(2))
            angle = 2 * math.acos(min(1, dot))
        poses.append((stamp, robot.position.x, robot.position.y, robot.position.z, angle))

    transport = Node()
    transport.subscribe(Pose_V, '/world/catixbot/dynamic_pose/info', receive)
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    observer = rclpy.create_node('physics_acceptance', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(observer)
    clocks = []
    observer.create_subscription(
        Clock, '/clock', lambda m: clocks.append(m.clock.sec + m.clock.nanosec * 1e-9),
        qos_profile_sensor_data)
    log_path = tmp_path / 'gazebo.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'catixbot_description', 'gazebo.launch.py', 'gui:=false'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 60
            while time.monotonic() < deadline:
                assert process.poll() is None, log_path.read_text()
                executor.spin_once(timeout_sec=.1)
                if poses and clocks and poses[-1][0] - poses[0][0] >= 15:
                    break
            assert poses and clocks, log_path.read_text()
            assert poses[-1][0] - poses[0][0] >= 15, 'Physics clock stalled'
            assert len(observer.get_publishers_info_by_topic('/clock')) == 1
            assert clocks[-1] > clocks[0] and all(b >= a for a, b in zip(clocks, clocks[1:]))
            assert not errors, errors
            # Spawned at 10 cm; the body must fall and settle on the local floor.
            assert max(p[3] for p in poses[:10]) > .09, poses[:10]
            assert .055 < poses[-1][3] < .085, poses[-1]
            assert max(p[4] for p in poses) > .005, 'Joints appear to be fixed'
            assert all(abs(p[1]) < .2 and abs(p[2]) < .2 and 0 < p[3] < .15 for p in poses)
            tail = [p for p in poses if p[0] >= poses[-1][0] - 3]
            for axis in (1, 2, 3):
                assert max(p[axis] for p in tail) - min(p[axis] for p in tail) < .002
            assert not {'joint_state_publisher', 'joint_state_publisher_gui'} & set(
                observer.get_node_names())
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
            executor.shutdown()
            observer.destroy_node()
            context.shutdown()
            transport.unsubscribe('/world/catixbot/dynamic_pose/info')
        assert process.returncode == 0, log_path.read_text()
    text = log_path.read_text()
    assert 'Entity creation successful' in text, text
    assert 'Unable to find' not in text and 'Unable to load' not in text, text
    assert '[Err]' not in text, text
