"""Exercise free-body physics, controller startup and Gazebo joint feedback."""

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
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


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
    states = []
    transforms = {}
    observer.create_subscription(JointState, '/joint_states', states.append,
                                 qos_profile_sensor_data)

    def receive_tf(message):
        transforms.update({t.child_frame_id: t for t in message.transforms})

    observer.create_subscription(TFMessage, '/tf', receive_tf, 10)
    publisher = observer.create_publisher(JointTrajectory,
                                         '/joint_controller/joint_trajectory', 10)
    action = ActionClient(observer, FollowJointTrajectory,
                          '/joint_controller/follow_joint_trajectory')
    list_controllers = observer.create_client(ListControllers,
                                              '/controller_manager/list_controllers')
    list_interfaces = observer.create_client(ListHardwareInterfaces,
                                             '/controller_manager/list_hardware_interfaces')

    def wait_for(predicate, timeout=20):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()
            executor.spin_once(timeout_sec=.05)
            if predicate():
                return
        raise AssertionError(
            'Timed out waiting for simulation feedback; latest state: ' +
            str(states[-1] if states else None) + '\n' + log_path.read_text())

    def complete(future):
        wait_for(future.done)
        return future.result()

    def trajectory(names, positions):
        message = JointTrajectory()
        message.joint_names = names
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 1
        message.points = [point]
        return message

    def reached(targets):
        if not states:
            return False
        positions = dict(zip(states[-1].name, states[-1].position))
        return all(abs(positions.get(name, 100) - value) < .003
                   for name, value in targets.items())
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
            assert abs(poses[-1][4]) < .003, 'Actuators did not hold the initial pose'
            assert all(abs(p[1]) < .2 and abs(p[2]) < .2 and 0 < p[3] < .15 for p in poses)
            tail = [p for p in poses if p[0] >= poses[-1][0] - 3]
            for axis in (1, 2, 3):
                assert max(p[axis] for p in tail) - min(p[axis] for p in tail) < .002
            assert not {'joint_state_publisher', 'joint_state_publisher_gui'} & set(
                observer.get_node_names())
            wait_for(lambda: list_controllers.service_is_ready())
            controllers = complete(list_controllers.call_async(ListControllers.Request()))
            assert {c.name: c.state for c in controllers.controller} == {
                'joint_state_broadcaster': 'active', 'joint_controller': 'active'}
            interfaces = complete(list_interfaces.call_async(ListHardwareInterfaces.Request()))
            names = [f'Rev{i}' for i in range(5, 13)]
            assert {i.name for i in interfaces.command_interfaces
                    if i.is_available and i.is_claimed} == {n + '/position' for n in names}
            assert {i.name for i in interfaces.state_interfaces if i.is_available} == {
                n + '/' + interface for n in names for interface in ('position', 'velocity', 'effort')}
            wait_for(lambda: states and publisher.get_subscription_count() > 0)
            assert len(observer.get_publishers_info_by_topic('/joint_states')) == 1
            assert observer.get_node_names().count('controller_manager') == 1
            assert set(states[-1].name) == set(names)
            assert all(len(values) == 8 for values in
                       (states[-1].position, states[-1].velocity, states[-1].effort))
            assert all(math.isfinite(v) for m in states
                       for v in [*m.position, *m.velocity, *m.effort])

            # A partial topic command must move the physical joint, not just echo a target.
            publisher.publish(trajectory(['Rev5'], [.035]))
            wait_for(lambda: reached({'Rev5': .035}))
            wait_for(lambda: abs(poses[-1][4] - .035) < .004)
            wait_for(lambda: 'forearm_2_1' in transforms and abs(
                2 * math.atan2(transforms['forearm_2_1'].transform.rotation.z,
                               transforms['forearm_2_1'].transform.rotation.w) - .035) < .003)

            # Partial multi-joint action goals use the same physical interfaces.
            wait_for(action.server_is_ready)
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = trajectory(['Rev5', 'Rev6', 'Rev9'], [-.025, .025, -.02])
            handle = complete(action.send_goal_async(goal))
            assert handle.accepted
            result = complete(handle.get_result_async())
            assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
            wait_for(lambda: reached({'Rev5': -.025, 'Rev6': .025, 'Rev9': -.02}))
            wait_for(lambda: abs(poses[-1][4] - .025) < .004)

            # Exercise every actuator, including all four lower joints under load.
            targets = dict(zip(names, [.02, -.02, .02, -.02, .015, -.015, .015, -.015]))
            goal.trajectory = trajectory(names, list(targets.values()))
            handle = complete(action.send_goal_async(goal))
            assert handle.accepted
            result = complete(handle.get_result_async())
            assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
            wait_for(lambda: reached(targets))
            wait_for(lambda: abs(poses[-1][4] - .02) < .004)
            assert not errors
            assert all(abs(p[1]) < .2 and abs(p[2]) < .2 and 0 < p[3] < .15 for p in poses)
            assert all(math.isfinite(v) for m in states for v in [*m.position, *m.velocity, *m.effort])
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
