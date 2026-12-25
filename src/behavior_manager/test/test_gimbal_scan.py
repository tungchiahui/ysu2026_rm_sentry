"""Run the installed Action server with synthetic joint feedback in a private namespace."""

from pathlib import Path
import subprocess
import tempfile
import time
import unittest
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from behavior_manager.action import GimbalScan
import rclpy
from rclpy.action import ActionClient
from rmoss_interfaces.msg import Gimbal
from sensor_msgs.msg import JointState


class TestGimbalScan(unittest.TestCase):

    def setUp(self):
        self.ns = '/scan_test_' + uuid.uuid4().hex
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('scan_test', namespace=self.ns)
        self.addCleanup(self.node.destroy_node)
        self.client = ActionClient(self.node, GimbalScan, 'gimbal_scan')
        self.commands = []
        self.feedback = []
        self.node.create_subscription(JointState, 'cmd_gimbal_joint', self.commands.append, 50)
        self.pub = self.node.create_publisher(JointState, 'serial/gimbal_joint_state', 1)
        self.sample = JointState(
            name=['gimbal_yaw_joint', 'gimbal_pitch_joint'], position=[3.1, 0.05])
        self.timer = self.node.create_timer(0.01, lambda: self.pub.publish(self.sample))
        self.timer.cancel()

    def start_server(self, gazebo=False):
        package = Path(get_package_prefix('behavior_manager'))
        server = package / 'lib/behavior_manager/gimbal_scan_server'
        args = [str(server), '--ros-args', '-r', '__ns:=' + self.ns]
        if gazebo:
            args.extend(['-p', 'gimbal_controller_state_topic:=robot_base/gimbal_state'])
        self.process = subprocess.Popen(args)
        self.addCleanup(self.stop_server)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5))
        self.wait_for(lambda: self.pub.get_subscription_count() and
                      self.node.count_publishers('cmd_gimbal_joint'))

    def stop_server(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def wait_for(self, condition, timeout=3.0):
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), deadline, 'Timed out waiting for ROS callback')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        self.wait_for(lambda: time.monotonic() >= end, seconds + 1)

    def result(self, future):
        self.wait_for(future.done)
        return future.result()

    def send(self, **kwargs):
        return self.result(self.client.send_goal_async(
            GimbalScan.Goal(**kwargs),
            feedback_callback=lambda f: self.feedback.append(f.feedback)))

    def cancel(self, handle):
        self.assertTrue(self.result(handle.cancel_goal_async()).goals_canceling)
        self.assertEqual(self.result(handle.get_result_async()).status, GoalStatus.STATUS_CANCELED)

    def check_silence(self):
        self.spin_for(0.05)
        count = len(self.commands)
        self.spin_for(0.15)
        self.assertEqual(len(self.commands), count)

    def test_idle_bounds_cancel_and_restart(self):
        self.start_server()
        self.timer.reset()
        self.spin_for(0.1)
        self.assertFalse(self.commands)
        for kwargs in (dict(yaw_speed=11.0), dict(pitch_speed=2.0),
                       dict(pitch_min=0.2, pitch_max=0.1), dict(pitch_min=-0.6)):
            self.assertFalse(self.send(**kwargs).accepted)
        handle = self.send(yaw_speed=1.0, pitch_speed=0.8, pitch_min=-0.1, pitch_max=0.1)
        self.assertTrue(handle.accepted)
        self.assertFalse(self.send(yaw_speed=1.0).accepted)
        self.wait_for(lambda: any(f.target_pitch < -0.08 for f in self.feedback))
        self.assertGreater(self.feedback[-1].target_yaw, 3.14)
        self.assertAlmostEqual(self.feedback[-1].current_yaw, 3.1, places=5)
        self.assertTrue(all(abs(msg.position[0]) <= 0.10001 for msg in self.commands))
        self.cancel(handle)
        self.check_silence()
        self.assertEqual(list(self.commands[-1].position), [0.05, 3.1])

        self.sample.position = [-1.2, 0.18]
        self.spin_for(0.1)
        self.commands.clear()
        handle = self.send(yaw_speed=-1.0)
        self.wait_for(lambda: len(self.commands) >= 5)
        self.assertAlmostEqual(self.commands[0].position[1], -1.2, delta=0.05)
        self.assertLess(self.commands[-1].position[1], -1.2)
        self.assertTrue(all(msg.position[0] == 0.18 for msg in self.commands))
        self.timer.cancel()
        self.assertEqual(self.result(handle.get_result_async()).status, GoalStatus.STATUS_ABORTED)
        self.timer.reset()
        self.check_silence()

    def test_cancel_while_waiting_and_initial_timeout(self):
        self.start_server()
        self.cancel(self.send(yaw_speed=1.0))
        self.sample.name = ['gimbal_yaw_joint', 'gimbal_yaw_joint']
        self.timer.reset()
        handle = self.send(yaw_speed=1.0)
        self.assertEqual(self.result(handle.get_result_async()).status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(self.commands)

    def test_halt_before_goal_response(self):
        self.start_server()
        # The BT halts in the same tick that sent the goal, before the executor can
        # process the response. The next leaf must wait for cancellation and retry.
        xml = """<root BTCPP_format="4" main_tree_to_execute="Test">
          <BehaviorTree ID="Test">
            <Sequence>
              <Parallel success_count="1" failure_count="1">
                <GimbalScan yaw_speed="1"/>
                <AlwaysSuccess/>
              </Parallel>
              <Parallel success_count="1" failure_count="1">
                <GimbalScan yaw_speed="-1"/>
                <Sleep msec="500"/>
              </Parallel>
            </Sequence>
          </BehaviorTree>
        </root>"""
        self.timer.reset()
        package = Path(get_package_prefix('behavior_manager'))
        bt = package / 'lib/behavior_manager/behavior_manager_node'
        with tempfile.TemporaryDirectory() as directory:
            tree = Path(directory) / 'test.xml'
            tree.write_text(xml)
            with subprocess.Popen([
                str(bt), '--ros-args', '-r', '__ns:=' + self.ns,
                '-p', 'bt_xml_file:=' + str(tree)
            ]) as runner:
                try:
                    self.wait_for(lambda: runner.poll() is not None, timeout=10.0)
                    self.assertEqual(runner.returncode, 0)
                finally:
                    if runner.poll() is None:
                        runner.kill()
        self.check_silence()
        self.assertTrue(any(cmd.position[1] < 3.0 for cmd in self.commands))

    def test_shutdown_during_scan(self):
        self.start_server()
        self.timer.reset()
        handle = self.send(yaw_speed=1.0)
        self.wait_for(lambda: len(self.commands) > 5)
        result = handle.get_result_async()
        self.process.terminate()
        self.assertEqual(self.result(result).status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(self.process.wait(timeout=3), 0)
        self.check_silence()

    def test_gazebo_controller_angles(self):
        self.start_server(gazebo=True)
        # The chassis has rotated. Its joint yaw (3.1) differs from IMU yaw (-0.7).
        pub = self.node.create_publisher(Gimbal, 'robot_base/gimbal_state', 1)
        self.timer.reset()
        self.wait_for(lambda: pub.get_subscription_count() > 0)
        handle = self.send(yaw_speed=1.0)
        self.spin_for(0.1)
        self.assertFalse(self.commands)
        pub.publish(Gimbal(yaw=-0.7, pitch=0.1))
        self.spin_for(0.1)
        self.assertFalse(self.commands)
        self.node.create_timer(0.02, lambda: pub.publish(Gimbal(yaw=-0.7, pitch=0.1)))
        self.wait_for(lambda: len(self.commands) >= 5)
        self.assertAlmostEqual(self.commands[0].position[1], -0.7, delta=0.05)
        self.cancel(handle)
        self.check_silence()
        self.assertAlmostEqual(self.commands[-1].position[1], -0.7)
        handle = self.send(yaw_speed=-1.0)
        self.wait_for(lambda: self.commands[-1].position[1] < -0.75)
        self.timer.cancel()
        self.assertEqual(self.result(handle.get_result_async()).status, GoalStatus.STATUS_ABORTED)
        self.check_silence()

    def test_controller_timeout_with_live_joint_states(self):
        self.start_server(gazebo=True)
        pub = self.node.create_publisher(Gimbal, 'robot_base/gimbal_state', 1)
        self.timer.reset()
        timer = self.node.create_timer(0.05, lambda: pub.publish(Gimbal(yaw=0.7, pitch=0.1)))
        handle = self.send(yaw_speed=1.0)
        self.wait_for(lambda: len(self.commands) > 5)
        timer.cancel()
        result = self.result(handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('控制器', result.result.message)
        self.check_silence()
