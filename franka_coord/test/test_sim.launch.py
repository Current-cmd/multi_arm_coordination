"""End-to-end launch test: 2 robots, goals [6, 9], headless.

Registered twice in CMake (ARGS mode:=offline / mode:=online). Asserts:
  - no Blocking / Deadlock / pair_timeout / 'Failed to call' log lines (fail fast)
  - both robots reach their goals (within 1e-3 rad on every joint) and stay there for 1 s
  - the arms actually interacted (collision-mesh clearance dipped below 0.25 m)
  - clearance (exact FCL mesh distance from sim_visualizer): offline >= 0.02 m (0.03 m margin
    minus motion between planner samples), online > 0 (no contact; the online scheme is heuristic)
  - offline: R2 was delayed relative to R1 (start-time gap > 1 s)
"""
import math
import os
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from rcl_interfaces.msg import Log
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from franka_coord_interfaces.msg import TrajPara

GOAL_TABLE = {
    6: [-0.190987, 0.373458, -0.0470603, -1.62236, -0.000378385, 3.61493, -0.785169],
    9: [0.911586, 0.468886, 0.661534, -0.682394, -0.0239772, 2.65923, -1.02752],
}
GOALS = [6, 9]
FAIL_PATTERNS = ('Blocking', 'Deadlock', 'pair_timeout', 'Failed to call', 'blocked pair')


def _mode():
    for a in sys.argv:
        if a.startswith('mode:='):
            return a.split(':=', 1)[1]
    return 'offline'


@pytest.mark.launch_test
def generate_test_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('franka_coord'), 'launch', 'sim.launch.py')),
        launch_arguments={
            'mode': LaunchConfiguration('mode'),
            'rviz': 'false',
            'robot_num': '2',
            'goals': '[6,9]',
        }.items())
    return launch.LaunchDescription([
        DeclareLaunchArgument('mode', default_value='offline'),
        sim,
        launch_testing.actions.ReadyToTest(),
    ])


class TestSimEndToEnd(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('franka_coord_sim_checker')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_end_to_end(self):
        mode = _mode()
        node = self.node
        last_q = {}
        min_d = [math.inf]
        logs = []
        starts = {}

        for i in (1, 2):
            node.create_subscription(
                JointState, f'joint_state_r{i}',
                lambda m, i=i: last_q.__setitem__(i, list(m.position[:7])), 10)
            node.create_subscription(
                TrajPara, f'traj_parameter_r{i}',
                lambda m, i=i: starts.__setitem__(i, m.starttime.sec + 1e-9 * m.starttime.nanosec),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(
            Float64, 'coord_viz/min_distance', lambda m: min_d.__setitem__(0, min(min_d[0], m.data)), 10)
        node.create_subscription(Log, '/rosout', lambda m: logs.append(m), 100)

        def reached():
            if len(last_q) < 2:
                return False
            return all(
                max(abs(a - b) for a, b in zip(last_q[i], GOAL_TABLE[GOALS[i - 1]])) < 1e-3
                for i in (1, 2))

        deadline = time.time() + 150.0
        reached_since = None
        checked = 0
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            for m in logs[checked:]:
                for p in FAIL_PATTERNS:
                    self.assertNotIn(p, m.msg, f'[{m.name}] {m.msg}')
            checked = len(logs)
            if reached():
                reached_since = reached_since or time.time()
                if time.time() - reached_since > 1.0:
                    break
            else:
                reached_since = None

        print(f'[{mode}] min distance {min_d[0]:.3f} m, starts {starts}', flush=True)
        self.assertTrue(reached(), f'goals not reached; last joint states: {last_q}')
        self.assertLess(min_d[0], 0.25, 'arms never came close: goals do not interact')
        if mode == 'offline':
            self.assertGreaterEqual(min_d[0], 0.02)
            self.assertIn(1, starts)
            self.assertIn(2, starts)
            self.assertGreater(abs(starts[2] - starts[1]), 1.0, 'no robot was delayed')
        else:
            self.assertGreater(min_d[0], 0.0, 'collision meshes touched')
            self.assertTrue(any('temp goal' in m.msg for m in logs), 'no temporary-goal update happened')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
