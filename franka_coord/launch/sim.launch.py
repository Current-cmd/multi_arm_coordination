"""Full simulation: viz + control + coordinators + goals, all driven by one robot_num.

ros2 launch franka_coord sim.launch.py mode:=offline robot_num:=3 goals:='[6,9,10]'
ros2 launch franka_coord sim.launch.py mode:=online rviz:=false   # headless
"""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('viz', 'control', 'coord', 'goals'))
