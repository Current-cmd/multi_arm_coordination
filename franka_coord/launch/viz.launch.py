"""robot_state_publisher per robot + sim_visualizer + optional rviz2."""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('viz',))
