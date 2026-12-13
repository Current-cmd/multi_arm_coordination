"""One simulated offline controller per robot."""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('control',), mode='offline')
