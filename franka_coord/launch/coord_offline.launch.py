"""State readers, pairwise offline coordinators and coord_offline_all."""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('coord',), mode='offline')
