"""State readers, pairwise online coordinators and coord_online_all."""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('coord',), mode='online')
