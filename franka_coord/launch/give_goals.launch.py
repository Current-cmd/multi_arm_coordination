"""One-shot goal givers (robot_id:=N goals:='[k]' sends a single robot's goal)."""
from franka_coord_launch.common import generate


def generate_launch_description():
    return generate(components=('goals',))
