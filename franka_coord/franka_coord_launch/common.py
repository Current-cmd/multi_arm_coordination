"""Shared launch logic for franka_coord (installed as the python package `franka_coord_launch`).

Every file in franka_coord/launch is a thin wrapper around generate(components, mode).
Components: 'viz' (RSP per robot, sim_visualizer, rviz2), 'control', 'coord', 'goals'.
"""
import atexit
import os
import tempfile
from functools import lru_cache

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'franka_coord'
NUM_GOALS = 11  # rows of give_goal_nr's built-in goal table: 0 = home, 1..10
HOME_POSE = [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0]
# Default goals: the pattern 6, 9, 10, 4 repeated along the row. Robot i+1 stands to the right
# (-y) of robot i. Neighbour pairs (6,9) and (10,4) reach towards each other and conflict without
# blocking, so coordination is visible; (9,10) and (4,6) reach away from each other.
DEFAULT_GOAL_PATTERN = [6, 9, 10, 4]


def default_goals(n):
    return [DEFAULT_GOAL_PATTERN[k % len(DEFAULT_GOAL_PATTERN)] for k in range(n)]

LAUNCH_ARGS = [  # name, default, description
    ('mode', 'offline', 'offline | online'),
    ('robot_num', '3', 'number of arms, >= 2 (drives every node)'),
    ('goals', '', "goal-table index 0..10 per robot, YAML list, e.g. goals:='[6,9,10]' "
                  '(default: pattern 6,9,10,4 repeated, e.g. [6,9,10])'),
    ('robot_id', '0', "give_goals only: send only this robot's goal (0 = all; goals then has 1 entry)"),
    ('robot_distance', '0.67', 'base spacing [m]; robot i at (0, -robot_distance*(i-1), 0)'),
    ('sample_size_max', '100', 'pair-coordinator trajectory samples'),
    ('offline_replanning_mode', '1', '1 = delay, 2 = slow-down (not implemented: behaves as 1)'),
    ('speed_factor', '0.05', 'speed factor sent by give_goal_nr'),
    ('goal_delay', '2.0', 'seconds before give_goal_nr starts (cosmetic; it waits for services)'),
    ('loop', 'false', 'true = keep cycling goals -> home -> goals ..., re-coordinating every round'),
    ('route', '', "loop only: longer turn through several stops before home. 'tour' = every robot "
                  "visits 4 goals (the default pattern shifted one place per stop), or a YAML list of "
                  "stops, each a goal list, e.g. route:='[[6,9],[9,6]]'"),
    ('cycles', '0', 'loop only: number of goals->home cycles (0 = forever)'),
    ('hold_time', '2.0', 'loop only: seconds all robots wait at their targets before the next round'),
    ('collision_margin', '0.03', 'required clearance between the arms\' collision meshes [m]'),
    ('rviz', 'true', 'start RViz2; false = headless, no DISPLAY needed'),
    ('rviz_fullscreen', 'false', 'start RViz2 full screen (e.g. for screen recording)'),
    ('log_dir', '', 'directory for trajectory / collision-matrix logs (empty = off)'),
]


def _parse_bool(name, text):
    v = text.strip().lower()
    if v in ('true', '1', 'yes', 'on'):
        return True
    if v in ('false', '0', 'no', 'off'):
        return False
    raise ValueError(f'{name}:={text!r} is not a boolean')


def _parse_int_list(name, text):
    v = yaml.safe_load(text) if text.strip() else []
    if isinstance(v, int) and not isinstance(v, bool):
        v = [v]
    if not isinstance(v, list) or not all(isinstance(x, int) and not isinstance(x, bool) for x in v):
        raise ValueError(f"{name}:={text!r} must be a YAML list of ints, e.g. {name}:='[6,9,10]'")
    return v


def parse_config(context, components, fixed_mode=None):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    cfg = {
        'mode': (fixed_mode or get('mode')).strip().lower(),
        'robot_num': int(get('robot_num')),
        'robot_id': int(get('robot_id')),
        'robot_distance': float(get('robot_distance')),
        'sample_size_max': int(get('sample_size_max')),
        'offline_replanning_mode': int(get('offline_replanning_mode')),
        'speed_factor': float(get('speed_factor')),
        'goal_delay': float(get('goal_delay')),
        'rviz': _parse_bool('rviz', get('rviz')),
        'rviz_fullscreen': _parse_bool('rviz_fullscreen', get('rviz_fullscreen')),
        'loop': _parse_bool('loop', get('loop')),
        'cycles': int(get('cycles')),
        'hold_time': float(get('hold_time')),
        'log_dir': get('log_dir'),
        'route': get('route').strip(),
        'collision_margin': float(get('collision_margin')),
    }
    n = cfg['robot_num']
    if cfg['mode'] not in ('offline', 'online'):
        raise ValueError(f"mode:={cfg['mode']!r} must be 'offline' or 'online'")
    if n < 2:
        raise ValueError(f'robot_num:={n} must be >= 2')
    if not 0 <= cfg['robot_id'] <= n:
        raise ValueError(f"robot_id:={cfg['robot_id']} must be in 0..{n}")
    if cfg['sample_size_max'] < 2:
        raise ValueError('sample_size_max must be >= 2')
    if cfg['cycles'] < 0:
        raise ValueError('cycles must be >= 0 (0 = forever)')
    if cfg['loop'] and cfg['robot_id']:
        raise ValueError('loop:=true drives all robots; it cannot be combined with robot_id')
    if cfg['offline_replanning_mode'] not in (1, 2):
        raise ValueError('offline_replanning_mode must be 1 or 2')
    if 'goals' in components:
        text = get('goals')
        if text.strip():
            goals = _parse_int_list('goals', text)
        elif cfg['robot_id'] == 0:
            goals = default_goals(n)
        else:
            raise ValueError(f"goals:= is required for robot_num={n} / robot_id={cfg['robot_id']}")
        expected = 1 if cfg['robot_id'] else n
        if len(goals) != expected:
            raise ValueError(f'goals has {len(goals)} entries, expected {expected} '
                             f"(robot_num={n}, robot_id={cfg['robot_id']})")
        bad = [g for g in goals if not 0 <= g < NUM_GOALS]
        if bad:
            raise ValueError(f'goal indices {bad} out of range 0..{NUM_GOALS - 1}')
        cfg['goals'] = goals
        cfg['route_flat'] = _parse_route(cfg, goals) if cfg['route'] else []
    return cfg


def _parse_route(cfg, goals):
    n = cfg['robot_num']
    if not cfg['loop']:
        raise ValueError('route:= needs loop:=true')
    if cfg['route'].lower() == 'tour':
        if cfg['goals'] != default_goals(n):
            raise ValueError("route:=tour uses the default goal pattern; leave goals:= unset")
        stops = [[DEFAULT_GOAL_PATTERN[(k + s) % len(DEFAULT_GOAL_PATTERN)] for k in range(n)]
                 for s in range(len(DEFAULT_GOAL_PATTERN))]
    else:
        stops = yaml.safe_load(cfg['route'])
        if not (isinstance(stops, list) and stops and all(isinstance(st, list) for st in stops)):
            raise ValueError(f"route:={cfg['route']!r} must be 'tour' or a YAML list of goal lists")
        for st in stops:
            if len(st) != n or not all(isinstance(g, int) and 0 <= g < NUM_GOALS for g in st):
                raise ValueError(f'route stop {st} must have {n} goal indices in 0..{NUM_GOALS - 1}')
    return [g for st in stops for g in st]


@lru_cache(maxsize=1)
def robot_descriptions():
    """({'robot_description': urdf_str}, {'robot_description_semantic': srdf_str})."""
    from moveit_configs_utils import MoveItConfigsBuilder
    try:
        mc = (MoveItConfigsBuilder('moveit_resources_panda')
              .robot_description(file_path='config/panda.urdf.xacro')
              .robot_description_semantic(file_path='config/panda.srdf')
              .to_moveit_configs())
    except Exception as e:  # PackageNotFoundError, xacro errors
        raise RuntimeError('cannot load the Panda description; install '
                           'ros-jazzy-moveit-resources-panda-moveit-config') from e
    urdf = mc.robot_description.get('robot_description')
    srdf = mc.robot_description_semantic.get('robot_description_semantic')
    if not (isinstance(urdf, str) and urdf and isinstance(srdf, str) and srdf):
        raise RuntimeError('moveit_resources_panda URDF/SRDF did not resolve to strings')
    return {'robot_description': urdf}, {'robot_description_semantic': srdf}


def _node(package, executable, name, parameters=None, **kw):
    return Node(package=package, executable=executable, name=name, parameters=parameters or [],
                output='screen', emulate_tty=True, **kw)


def control_nodes(cfg):
    return [_node(PKG, f"control_{cfg['mode']}", f'control_r{i}',
                  [{'robot_id': i, 'log_dir': cfg['log_dir']}])
            for i in range(1, cfg['robot_num'] + 1)]


def coord_nodes(cfg):
    n, mode = cfg['robot_num'], cfg['mode']
    desc, sem = robot_descriptions()
    actions = [_node(PKG, 'read_state_simu', f'read_state_r{i}', [{'robot_id': i}])
               for i in range(1, n + 1)]
    for i in range(1, n + 1):
        for j in range(i + 1, n + 1):
            p = {'pair_ir': [i, j], 'robot_distance': cfg['robot_distance'],
                 'sample_size_max': cfg['sample_size_max'], 'log_dir': cfg['log_dir'],
                 'collision_margin': cfg['collision_margin']}
            if mode == 'offline':
                p['offline_replanning_mode'] = cfg['offline_replanning_mode']
            actions.append(_node(PKG, f'coord_{mode}_two_simu', f'coord_r{i}_r{j}', [desc, sem, p]))
    # The central coordinator waits for all n(n-1)/2 pair reports; give it time proportional to that.
    pair_timeout = max(30.0, 4.0 * n * (n - 1) / 2)
    actions.append(_node(PKG, f'coord_{mode}_all', 'coord_all',
                         [{'robot_num': n, 'pair_timeout': pair_timeout}]))
    return actions


def _qos(topic, durability):
    return {'Depth': 5, 'Durability Policy': durability, 'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable', 'Value': topic}


def rviz_config(robot_num, robot_distance):
    displays = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True, 'Value': True,
         'Reference Frame': '<Fixed Frame>', 'Cell Size': 0.5, 'Plane Cell Count': 2 * robot_num + 4},
        {'Class': 'rviz_default_plugins/TF', 'Name': 'TF', 'Enabled': False, 'Value': False},
    ]
    for i in range(1, robot_num + 1):
        displays.append({
            'Class': 'rviz_default_plugins/RobotModel', 'Name': f'R{i}', 'Enabled': True,
            'Value': True, 'Alpha': 1.0, 'Visual Enabled': True, 'Collision Enabled': False,
            'Description Source': 'Topic', 'Description File': '',
            'Description Topic': _qos(f'/r{i}/robot_description', 'Transient Local'),
            'TF Prefix': f'r{i}', 'Update Interval': 0})
    displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Coordination',
                     'Enabled': True, 'Value': True, 'Namespaces': {},
                     'Topic': _qos('/coord_viz/markers', 'Volatile')})
    tools = ['Interact', 'MoveCamera', 'Select', 'FocusCamera', 'Measure']
    return {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'},
                   {'Class': 'rviz_common/Views', 'Name': 'Views'}],
        'Visualization Manager': {
            'Class': '', 'Name': 'root', 'Enabled': True, 'Displays': displays,
            'Global Options': {'Fixed Frame': 'world', 'Background Color': '48; 48; 48',
                               'Frame Rate': 30},
            'Tools': [{'Class': f'rviz_default_plugins/{t}'} for t in tools],
            'Views': {'Current': {
                'Class': 'rviz_default_plugins/Orbit', 'Name': 'Current View',
                # close enough that the row of arms fills the view (e.g. full screen)
                'Target Frame': '<Fixed Frame>',
                'Distance': max(2.5, 0.8 * robot_distance * (robot_num - 1) + 0.6),
                'Focal Point': {'X': 0.3, 'Y': -robot_distance * (robot_num - 1) / 2.0, 'Z': 0.35},
                'Pitch': 0.45, 'Yaw': 0.0, 'Near Clip Distance': 0.01}},
        },
    }


def write_rviz_config(robot_num, robot_distance):
    fd, path = tempfile.mkstemp(prefix='franka_coord_', suffix='.rviz')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(rviz_config(robot_num, robot_distance), f, sort_keys=False)
    atexit.register(lambda: os.path.exists(path) and os.unlink(path))
    return path


def viz_nodes(cfg):
    n = cfg['robot_num']
    desc, sem = robot_descriptions()
    actions = [_node('robot_state_publisher', 'robot_state_publisher', 'robot_state_publisher',
                     [desc, {'frame_prefix': f'r{i}/', 'publish_frequency': 50.0}],
                     namespace=f'r{i}')
               for i in range(1, n + 1)]
    actions.append(_node(PKG, 'sim_visualizer', 'sim_visualizer', [desc, sem, {
        'robot_num': n, 'robot_distance': cfg['robot_distance'], 'mode': cfg['mode'],
        'home_pose': HOME_POSE, 'collision_margin': cfg['collision_margin']}]))
    if cfg['rviz']:  # only this node needs a DISPLAY
        args = ['-d', write_rviz_config(n, cfg['robot_distance'])]
        if cfg['rviz_fullscreen']:
            args.append('--fullscreen')
        actions.append(_node('rviz2', 'rviz2', 'rviz2', arguments=args))
    return actions


def goal_nodes(cfg):
    n = cfg['robot_num']
    if cfg['loop']:
        nodes = [_node(PKG, 'goal_sequencer', 'goal_sequencer', [{
            'robot_num': n, 'goal_ids': cfg['goals'], 'home_goal': 0,
            'speed_factor': cfg['speed_factor'], 'cycles': cfg['cycles'],
            'hold_time': cfg['hold_time'], 'route': cfg['route_flat'] or [-1]}])]
        if cfg['goal_delay'] > 0:
            return [TimerAction(period=cfg['goal_delay'], actions=nodes)]
        return nodes
    ids = [cfg['robot_id']] if cfg['robot_id'] else list(range(1, n + 1))
    # q_goal_num indexes give_goal_nr's own table; never pass its `goals` parameter.
    nodes = [_node(PKG, 'give_goal_nr', f'give_goal_r{i}', [{
        'robot_id': i, 'robot_num': n, 'q_goal_num': g, 'speed_factor': cfg['speed_factor']}])
        for i, g in zip(ids, cfg['goals'])]
    if cfg['goal_delay'] > 0:
        return [TimerAction(period=cfg['goal_delay'], actions=nodes)]
    return nodes


_BUILDERS = {'viz': viz_nodes, 'control': control_nodes, 'coord': coord_nodes, 'goals': goal_nodes}
ALL = ('viz', 'control', 'coord', 'goals')


def _launch_setup(context, components, fixed_mode):
    cfg = parse_config(context, components, fixed_mode)
    actions = []
    for c in components:
        actions += _BUILDERS[c](cfg)
    return actions


def generate(components=ALL, mode=None):
    """LaunchDescription for the given components; `mode` pins offline/online for thin files."""
    args = [DeclareLaunchArgument(name, default_value=default, description=desc)
            for name, default, desc in LAUNCH_ARGS if not (mode and name == 'mode')]
    return LaunchDescription(args + [OpaqueFunction(
        function=_launch_setup, kwargs={'components': tuple(components), 'fixed_mode': mode})])
