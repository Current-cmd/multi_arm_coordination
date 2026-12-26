# multi_arm_coordination

This program implements a coordination method for multiple robot arms (Franka Panda).

Multiple robot arms work in a shared workspace. A target is assigned to each robot. Collision checkings are performed and coordinated trajectories leading all the robots to their targets concurrently without collision are generated with three trajectory replanning strategies:
(1) offline replanning: proportionally slowing down;
(2) offline replanning: delaying;
(3) online replanning: updating temporary goals according to current motion state.

## Demo

Seven Panda arms in a row, online re-planning, one full `route:=tour` turn: every robot visits four goals and
returns home (five re-coordinated rounds, about 2 minutes in real time; the GIF plays at 6x speed).

![7-robot online coordination, one tour turn (6x speed)](docs/media/demo_7robots_tour.gif)

| Neighbouring arms working close together (clearance 2.8 cm) | Mid-tour, side view with end-effector trails |
|---|---|
| ![Front view of the seven arms](docs/media/seven_robots_front.jpg) | ![Side view of the seven arms mid-tour](docs/media/seven_robots_tour.jpg) |

RViz shows each arm, the closest points between neighbouring arms with their clearance (red below the
collision margin), the end-effector trails, the goals (spheres) and each robot's status. Recorded with
`tools/record_turn.sh`:

```bash
ros2 launch franka_coord sim.launch.py mode:=online robot_num:=7 loop:=true route:=tour cycles:=1 rviz_fullscreen:=true
```

CPU, GPU and temperatures during that run (GTX 1060 laptop, 12 threads), from `tools/sysmon.py` and
`tools/plot_sysmon.py`; dotted lines mark the start of each round:

![CPU/GPU usage and temperatures during the 7-robot turn](docs/media/sysmon_7robots.png)

## ROS 2 Jazzy (simulation)

The simulation path runs on ROS 2 Jazzy (Ubuntu 24.04). The last ROS 1 (catkin) version is tagged `ros1-final`;
the real-robot (`_rm_`, libfranka) nodes are not ported yet.

### Build
```bash
mkdir -p ~/franka_coord_ws/src && ln -s <path-to>/multi_arm_coordination ~/franka_coord_ws/src/
cd ~/franka_coord_ws && rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
```

### Run
```bash
ros2 launch franka_coord sim.launch.py mode:=offline robot_num:=3 goals:='[6,9,10]'
ros2 launch franka_coord sim.launch.py mode:=online  robot_num:=2 goals:='[6,9]'
ros2 launch franka_coord sim.launch.py mode:=offline rviz:=false    # headless
ros2 launch franka_coord sim.launch.py mode:=online robot_num:=7 loop:=true            # cycle forever
ros2 launch franka_coord sim.launch.py mode:=offline loop:=true cycles:=3 hold_time:=1  # 3 cycles
ros2 launch franka_coord sim.launch.py mode:=online robot_num:=7 loop:=true route:=tour cycles:=1  # one long turn
```
One `robot_num` drives every node. `goals` are indices into the goal table in
`include/franka_coord/goal_table.hpp` (default: the pattern 6, 9, 10, 4 repeated, e.g. `[6,9,10]`).
With `loop:=true` the robots keep cycling goals -> home -> goals ..., and every round is re-coordinated
from the robots' current states; `cycles:=0` (default) loops forever. `route:=tour` makes each turn longer:
every robot visits four goals (the default pattern shifted one place per stop) before going home, i.e.
five re-coordinated rounds per cycle; `route:='[[6,9],[9,6]]'` gives explicit stops (one goal per robot each). `speed_factor:=0.02` makes every
move about 2.5x slower. RViz shows each arm, the closest points between arms with
their clearance (red below the collision margin), end-effector trails and goals; `/coord_viz/min_distance`
publishes the real collision-mesh clearance, the same geometry the coordinators check. For the multi-terminal workflow use
`viz.launch.py`, `control_{offline,online}.launch.py`, `coord_{offline,online}.launch.py` and
`give_goals.launch.py` with the same `robot_num`.

### Test
```bash
colcon test --packages-select franka_coord --ctest-args -j1 && colcon test-result --verbose
```

### Changes vs the ROS 1 code
- Collision checking uses the Panda's real collision meshes (MoveIt + FCL, gripper included) with a clearance
  margin (`collision_margin:=0.03` m). The original modelled each arm as a line through the link origins with a
  0.09 m radius and no gripper, so the real arms could touch (measured: 0.2 cm clearance). Now: >= 3.7 cm offline,
  >= 1.3 cm online (the online scheme is heuristic: the waiting robot re-plans its path while moving).
- Online re-planning no longer diverges when a temporary goal is raised while the robot is moving (a joint could
  spin off to hundreds of radians); steps that break the velocity/acceleration limits fall back to a bounded step.
- Real-time playback (the ROS 1 controllers ran 10x faster than the delays the coordinator computed), sub-second start times.
- Correct segment-segment distance (the old routine missed collisions and produced NaN), full-range delay search,
  online robots park one sample before the first colliding sample, blocked pairs are reported instead of hanging.
- Known limitations: `offline_replanning_mode:=2` behaves like mode 1 (slow-down was never wired up in the source);
  online priority cycles between 3+ robots can deadlock. Goal 7/8 next to goal 1/2/3/4/9 on the robot to its
  right blocks (the arms intersect at the goal).

## Instruction (ROS 1)
### 1. Run the program in simulation

Open up four terminals and run the following commands.

1.1 Offline replanning
```
$ roslaunch franka_coord coord_offline.launch
$ rosrun franka_coord coord_offline_all
$ roslaunch franka_coord control_offline.launch
$ roslaunch franka_coord give_goals.launch
```
1.2 Online replanning
```
$ roslaunch franka_coord coord_online.launch
$ rosrun franka_coord coord_online_all
$ roslaunch franka_coord control_online.launch
$ roslaunch franka_coord give_goals.launch
```

### 2. Run the program on real robots (Franka Panda)

Run the program on n (n>=2) Franka Panda robots
- n computers (PC1, PC2, PC3, ...), each connect to a robot. PC 1 is set as the master. The coordinators and goal assignments are performed on PC1. The state reading and controller are performed on each PC.
- modify the variable robot_num in coord_offline_all.cpp and coord_online_all.cpp to set the robot number
- modify the robot IP address in control_offline_rm_rx.cpp

2.1 Offline replanning

PC 1
```
$ rosrun franka_coord control_offline_rm_r1
$ rosrun franka_coord read_state_r1
$ roslaunch franka_coord coord_offline_rm.launch
$ rosrun franka_coord coord_offline_all
$ roslaunch franka_coord give_goals_r1.launch
$ roslaunch franka_coord give_goals_r2.launch
```
PC 2
```
$ rosrun franka_coord control_offline_rm_r2
$ rosrun franka_coord read_state_r2
```

2.2 Online replanning

PC 1
```
$ rosrun franka_coord control_online_rm_r1
$ rosrun franka_coord read_state_r1
$ roslaunch franka_coord coord_online_rm.launch
$ rosrun franka_coord coord_online_all
$ roslaunch franka_coord give_goals_r1.launch
$ roslaunch franka_coord give_goals_r2.launch
```
PC 2
```
$ rosrun franka_coord control_offline_rm_r2
$ rosrun franka_coord read_state_r2
```
