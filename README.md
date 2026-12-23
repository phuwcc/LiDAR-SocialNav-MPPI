# Lightweight LiDAR-Based Human-Aware Robot Navigation with Time-Aligned MPPI

[Project page](https://phuwcc.github.io/LiDAR-SocialNav-MPPI/) · [Code](https://github.com/TranThang27/MPPI_SocialNavigation) · [Paper](docs/static/paper.pdf) · [Video](https://youtu.be/fcndZvmG5YQ)

Phuc Dinh Van\*, Tong Nguyen Van\*, Sang Tran Ngoc, Duc Manh Do, Thang Tran Viet†, Ngoc Minh Do†
University of Engineering and Technology, Vietnam National University, Hanoi
<sub>\* Equal contribution · † Corresponding authors</sub>

![System overview](docs/images/overview.png)

A social navigation stack for the TurtleBot 4 that perceives people with **only the 2D LiDAR**. A
geometric leg tracker estimates each person's position and velocity, and the Nav2 **MPPI** controller
evaluates social critics at each person's predicted position **at the same time step** as the robot.
A rollout that crosses a person's path after they have passed costs little; one that arrives at the
same place at the same time is strongly penalized.

In simulation (5 levels, 100 runs per method) it reaches the highest safe success rate (**92 %**) of
the five methods compared, with the fewest collisions and the lowest personal-space intrusion. Its
critics add about 1 ms per control cycle. The same plugins and Nav2 configuration run in Gazebo and on
the real robot.

## Components

| Component | What it does |
|---|---|
| `people_tracker` (leg tracker) | Finds legs as small clusters in the scan with geometric rules, pairs them into people, tracks them with a constant-velocity Kalman filter (`/people`). The people's points are removed from the scan (`scan_filtered`). |
| `SocialLayer` (global costmap) | Asymmetric Gaussian aligned with the walking direction, swept along each person's 3 s prediction, with a soft (non-lethal) core. The global path is replanned at 10 Hz, so it goes behind a crossing person and around a standing one. |
| `DynamicHumanCritic` (MPPI) | Comfort term (the same Gaussian at the predicted position, discounted with look-ahead time) plus a short-horizon collision hinge (≤ 3.5 s) that is not discounted. |
| `SocialSpeedCritic` (MPPI) | Penalizes only the velocity component *towards* a nearby predicted person above a distance-dependent limit. |
| `CrossBehindCritic` (MPPI) | Optional crossing-order term: passing behind or waiting is free, cutting in front costs most. |

The local costmap holds only non-human obstacles; timing around people is handled by the critics.

## Repository layout

```
src/
  common/                       shared by simulation and the real robot
    social_nav_msgs             messages / services (Agents, People, ...)
    social_force_model          Social Force Model (header-only)
    social_nav_plugins          SocialLayer + DynamicHuman / SocialSpeed / CrossBehind critics
    people_tracker              LiDAR leg tracker, ground-truth adapter
    social_nav_baselines        ORCA controller, Social-GAN predictor for MP-TEB
    social_nav_bringup          Nav2 config (nav2_turtlebot4.yaml), robot profile, RViz
  simulation/
    human_agents                simulated people: scenarios, behavior trees + Social Force
    human_gazebo                Gazebo plugin and models for people
    social_nav_levels           levels: worlds, maps, scenarios, level generator
    tb4_classic_description     TurtleBot 4 URDF for Gazebo Classic
    social_nav_sim              simulation launch, result logging
  real_robot/social_nav_real    PC side for the real robot: AMCL/SLAM, leg tracker, Nav2, RViz
  third_party/                  teb_local_planner (patched for MP-TEB), costmap_converter
robot/hri/                      code that runs on the robot's Raspberry Pi
scripts/                        build, simulation, benchmark and real-robot scripts
docs/                           project page (GitHub Pages)
```

## Installation

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11.

```bash
git clone https://github.com/TranThang27/MPPI_SocialNavigation.git
cd MPPI_SocialNavigation
sudo apt install ros-humble-navigation2 ros-humble-gazebo-ros-pkgs ros-humble-slam-toolbox
python3 scripts/prepare_deps.py     # fetches missing dependencies into .deps/ (no sudo)
bash scripts/build.bash
```

## Simulation

```bash
bash scripts/sim/run.bash                                   # level 1 with Gazebo + RViz
bash scripts/sim/run.bash world:=level3                     # level1 ... level6
bash scripts/sim/run.bash world:=level5 method:=orca gui:=false
```

The robot drives to the level's goal on its own; each run is written to `.runtime/results/mission_*.json`.

| Level | Scenario |
|---|---|
| 1 | Empty 6×6 m room, one person crossing |
| 2 | 2.5 m corridor, one person walking towards the robot |
| 3 | L-shaped corridor, two people (one appears around the corner) |
| 4 | Furnished room, a standing group of 3 and 2 walking people |
| 5 | Lobby with a 1.6 m door, 6 people |
| 6 | 4 m wide corridor, 8 people walking in both directions (not used in the paper) |

| Argument | Default | Meaning |
|---|---|---|
| `method` | `social_mppi` | `social_mppi` (ours), `mppi`, `proxemic`, `orca`, `teb`, `mp_teb` |
| `people_source` | `leg_tracker` | `ground_truth`: people positions from the simulator |
| `max_speed` | `0.5` | Robot speed limit [m/s] |
| `humans_yield` | `false` | `true`: people also avoid the robot |
| `gui` / `rviz` | `true` | Show Gazebo / RViz |
| `auto_start` | `true` | `false`: do not send the goal automatically |

### Benchmark

```bash
source scripts/env.bash
python3 scripts/sim/benchmark.py compare                       # ours vs. baselines, levels 1-5
python3 scripts/sim/benchmark.py ablation --runs 3             # remove one component at a time
python3 scripts/sim/benchmark.py compare --levels 2 5 --runs 3 # a quick subset
python3 scripts/sim/analyze.py                                 # tables (Markdown / LaTeX)
```

Experiments: `compare`, `tracker`, `sensitivity`, `ablation`, `runtime`. Runs are stored in
`.runtime/experiments/` and resumed if interrupted.

## Real robot (TurtleBot 4)

The Pi runs the hardware bringup and a velocity multiplexer (speed limit, E-stop, collision guard) as the
`hri-robot` service. The default robot is `robot1` at `10.11.101.38`, ROS domain 0, with a Fast DDS
discovery server on the Pi; override with `TB4_ROBOT_IP`, `TB4_NAMESPACE`, `TB4_ROS_DOMAIN_ID`.

```bash
bash robot/deploy.bash              # copy robot/hri to the Pi, build, restart hri-robot
bash scripts/real/check.bash        # check scan / odom / TF / clock / velocity path
bash scripts/real/run.bash          # AMCL on map "room" + leg tracker + Nav2 + RViz
bash scripts/real/run_baseline.bash # default Nav2 without the leg tracker, for comparison
bash scripts/real/teleop.bash       # keep it open: key `e` = E-STOP
```

Set the initial pose with **2D Pose Estimate** if needed, then send a **2D Goal Pose** in RViz.

| Argument | Default | Meaning |
|---|---|---|
| `localization` | `amcl` | `slam`: build a new map; `odom`: no map |
| `map` | `room` | map name in `social_nav_real/maps` or a `.yaml` path |
| `max_speed` | `0.2` | at most 0.306 m/s |
| `social_scale` | `0.6` | size of the Gaussian around people relative to simulation |
| `predictive_replan` | `true` | global planner avoids each person's 3 s predicted path |
| `replan_rate` | `10` | global replanning rate [Hz] |
| `people` | `leg_tracker` | `none`: plain Nav2 (same as `run_baseline.bash`) |

Build a new map:

```bash
bash scripts/real/run.bash localization:=slam navigation:=false   # terminal 1
bash scripts/real/teleop.bash                                     # terminal 2: drive a closed loop slowly
bash scripts/real/save_map.bash room2                             # terminal 3
bash scripts/real/run.bash map:=room2
```

## Citation

```bibtex
@misc{van2026lightweight,
  title     = {Lightweight LiDAR-Based Human-Aware Robot Navigation with Time-Aligned MPPI},
  author    = {Van, Phuc Dinh and Van, Tong Nguyen and Ngoc, Sang Tran and Do, Duc Manh and Viet, Thang Tran and Do, Ngoc Minh},
  howpublished = {\url{https://github.com/TranThang27/MPPI_SocialNavigation}},
  year      = {2026}
}
```

## Acknowledgements

This workspace builds on [HuNavSim](https://github.com/robotics-upo/hunav_sim),
[lightsfm](https://github.com/robotics-upo/lightsfm), [people](https://github.com/wg-perception/people),
[teb_local_planner](https://github.com/rst-tu-dortmund/teb_local_planner) and
[turtlebot4_ws](https://github.com/phuwcc/turtlebot4_ws). See [THIRD_PARTY.md](THIRD_PARTY.md) and
[licenses/](licenses/) for sources, commits and licenses.
