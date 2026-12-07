# RL as a meta-controller for MPPI: D* Lite + Nav2 MPPI + PPO in ROS 2

This repository contains the code, trained models and raw results for the IAVVC 2027 paper
by **Norbert Markó, Szabolcs Stippinger and Ernő Horváth** (Vehicle Industry Research Center,
Széchenyi István University, Győr). The work builds on Szabolcs Stippinger's MSc thesis
([original repository](https://github.com/szabolcs-lab/diplomamunka_ws)).

Project page: <https://jkk-research.github.io/rl_mppi_meta_controller/>

## Idea

End-to-end learned controllers are hard to verify. Classical planners and controllers are
easier to verify, but they depend on hand-tuned parameters that may not generalize. This
work studies an architecture between the two: reinforcement learning (RL) **does not output
motion commands**. Instead, it acts as a **meta-controller** that sets the parameters of an
established local controller.

```
               occupancy grid                 planned path
 map_publication ───────────► D* Lite planner ─────────────► Nav2 MPPI controller ──► /cmd_vel
                              (incremental replanning)              ▲
                                                                    │ 5 bounded parameters
    odom, LiDAR, path ──► state (17-dim) ──► PPO agent ─────────────┘ (set_parameters service)
```

* **Global planner:** D* Lite with incremental replanning when the map changes.
* **Local controller:** the unchanged Model Predictive Path Integral (MPPI) controller from Nav2.
* **Meta-controller:** a PPO agent that picks five MPPI parameters at the start of each episode.

The RL output is clipped to a bounded box, and the controller itself is unchanged. The
controller's structure and constraint handling are therefore preserved, and every parameter
the agent chooses is logged, so the learned component can be audited.

### Action space

The policy outputs a 5-dimensional action, which is clipped to `[-1, 1]` and mapped linearly
to the ranges below (`hibrid_ai_pkg/ppo_trainer.py`, `start_episode`):

| MPPI parameter                          | Range       | Meaning                           |
|-----------------------------------------|-------------|-----------------------------------|
| `FollowPathMPPI.vx_max`                 | 0.20 – 0.65 | max. linear velocity (m/s)        |
| `FollowPathMPPI.wz_max`                 | 1.00 – 2.50 | max. angular velocity (rad/s)     |
| `FollowPathMPPI.vx_std`                 | 0.06 – 0.20 | sampling std. of linear velocity  |
| `FollowPathMPPI.wz_std`                 | 0.20 – 0.45 | sampling std. of angular velocity |
| `FollowPathMPPI.CostCritic.cost_weight` | 0.50 – 8.00 | obstacle cost weight              |

### State and reward

* **State (5 + 12 values, normalized):** goal distance, linear and angular velocity, minimum
  LiDAR range, cross-track error to the planned path, and the minimum range in each of 12
  LiDAR sectors.
* **Reward per step:** progress toward the goal, minus a time penalty, the cross-track error,
  a command-change ("energy") penalty and a near-obstacle penalty.
* **Terminal rewards:** goal +50, collision −50, stuck −20, timeout −10.

One launch runs one episode, and the action is chosen once, at the start of the episode.
A separate policy is trained for each map (`ppo_runs/grid_{1,2,3}`).

## Validation setup

* **Scenarios:** three maps of increasing complexity. Each has a matching occupancy grid
  (`simulation_resources_pkg/maps/occupancy_grid_N.csv`) and Gazebo world
  (`simulation_resources_pkg/worlds/custom_world_N.sdf`), generated from the same wall
  description by `simulation_resources_pkg/generate_codes/static_general_map_N.py`.
* **Static and dynamic variants:** in the dynamic variant, `dynamic_obstacles_pkg` places a
  box on the planned path 17–20 s after the start and adds it to the map, so the planner
  has to replan.
* **Baselines:** A*, D* Lite and RRT*, each with Nav2 MPPI at fixed, hand-tuned parameters.
* **Metrics** (`metrics_pkg/metrics_log.py`, the same logger for every method): success,
  collision count and duration, time in the danger zone (closer than 0.8 m to an obstacle),
  path deviation (mean, max, RMS), detour ratio, execution time, stop ratio, and command
  smoothness (energy).

### Results in brief

* **Static scenarios:** the hybrid system performed comparably to the classical planners.
  All methods except RRT* reached the goal without collision.
* **Dynamic scenarios:** the hybrid system completed every run without collision, while
  D* Lite with default parameters collided once. The hybrid system reduced execution time
  by 6–9% relative to D* Lite.

Raw data in this repository:

| Path                                 | Content                                                      |
|--------------------------------------|--------------------------------------------------------------|
| `metrics_runs/osszes_eredmeny.csv`   | one row per evaluation run, all methods and maps             |
| `ppo_runs/grid_N/best_latest.pth`    | trained policy used for evaluation on map N                  |
| `ppo_runs/grid_N/global_metrics.csv` | training log: chosen MPPI parameters and outcome per episode |
| `ppo_runs/grid_N/run_*/`             | per-episode checkpoints and metrics                          |

The CSV column names are in Hungarian: `modszer` = method, `palya` = map,
`vegrehajtasi_ido` = execution time, `utkozesek` = collisions, `sikeres` = success,
`atlag_elteres` / `max_elteres` / `rms_palyaelteres` = mean / max / RMS deviation,
`megtett_ut` = distance travelled, `kerulo_arany` = detour ratio, `stop_arany` = stop ratio,
`danger_arany` = danger ratio, `utkozes_idotartam` = collision duration, `energia` = energy.

## Packages

| Package                    | Role                                                                                  |
|----------------------------|---------------------------------------------------------------------------------------|
| `hibrid_ai_pkg`            | hybrid system: D* Lite, PPO trainer (`ppo_trainer`) and evaluation node (`ppo_product`) |
| `a_star_pkg`               | A* baseline with Nav2 MPPI                                                            |
| `d_star_lite_pkg`          | D* Lite baseline with Nav2 MPPI                                                       |
| `rrt_star_pkg`             | RRT* baseline with Nav2 MPPI                                                          |
| `dynamic_obstacles_pkg`    | spawns the dynamic obstacle and updates the occupancy grid                            |
| `metrics_pkg`              | unified metric logger used by every method                                            |
| `simulation_resources_pkg` | maps, Gazebo worlds, robot model and map generators                                   |

`hibrid` is the Hungarian spelling of "hybrid"; the package name is kept as it is.

## Requirements

* Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress
* Nav2 with the MPPI controller (`nav2_controller`, `nav2_lifecycle_manager`, `nav2_msgs`),
  `ros_gz_bridge`, `tf2_ros`, `rviz2`
* Python: PyTorch, NumPy
* `git`, `colcon`, `rosdep`

## Installation

The repository root is the colcon workspace root; the packages are in `src/`.

```bash
git clone -b ppo https://github.com/jkk-research/rl_mppi.git ~/rl_mppi
```

```bash
cd ~/rl_mppi
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run every `ros2 launch` command below **from the workspace root** (`~/rl_mppi`). Models are
loaded from `./ppo_runs`, and results are written to `./metrics_runs` and `./ppo_runs`.

## Running

In the commands below, `N` is the map number: 1, 2 or 3.

### 1. Start the simulation (separate terminal)

```bash
cd ~/rl_mppi/src/simulation_resources_pkg/worlds && ign gazebo -r custom_world_N.sdf
```

### 2. Baselines (A*, D* Lite, RRT*)

```bash
ros2 launch <pkg> <static|dynamic>_launch.py map_file:=occupancy_grid_N.csv
```

`<pkg>` is `a_star_pkg`, `d_star_lite_pkg` or `rrt_star_pkg`. For example:

```bash
ros2 launch d_star_lite_pkg dynamic_launch.py map_file:=occupancy_grid_2.csv
```

### 3. Training the PPO meta-controller

One launch is one episode. The node shuts down at the end of the episode, and the next launch
continues from `ppo_runs/grid_N/best_latest.pth`. Restart Gazebo (or reset the robot) between
episodes.

```bash
ros2 launch hibrid_ai_pkg trainer_grid_N_launch.py map_file:=occupancy_grid_N.csv
```

### 4. Evaluating the hybrid system

```bash
ros2 launch hibrid_ai_pkg static_grid_N_launch.py map_file:=occupancy_grid_N.csv
```

```bash
ros2 launch hibrid_ai_pkg dynamic_grid_N_launch.py map_file:=occupancy_grid_N.csv
```

The launch file number and the map number must match, because each launch file loads the
policy trained on that map.

### 5. RViz2 for visualization

Start RViz2 with one of the layouts in simulation_resources_pkg/rviz.

Usage:
```bash
    ros2 launch simulation_resources_pkg rviz_launch.py                     # overview
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=mppi        # robot-centred MPPI view
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=planner     # global planner comparison
    ros2 launch simulation_resources_pkg rviz_launch.py layout:=all         # all three windows at once
    ros2 launch simulation_resources_pkg rviz_launch.py rviz_config:=/abs/path/my.rviz
```

## Troubleshooting

* **`lifecycle_manager` exits with `libdiagnostic_updater.so: cannot open shared object file`:**
  the ROS packages are only partly upgraded, and Nav2 needs a newer `diagnostic_updater`.
  Without the lifecycle manager the MPPI controller is never activated. Upgrade the ROS
  packages together:

  ```bash
  sudo apt update && sudo apt upgrade 'ros-humble-*'
  ```

* **Endless `TF_OLD_DATA ignoring data from the past` warnings:** more than one Gazebo instance
  is running and publishing conflicting `/clock` and odometry. Check with
  `pgrep -af "ign gazebo"` and stop the extra instances.
* **`Várakozás path-ra...` ("waiting for path") for a while at startup:** this is normal. The
  first D* Lite plan is computed in Python on a 200×200 grid; the run starts once the path is
  published.

## Citation

The paper has been accepted to IAVVC 2027. The entry will be completed once the proceedings
are published.

```bibtex
@inproceedings{marko2027rlmppi,
  author    = {Mark{\'o}, Norbert and Stippinger, Szabolcs and Horv{\'a}th, Ern{\H{o}}},
  title     = {TODO: final paper title},
  booktitle = {IEEE International Automated Vehicle Validation Conference (IAVVC)},
  year      = {2027}
}
```

## Acknowledgements

Based on the MSc thesis of Szabolcs Stippinger at Széchenyi István University.
