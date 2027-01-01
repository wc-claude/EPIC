<!--
 * @Author: ning-zelin zl.ning@qq.com
 * @Date: 2025-03-12 21:29:31
 * @LastEditors: ning-zelin zl.ning@qq.com
 * @LastEditTime: 2025-04-03 16:54:30
 * @Description: 
 * 
 * Copyright (c) 2025 by ning-zelin zl.ning@qq.com, All Rights Reserved. 
-->
<div align = "center">
  <h1>
    EPIC: Exploring on Point Clouds 
  </h1>
</div>
<div align = "center">
  <h2>
    A Lightweight LiDAR-Based AAV Exploration Framework for Large-Scale Scenarios
  </h2>
</div>
<div align="center">
  <strong>
        Shuang Geng<sup>*</sup>,
        Zelin Ning<sup>*</sup>,
        Fu Zhang, and
        Boyu Zhou<sup>†</sup>
  </strong>
  <p>
    <sup>*</sup>Equal Contribution;&nbsp;
    <sup>†</sup>Corresponding Author
  </p>
  <a href="https://ieeexplore.ieee.org/document/10945408"><img src="https://img.shields.io/badge/Paper-IEEE RAL-004088.svg"/></a>
  <a href='https://arxiv.org/pdf/2410.14203.pdf'><img src='https://img.shields.io/badge/arXiv-2410.14203-red' alt='arxiv'></a>
  <a href='https://www.bilibili.com/video/BV1nrx5eaESY/?spm_id_from=333.1387.homepage.video_card.click&vd_source=07945b0b56417e213633c9332f4f4716'><img alt="Video" src="https://img.shields.io/badge/BiliBili-Video-purple"/></a>
</div>

## 💡 News
* **[2025.03.28]** **EPIC** is officially published by RAL ! 
* **[2025.03.12]** The source code of **EPIC** is released !
* **[2025.03.08]** **EPIC** is accepted by RAL 2025 🚀 !

## 📜 Introduction

**EPIC** (**E**xploring on **P**o**I**nt **C**louds) is a lightweight LiDAR-based AAV (Autonomous Aerial Vehicle) exploration framework that directly exploits point cloud data to explore large-scale environments. Experimental results demonstrate that our framework achieves faster exploration while significantly reducing memory consumption. (Click the image to view the video)

[![video](misc/overview.png)](https://www.bilibili.com/video/BV1nrx5eaESY/?spm_id_from=333.1387.homepage.video_card.click&vd_source=07945b0b56417e213633c9332f4f4716)

Please cite our paper if you use this project in your research:

```
@ARTICLE{10945408,
  author={Geng, Shuang and Ning, Zelin and Zhang, Fu and Zhou, Boyu},
  journal={IEEE Robotics and Automation Letters}, 
  title={EPIC: A Lightweight LiDAR-Based AAV Exploration Framework for Large-Scale Scenarios}, 
  year={2025},
  volume={10},
  number={5},
  pages={5090-5097},
  keywords={Point cloud compression;Autonomous aerial vehicles;Memory management;Laser radar;Trajectory;Surface treatment;Real-time systems;Planning;Navigation;Faces;Aerial systems: perception and autonomy;motion and path planning;aerial systems: applications},
  doi={10.1109/LRA.2025.3555878}}

```
Please kindly star ⭐️ this project if it helps you. We take great efforts to develop and maintain it 😁.

## 🛠️ Installation

> This branch is a native **ROS 2** port. The original ROS 1 (Noetic) version is on `main`.

### Test Environment
* Ubuntu 22.04
* ROS 2 Humble (`ros-humble-desktop`) and colcon (`python3-colcon-common-extensions`)
* C++17

### 🚀 Quick Start

#### Clone the repository and build
```bash
git clone -b claude/ros2-humble https://github.com/wc-claude/EPIC.git
cd EPIC
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```
No other packages are needed. Two optional notes:

* `sudo apt install libglfw3-dev` before building also builds the GPU version of the LiDAR simulator. Without it the LiDAR is simulated on the CPU, which needs no graphics card but is slower.
* If the build runs out of memory, use `colcon build --symlink-install --parallel-workers 1`.

If you built this folder with ROS 1 before, delete its old `build` and `devel` folders first.

#### Download dataset
Download the simulation maps from the authors' [Google Drive](https://drive.google.com/drive/folders/1tuoVo8PL1m2cmmufkHpu4e7hK36WhJs3?usp=drive_link) and move them to `src/MARSIM/map_generator/resource`:

```bash
mkdir -p src/MARSIM/map_generator/resource
mv /path/to/downloaded/maps/*.pcd src/MARSIM/map_generator/resource/
```
The files must be called `garage.pcd`, `cave.pcd` and `factory.pcd`. There is no need to build again.

#### Run program
```bash
source install/setup.bash
ros2 launch epic_planner garage.launch.py
```
You can replace `garage` with `cave` or `factory`. Once the drone has appeared, start it with `2D Goal Pose` in RViz (click anywhere in the map), or from another terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {orientation: {w: 1.0}}}"
```

| Argument | Values | Meaning |
| --- | --- | --- |
| `use_gpu:=` | `auto` (default), `true`, `false` | Simulate the LiDAR with OpenGL or on the CPU. `auto` uses OpenGL if it was built and works on this machine. |
| `rviz:=` | `true` (default), `false` | Open RViz. Use `false` in a terminal without a display, such as plain SSH. |
| `map_file:=` | a path | Use a `.pcd` file from somewhere else. |

## ⚠️ Known Issues

* If the terminal keeps showing `no odom`, the planner is not getting LiDAR data. Look further up for an error from the LiDAR renderer, and try `use_gpu:=false`.
* With `use_gpu:=false`, a large map can take about half a minute to get ready, and the LiDAR may update only a few times per second.
* These parts of the original repository are not needed by the simulation and have not been ported. They are still ROS 1 code and are not built: `MARSIM/test_interface`, `MARSIM/Utils/rviz_plugins`, `MARSIM/Utils/uav_utils`, the serial encoder/decoder and unused messages in `quadrotor_msgs`, and the unused sources `planning_visualization`, `process_msg.cpp`, `traj_generator.cpp`, `fast_planner_node.cpp`, `local_explore_fsm.h`, `bubble_viszer.hpp` and `dynamics_test.launch`.


## 🤓 Acknowledgments

We would like to express our gratitude to the following projects, which have provided significant support and inspiration for our work:
- [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER): A general-purpose trajectory optimizer for multicopters, our local planner is based on it.
- [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL): An efficient framework for fast UAV exploration from which our global planner draws inspiration.
- [MARSIM](https://github.com/hku-mars/MARSIM): A lightweight point-realistic simulator for LiDAR-based UAVs upon which our simulator is built.
- [FALCON](https://github.com/HKUST-Aerial-Robotics/FALCON): An efficient framework for fast UAV exploration, from which our method for constructing topological maps draws inspiration.
