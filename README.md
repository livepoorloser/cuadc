<div align="center">

# CUADC

### 大型多旋翼自主飞行与精准投放系统

面向复杂室外任务的 ROS / PX4 飞行系统，集成 RTK 定位、RGB-D 感知、视觉伺服、轨迹控制与舵机投放。

[![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros)](http://wiki.ros.org/noetic)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![Flight Stack](https://img.shields.io/badge/Flight_Stack-PX4_%2B_MAVROS-0053A0)](https://px4.io/)
[![Perception](https://img.shields.io/badge/Perception-RTK_%2B_RGB--D-2E8B57)](#system-architecture)
[![License](https://img.shields.io/badge/license-mixed-informational)](#license)

<img src="docs/media/cuadc-platform.png" alt="CUADC large multirotor platform" width="820">

</div>

CUADC 是一套在真实大型多旋翼平台上完成自主起飞、航点飞行、目标搜索、视觉对准、载荷投放、返航与降落的完整任务代码。系统以有限状态机组织飞行阶段，支持 RTK 或视觉位姿输入，并通过 MAVROS 向 PX4 输出位置或速度指令。

> 本仓库公开任务层、感知层、地图与仿真代码。原项目中的 `qfrtk_t3` 厂商 GNSS 驱动因缺少可核验的开源许可证而未收录；接入方式见 [Hardware Interfaces](#hardware-interfaces)。

## Codebase Overview

```text
cuadc/
├── cuadc/                 # 飞行状态机、航点/轨迹控制、起降与舵机控制
├── cuadc_vision/          # RGB-D 桶口检测、深度筛选与目标坐标解算
├── cuadc_visual_drop/     # bucket / color / auto 三模式视觉伺服投放
├── fsm_msgs/              # 飞行状态消息
├── occupancy_grid_map/    # 深度/点云占据栅格与膨胀地图
├── rtk_convert/           # RTK 经纬度到局部坐标及航向转换
├── simluation/            # PX4 SITL、Gazebo 世界与机型资源（保留原目录名）
├── docs/media/            # README 图片资源
└── THIRD_PARTY_NOTICES.md # 第三方组件与许可证说明
```

| Package | Responsibility | Main output |
| --- | --- | --- |
| `cuadc` | 任务状态机、航点与多项式轨迹、起降、舵机投放 | MAVROS 位置/速度设定值、FSM 状态 |
| `cuadc_vision` | AAMED 椭圆检测、深度与面积筛选、桶口定位 | 机体系与全局系目标点 |
| `cuadc_visual_drop` | 像素误差 PID、三种目标模式、指令仲裁 | 视觉速度指令与一次性投放触发 |
| `rtk_convert` | RTK 坐标原点、ENU 局部坐标与航向计算 | 本地里程计/位姿 |
| `occupancy_grid_map` | RGB-D、激光或点云射线更新与障碍膨胀 | 占据点云与膨胀地图 |
| `fsm_msgs` | 跨节点共享飞行阶段 | `fsm_msgs/fsm` |

## System Architecture

```mermaid
flowchart LR
    RTK["RTK GNSS / external driver"] --> CONVERT["rtk_convert\nENU pose + yaw"]
    CAM["RGB-D camera"] --> VISION["cuadc_vision\nAAMED + depth filtering"]
    CAM --> MAP["occupancy_grid_map\nraycasting + inflation"]
    CONVERT --> FSM["cuadc mission FSM"]
    VISION --> FSM
    VISION --> DROP["cuadc_visual_drop\nbucket / color / auto"]
    FSM --> MUX["setpoint mux"]
    DROP --> MUX
    MUX --> MAVROS["MAVROS"]
    MAVROS --> PX4["PX4 flight controller"]
    FSM --> SERVO["payload servo"]
```

The setpoint multiplexer gives the mission controller ownership during takeoff, waypoint flight and landing, then hands velocity control to the visual servo only in the alignment state. This keeps multiple nodes from publishing conflicting commands to PX4.

## Flight Demo

<div align="center">

[<img src="docs/media/cuadc-flight-demo.jpg" alt="CUADC outdoor flight demo" width="820">](https://github.com/livepoorloser/cuadc/releases/tag/demo-2026-08)

**[Watch the full 5-minute outdoor flight test](https://github.com/livepoorloser/cuadc/releases/tag/demo-2026-08)**

</div>

The demonstrated platform is a custom large multirotor with a protected perimeter frame, onboard compute, RTK positioning, downward sensing and a payload release mechanism. The release asset is kept outside the Git history so clones remain lightweight.

## Mission Flow

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> TAKEOFF
    TAKEOFF --> HOVER
    HOVER --> EXEC_WAYPOINT
    EXEC_WAYPOINT --> EXEC_VISION_SCAN
    EXEC_VISION_SCAN --> EXEC_VISION: target acquired
    EXEC_VISION --> EXEC_WAYPOINT: payload released
    EXEC_WAYPOINT --> RETURN: mission complete
    RETURN --> LANDING
    LANDING --> [*]
```

- **Autonomous mission FSM**: explicit ownership of initialization, takeoff, hover, waypoint, scan, visual control, return and landing phases.
- **Flexible positioning**: selectable RTK or vision pose source with configurable local origin and mission boundary.
- **Trajectory execution**: waypoint following plus polynomial spline generation with velocity and acceleration limits.
- **RGB-D target localization**: ellipse candidates are filtered by apparent size, physical diameter, depth and point-cloud consistency.
- **Three visual modes**: `bucket` reuses the ellipse detector, `color` finds an HSV-segmented block, and `auto` prefers the bucket target with color fallback.
- **Safe release logic**: pixel tolerance, stable-frame count, altitude window, one-shot gating and disabled-by-default servo output.
- **Simulation support**: Gazebo world, PX4 SITL launch assets and a RealSense-equipped vehicle model are included for integration work.

## Requirements

- Ubuntu 20.04 and ROS Noetic
- PX4 Autopilot, MAVROS and GeographicLib datasets
- OpenCV, Eigen3 and PCL
- Intel RealSense ROS driver or equivalent aligned RGB/depth topics
- A compatible RTK receiver driver publishing `sensor_msgs/NavSatFix`
- A PWM/servo interface compatible with the configured MAVROS command path

Typical ROS dependencies can be installed with:

```bash
sudo apt update
sudo apt install ros-noetic-mavros ros-noetic-mavros-extras \
  ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-pcl-ros \
  ros-noetic-realsense2-camera libeigen3-dev libopencv-dev libpcl-dev
sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
```

## Build

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/livepoorloser/cuadc.git
cd ..
catkin_make
source devel/setup.bash
```

The repository root is a Catkin source collection rather than a single package. Clone it directly under `catkin_ws/src` so all packages are discovered together.

## Run

### Real flight mission

1. Review the topic namespace, RTK origin, flight boundary, waypoints, heights and accuracy thresholds in `cuadc/config/CUADCparamters_exp.yaml`.
2. Start PX4, MAVROS, the camera driver and the external RTK receiver driver.
3. Start perception, then the mission controller:

```bash
roslaunch cuadc_vision cuadc_vision.launch
roslaunch rtk_convert rtk_test.launch
roslaunch cuadc cuadc_exp.launch
```

### Visual alignment without payload release

```bash
roslaunch cuadc_visual_drop auto_hover_to_visual.launch \
  namespace:=/Drone_3 drop_enabled:=false start_servo:=false
```

Available modes are `bucket`, `color` and `auto`. Keep `drop_enabled` and `start_servo` false until topics, axes, scale, altitude limits and emergency procedures have been verified with propellers removed.

### Simulation

The `simluation/` folder contains the original Gazebo world, vehicle SDF and SITL launch file. Install or copy these assets into the corresponding PX4 / `mavlink_sitl_gazebo` resource paths, then adapt model and world lookup paths to your PX4 version before running the launch files under `cuadc/launch/`.

## Configuration

| File | Purpose |
| --- | --- |
| `cuadc/config/CUADCparamters_exp.yaml` | Field waypoints, flight envelope, pose source, accuracy and trajectory limits |
| `cuadc/config/CUADCparamters_visual_drop.yaml` | Mission parameters for visual-drop integration |
| `cuadc_vision/config/camera.yaml` | Intrinsics, RGB/depth topics and ellipse/depth thresholds |
| `cuadc_visual_drop/config/visual_drop.yaml` | HSV range, pixel PID gains, velocity limits and release guards |
| `rtk_convert/config/rtk_param.yaml` | RTK input topics and local coordinate settings |

## Hardware Interfaces

The unpublished `qfrtk_t3` component in the original workspace acted only as the GNSS receiver adapter. Replace it with any licensed ROS driver that publishes the message types and topic names expected by `rtk_convert`, or remap those topics in the launch/config files. No vendor protocol implementation is required by the rest of this repository.

## Safety

This code controls a large autonomous aircraft and a physical release mechanism. Bench-test state transitions and coordinate frames first; confirm RC takeover, geofence, failsafe and kill-switch behavior; operate only in a legally permitted, isolated flight area. The included parameters are records of one platform, not safe defaults for another aircraft.

## License

Original project code is provided under the BSD 3-Clause License. Vendored or derived components retain their upstream licenses: AAMED is GPL-2.0, the occupancy mapping component is GPL-3.0, and the GCOPTER `BandedSystem` utility is MIT. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) and the license files located with those components.

## Acknowledgements

- [AAMED](https://github.com/Li-Zhaoxi/AAMED) for arc-adjacency-matrix ellipse detection.
- [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) for the banded linear system utility used by the trajectory code.
- [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) and the FAST-Lab planning ecosystem for the occupancy mapping lineage.
