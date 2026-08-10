# CUADC Visual Drop（三模式视觉投放）

本包在不替换原 `cuadc` 悬停、定点、返航和降落控制的前提下，增加独立的像素差 PID 视觉投放控制。

支持三种模式：

- `bucket`：复用 `cuadc_vision` 的桶口椭圆检测结果；
- `color`：HSV + 轮廓 + 椭圆拟合识别直径 1 m 的蓝色色块；
- `auto`：桶口有效时优先桶口，桶口失效时使用蓝色色块保底。

## 快速编译

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

依赖：

```bash
sudo apt install ros-noetic-cv-bridge python3-opencv python3-numpy
```

## 启动前提

以下部分不会由本包启动：

1. RTK、MAVROS、`rtk_convert`；
2. 下视 RGB 相机；
3. `auto`/`bucket` 模式所需的对齐深度图。

至少确认：

```bash
rostopic echo -n 1 /Drone_3/mavros/state
rostopic hz /Drone_3/mavros/local_position/pose
rostopic hz /Drone_3/camera/color/image_raw
```

## 从悬停进入视觉的测试任务

默认使用 `cuadc/config/CUADCparamters_visual_drop.yaml`：

```text
TAKEOFF -> HOVER(0,0,2m)
        -> EXEC_WAYPOINT(第1个点)
        -> EXEC_VISION_SCAN
        -> EXEC_VISION
        -> 第2个点
        -> RETURN -> LANDING
```

### Color

```bash
roslaunch cuadc_visual_drop color_hover_to_visual.launch \
  drop_enabled:=false
```

### Bucket

```bash
roslaunch cuadc_visual_drop bucket_hover_to_visual.launch \
  drop_enabled:=false
```

### Auto

```bash
roslaunch cuadc_visual_drop auto_hover_to_visual.launch \
  drop_enabled:=false
```

首次联调必须保持 `drop_enabled:=false`。此时对准成功会发布 `visual_drop/done=true`，但不会驱动舵机。

## 真实投放

完成拆桨、空载、方向、悬停闭环和人工接管检查后：

```bash
roslaunch cuadc_visual_drop auto_hover_to_visual.launch \
  drop_enabled:=true \
  drop_channel:=1 \
  start_servo:=true
```

通道可选：`1`、`2`、`both`。

## 控制权

原 `cuadc_node` 的输出被 remap 到：

- `control/main_setpoint_raw`
- `control/main_cmd_vel`

新视觉节点输出：

- `control/visual_cmd_vel`

`setpoint_mux_node.py` 根据 `cuadc/fsm` 选择：

- 非 `EXEC_VISION`：转发原主程序；
- `EXEC_VISION`：只转发视觉速度；
- TAKEOFF/LANDING 仍由 `cuadc_takeoff` 直接控制。

## 关键调试话题

```bash
rqt_image_view /Drone_3/visual_drop/debug_image

rostopic echo /Drone_3/cuadc/fsm
rostopic echo /Drone_3/visual_drop/target_source
rostopic echo /Drone_3/visual_drop/pixel_error
rostopic echo /Drone_3/control/visual_cmd_vel
rostopic echo /Drone_3/visual_drop/done
```

## 运行中切换模式

```bash
rostopic pub -1 /Drone_3/visual_drop/mode_command \
  std_msgs/String "data: 'bucket'"

rostopic pub -1 /Drone_3/visual_drop/mode_command \
  std_msgs/String "data: 'color'"

rostopic pub -1 /Drone_3/visual_drop/mode_command \
  std_msgs/String "data: 'auto'"
```

复位一次性投放：

```bash
rosservice call /Drone_3/visual_drop/reset
```

完整中文教程见 `docs/CUADC_三模式识别集成教程_从悬停到视觉.docx`；现场速查见 `docs/CUADC_三模式识别_快速使用手册.docx`。


安全干跑时串口舵机节点默认不启动。只有 `/dev/arduino` 和真实投放机构准备完成后，才设置 `start_servo:=true`。
