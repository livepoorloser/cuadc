# 集成修改说明

## 保持不变

- 原悬停、普通航点、返航和降落状态逻辑；
- 原 `cuadc_vision` 桶口椭圆识别；
- 原 RTK/MAVROS 数据链；
- 原 `servo` 节点接口 `ServoControl1/2`。

## 对 `cuadc` 的最小修改

`CUADCparamtersConfig` 增加四个可选参数：

- `external_visual_control`
- `external_visual_done_topic`
- `external_visual_timeout`
- `external_visual_exit_delay`

只有新 YAML 把 `external_visual_control` 设为 `true`。原 YAML 未设置时默认 `false`，继续执行原视觉逻辑。

在外部视觉模式下，主状态机进入 `EXEC_VISION` 后只等待 `visual_drop/done`；收到完成信号后继续剩余航点，超时则不投放并继续任务。

## 新增包

- `visual_drop_node.py`：bucket/color/auto 目标选择、像素 PID、投放判定；
- `setpoint_mux_node.py`：视觉阶段控制权仲裁；
- `CUADCparamters_visual_drop.yaml`：从悬停到视觉的完整测试参数；
- 三个模式启动文件。

## 安全设计

- 默认 `Drop/enabled=false`；
- 视觉只在 `EXEC_VISION` 接管；
- 无目标、位姿无效或消息超时输出零速度；
- 投放要求连续稳定帧数和高度门槛；
- 原主程序超时舵机话题被 remap 到 `legacy/ServoControl*`；
- `one_shot=true` 防止重复投放。

## 本次安全补充

- `setpoint_mux_node` 在 `TAKEOFF` 和 `LANDING` 状态保持静默，避免把旧航点重新覆盖到 `cuadc_takeoff` 的直接控制上；
- 原 `servo.cpp` 的订阅话题改为相对名称，进入 `/Drone_3` 命名空间后可以接收 `/Drone_3/ServoControl1/2`；
- 集成启动文件新增 `start_servo`，默认 `false`。真实投放时需要同时设置 `drop_enabled:=true start_servo:=true`。
