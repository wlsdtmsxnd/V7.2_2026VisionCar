# VisionCar 主控制流程

## 模块职责

- `map_unify`：唯一地图与坐标转换层。维护 `grid_map`，统一视觉像素、地图网格、底盘米制坐标。
- `art_uart`：视觉串口协议层。只负责接收地图/坐标，并发布 `vision_map_ready`、`vision_map_failed`、`vision_pos_ready` 事件。
- `move_strategy`：路径规划层。输入网格起点/终点，输出 `Global_Nav_Path` 米制路点。
- `car_control`：主控层。主循环推进任务状态机，中断里只做实时闭环。

## 运行主线 (重构 2026-06-10)

### 新流程概览

```
KEY4 发车
→ PREPARE_START: car_pose_init(0.15, 1.2, 270) + 规划起步段
→ EXEC_START_MOVE: 从 (0.15,1.2) 移动到 (0.5,1.2), 起步段不做视觉快照
→ WAIT_MAP: 发送 % 请求地图帧
→ PLAN_SCOUT: 规划侦察路径
→ EXEC_SCOUT: 执行侦察 + UART4 识别
→ PLAN_PUSH: 根据侦察结果规划推箱子/推炸弹
→ EXEC_PUSH: 执行推箱子/推炸弹
→ RETURN_HOME: 规划返航 (无视障碍)
→ EXEC_RETURN_HOME: 执行返航 → (0.15, 1.2, 270)
→ FINISHED (或中途 ERROR)
```

### ART1 命令同级

- `%` 和 `&` 是同级命令，切换摄像头发送类型：
  - `%` → 摄像头进入 SEND_MAP → 持续发送地图帧 (M...N)
  - `&` → 摄像头进入 SEND_POS → 持续发送坐标帧 (P...Q)
- 起步段不发送 `&`，编码器到达起步路点后才发送 `%` 请求地图
- 不再有 IDLE 状态和 position_mode_locked

### 各阶段详解

1. **PREPARE_START** (`car_flow_state = 1`)
   - 清除 debug/侦察信息 (fresh start)
   - `car_pose_init(0.15, 1.2, 270)` — 初始化位姿
   - 规划起步段路点: (0.15,1.2) → (0.5,1.2, 270°)
   - → EXEC_START_MOVE

2. **EXEC_START_MOVE** (`car_flow_state = 2`)
   - 执行起步段移动，期间仅依靠编码器闭环
   - 编码器到达起步段路点后 → WAIT_MAP + 发送 `%`

3. **WAIT_MAP** (`car_flow_state = 3`)
   - 地图接收轮询 (map_request_poll_task 并行重试)
   - 地图就绪 → PLAN_SCOUT
   - 地图超时 → ERROR

4. **PLAN_SCOUT** → **EXEC_SCOUT** → **PLAN_PUSH** → **EXEC_PUSH**
   - 两阶段推箱子流程 (与旧版一致)
   - EXEC_SCOUT/EXEC_PUSH 阶段不触发视觉快照 (纯编码器里程计)

5. **RETURN_HOME** (`car_flow_state = 8`)
   - 无视障碍: 直接 `waypoint_add(0.15, 1.2, 270.0)` 单路点
   - 车体直线返回起点
   - → EXEC_RETURN_HOME

6. **EXEC_RETURN_HOME** (`car_flow_state = 9`)
   - 执行返航，视觉快照可用
   - 到位后 → FINISHED + Run=0

## 中断与主循环边界

- 主循环：任务级逻辑，包括状态机推进、地图请求轮询。
- 1ms PIT 中断：实时控制，包括 IMU、编码器、位置/角度 PID、轮速分配、电机输出、路点状态机、侦察扫描轮询。
- UART1 中断：只解析视觉协议，不做路径规划和底盘控制。

## 状态码

`car_flow_state`：

| 值 | 常量 | 说明 |
|----|------|------|
| 0  | `CAR_FLOW_IDLE`              | 空闲 (等待 KEY4) |
| 1  | `CAR_FLOW_PREPARE_START`     | 初始化位姿 + 规划起步段 |
| 2  | `CAR_FLOW_EXEC_START_MOVE`   | 执行起步段 (不做视觉快照) |
| 3  | `CAR_FLOW_WAIT_MAP`          | 请求/等待地图帧 |
| 4  | `CAR_FLOW_PLAN_SCOUT`        | 规划侦察路径 |
| 5  | `CAR_FLOW_EXEC_SCOUT`        | 执行侦察 (移动+旋转+UART4识别) |
| 6  | `CAR_FLOW_PLAN_PUSH`         | 根据侦察结果规划推箱子 |
| 7  | `CAR_FLOW_EXEC_PUSH`         | 执行推箱子 |
| 8  | `CAR_FLOW_RETURN_HOME`       | 规划返航 (无视障碍) |
| 9  | `CAR_FLOW_EXEC_RETURN_HOME`  | 执行返航 |
| 10 | `CAR_FLOW_FINISHED`          | 完成 |
| 11 | `CAR_FLOW_ERROR`             | 错误 |

`car_error_code`：

- `0` none
- `1` map timeout or map failed
- `2` no valid start
- `3` no target
- `4` plan failed

## Run=0 复位逻辑

- **Run=0 分支**: 仅将 `car_flow_state` 重置为 IDLE，**不清除** debug/侦察信息
  — 诊断面板可查看错误现场
- **KEY4 发车**: 清除所有 debug/侦察信息 (fresh start)
  — 清除 car_error_code / scout_active / scout_wait_scan / scout_current_idx / scout_item_count / scout_scan_timeout / vision_snapshot_count / vision_snapshot_cooldown
