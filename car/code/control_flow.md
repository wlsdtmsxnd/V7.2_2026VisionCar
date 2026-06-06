# VisionCar 主控制流程

## 模块职责

- `map_unify`：唯一地图与坐标转换层。维护 `grid_map`，统一视觉像素、地图网格、底盘米制坐标。
- `art_uart`：视觉串口协议层。只负责接收地图/坐标，并发布 `vision_map_ready`、`vision_map_failed`、`vision_pos_ready` 事件。
- `move_strategy`：路径规划层。输入网格起点/终点，输出 `Global_Nav_Path` 米制路点。
- `car_control`：主控层。主循环推进任务状态机，中断里只做实时闭环。

## 运行主线

1. 上位机或其他入口把 `Run` 置 1。
2. `main.c` 的 while 循环调用 `car_control_main_task()`。
3. `car_control` 进入 `CAR_FLOW_WAIT_MAP`，调用 `vision_uart_request_map()` 向 OpenMV 发送 `%`。
4. `art_uart` 在 UART1 中断里接收 `M ... N` 地图帧，写入 `grid_map`。
5. 地图完整后，`art_uart` 置位 `vision_map_ready`，切换到坐标接收模式并发送 `&`；若 3 秒内没有地图或重试失败，进入错误状态。
6. `car_control` 消费地图就绪事件，进入 `CAR_FLOW_PLAN_PATH`。
7. `car_control` 从地图中查找 `@` 作为起点、`.` 作为终点，调用 `plan_navigation_on_global_map()`。
8. `move_strategy` 规划路径并写入 `Global_Nav_Path`。
9. `car_control` 调用 `execute_global_path()`，进入 `CAR_FLOW_EXEC_PATH`。
10. `system_1ms_interrupt_scheduler()` 周期执行底盘闭环，`move_state_machine()` 逐个路点调用 `move_to_position()`。
11. 全部路点执行完毕后进入 `CAR_FLOW_FINISHED`，底盘保持锁位。

## 中断与主循环边界

- 主循环：任务级逻辑，包括等地图、路径规划、启动路径执行。
- 1ms PIT 中断：实时控制，包括 IMU、编码器、视觉里程计融合、位置/角度 PID、轮速分配、电机输出。
- UART1 中断：只解析视觉协议，不做路径规划和底盘控制。

## 状态码

`car_flow_state`：

- `0` idle
- `1` wait map
- `2` plan path
- `3` execute path
- `4` finished
- `5` error

`car_error_code`：

- `0` none
- `1` map timeout or map failed
- `2` no valid start
- `3` no target
- `4` plan failed
