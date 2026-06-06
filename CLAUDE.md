# CLAUDE.md — VisionCar 小车控制项目

## 语言

**始终中文回答。** 代码注释用中文，字符串保持原样。

---

## 项目概要

- **MCU**: NXP MIMXRT1064DVL6A (Cortex-M7, 600MHz, 4MB Flash, 1MB SRAM)
- **IDE**: IAR EWARM 9.40 / Keil MDK (ARMClang V6)
- **硬件**: Mecanum 四轮、OpenMV 摄像头 (视觉定位)、两显示屏、IMU660RA、四路编码器
- **功能**: 视觉+编码器融合定位、A*路径规划、PID 运动控制

### 🔴🔴🔴 两个显示屏 — 功能完全不同，切勿混淆！ 🔴🔴🔴

| 显示屏 | 连接方式 | 用途 | 谁在看 |
|--------|---------|------|--------|
| **IPS200** (车载小屏) | MCU 直连 (SPI) | 显示调试数据 (Page 1~2): 位姿/编码器/融合 | **人眼** (开发者观察) |
| **车载无线显示屏** | 蓝牙 → 上位机PC | 显示格子地图 (12×16), 供视觉定位 | **OpenMV 摄像头** (识别地图中车模图标位置) |

**关键事实**：
- 摄像头**不看** IPS200！摄像头看的是**车载无线显示屏**上由上位机传送的地图画面
- 上位机可通过蓝牙**手动移动地图中车模图标的位置** → 摄像头识别到新位置 → Vision_Pos 变化 → 车模跟随移动
- IPS200 仅用于人眼调试，显示变量/状态/诊断信息，不参与视觉定位回路

### 视觉定位回路 (摄像头→主板)

```
上位机PC --蓝牙--> 车载无线显示屏 (显示地图+车模图标)
                        ↓ 摄像头拍摄
              OpenMV 摄像头 (识别车模图标在地图中的位置)
                        ↓ UART1
              art_uart.c → Vision_Pos_X/Y (像素坐标)
                        ↓ map_px_to_meter
              全局米制坐标 → 编码器融合 → Active_Pos_X/Y
```

### Vision_Pos 语义

摄像头从上方拍摄**放在车顶的 AprilTag 码**（类似二维码定位）。车模物理移动 → AprilTag 跟着动 → Vision_Pos 更新 → Vision_Pos 是真实的闭环位置反馈。

```
数据流:
OpenMV --UART1--> art_uart.c --> Vision_Pos_X/Y (像素)
                                   ↓ map_px_to_meter → 全局米
编码器 --QTIMER--> encoder.c --> Filtered_Encoder[] → 变换① 车身→全局 → Encoder_Rel_X/Y
                                   ↓
IMU --SPI--> imu.c --> IMU_Yaw_Total
                                   ↓
car_control.c: 融合(全局系) → Active_Pos_X/Y → 变换②③ 全局→车身 → PID(车身系) → motor_control.c → PWM → 四轮
```

---

## 文件地图

```
VisionCar_car_control/
├── code/                          ← 核心代码 (修改主要在这里)
│   ├── car_control.c/h            # 主控: 状态机、定位融合、运动控制
│   ├── move_strategy.c/h          # A*路径规划 (自由/正交/智能三种)
│   ├── map_unify.c/h              # 地图: 12×16网格、像素↔网格↔米坐标转换
│   ├── art_uart.c/h               # OpenMV串口协议: 地图帧('M')、位置帧('P')
│   ├── motor.c/h                  # 电机GPIO/PWM初始化
│   ├── motor_control.c/h          # 四轮速度闭环 (5ms)
│   ├── encoder.c/h                # 四路编码器读取+滑动窗口滤波
│   ├── pid.c/h                    # PID: incremental(5ms速度环) + positional(20ms位置环)
│   ├── imu.c/h                    # IMU偏航角、陀螺仪偏置校准
│   ├── ips200.c/h                 # LCD封装: fill_rect(有裁剪), 显示地图
│   ├── beep.c/h                   # 蜂鸣器
│   ├── filter.c/h                 # 编码器滑动窗口滤波
│   └── wireless_uart.c/h          # 无线调试/虚拟示波器
├── user/
│   ├── src/main.c                 # main(): 初始化→while(1)主循环+显示
│   └── src/isr.c                  # PIT中断→system_1ms_interrupt_scheduler()
├── libraries/                     # SDK + ZF库 (只读)
│   ├── sdk/                       # NXP MCUXpresso SDK
│   ├── zf_common/                 # ZF公共层(断言/字体/时钟/调试)
│   ├── zf_driver/                 # ZF外设驱动抽象
│   └── zf_device/                 # ZF设备驱动 (ips200, imu660ra, 等)
├── iar/                           # IAR项目文件
└── mdk/                           # Keil MDK项目文件
```

---

## ⚠️ IPS200 调试显示屏 — 硬边界 (越界=死机)

**IPS200 是车载调试小屏 (人眼看)**，显示变量/状态/诊断。不是摄像头看的那块屏！

- 竖屏 240×320, 默认字体 8×16, 30列×20行
- **X: [0,239]  最大起始=232** (232+7=239)
- **Y: [0,319]  最大起始=304** (304+15=319)
- `show_float`: num≤8, pointnum≤6; **实际字符数 = num+pointnum+2** (含符号和小数点)
- `show_int`: num≤10; 字符数 = num (负数多1位)
- 越界 → `zf_assert` 失败 → 关中断 → `while(1)` → **系统挂死**
- `show_*` 系列**无裁剪**，仅 `code/ips200.c` 的 `fill_rect()` 有

**新Page检查清单**: Y≤304、`show_float`末端X = 起始X + (num+pointnum+2)×8 - 1 < 240、`show_string`末端X < 240、更新DISPLAY_PAGE_MAX

---

## 显示页面系统

| 页 | 宏 | 内容 | 进入/退出动作 |
|----|-----|------|---------------|
| 1 | `DISPLAY_PAGE_STATUS` | 状态总览: 位姿/速度/编码器/融合 | 无 |
| 2 | `DISPLAY_PAGE_MAP` | 地图+UART诊断 | 无 |

`display_set_page(page)` 统一管理页面切换。`DISPLAY_PAGE_MAX=2` 控制翻页循环。

按键: `key_execute()` 中 KEY_1 翻页、KEY_2 切换 Vision_Trim_Enable、KEY_4 启动 (Run=1)。

---

## 🔴🔴🔴 视觉代码 (OpenMV 摄像头) — 修改必读 🔴🔴🔴

**视觉代码位置:** `camera/art1.py` (OpenMV MicroPython)

**⚠️ 主板与视觉代码必须同步适配！修改任一侧必须检查另一侧是否需要联动！**

### UART1 协议 (主板 ↔ OpenMV)

```
主板 → 摄像头:
  '%' (0x25)  = 请求发送地图帧 (CMD_REQUEST_MAP)
  '&' (0x26)  = 启用位置模式 (CMD_ENABLE_POS)

摄像头 → 主板:
  地图帧:  'M' + 192字节地图数据(12×16) + 'N'
  位置帧:  'P' + X高8位 + X低8位 + Y高8位 + Y低8位 + 'Q'
```

### 摄像头状态机

```
IDLE → (收到'%') → SEND_MAP → (收到'&') → SEND_POS
                                  IDLE ──(收到'&')──→ SEND_POS (跳过地图直接定位)
```

**🔴 关键规则：摄像头是被动设备，只在收到 '&' 后才发送位置帧！**

### 主板侧 (art_uart.c) 关键函数

| 函数 | 作用 |
|------|------|
| `vision_uart_request_map()` | 发送 `'%'`，设置 `uart1_mode=MAP` |
| `vision_uart_enable_position_rx(1)` | 发送 `'&'`，设置 `uart1_mode=POS`，RX中断开始接收位置 |
| `uart1_send_and()` | 仅发送 `'&'` 字节 |
| `uart1_send_percent()` | 仅发送 `'%'` 字节 |

**🔴 任何调参模式如果需要视觉坐标，必须在 set_mode(1) 中调用 `vision_uart_enable_position_rx(1)`！**
**否则 uart1_mode 停留在 SUSPEND → RX中断丢弃所有字节 → Vision_Pos_X/Y 永远为 0 → Upd 显示 9999。**

### 视觉代码修改标记规范

修改 `camera/art1.py` 时，**必须用醒目的注释块标记所有改动**：

```python
# ============ 🔴🔴🔴 修改 [日期] [修改人] 🔴🔴🔴 ============
# 改动说明: ...
# 主板适配: car_control.c / art_uart.c 对应改动: ...
# ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============
```

### 主板代码修改标记规范

修改主板侧视觉相关代码（`art_uart.c/h`）时同样标记：

```c
// ============ 🔴🔴🔴 视觉修改 [日期] [修改人] 🔴🔴🔴 ============
// 改动说明: ...
// 摄像头适配: art1.py 对应改动: ...
// ============ 🔴🔴🔴 视觉修改结束 🔴🔴🔴 ============
```

---

## 中断/任务架构

```
PIT 1ms → system_1ms_interrupt_scheduler():
  每 5ms:  IMU更新 → 编码器读取 → encoder_to_speed() → motor_control()
  每 20ms: vision_odometry_fusion_update() → move_state_machine()
           → (position_ring_mode? moving_position() : vision_hold_position())
           → xy_speed_to_encoder() → lock_yaw_pid_update()

主循环 while(1):
  car_control_main_task() → map_request_poll_task() → key_task() → beep_run() → ips200_show()
```

- `Run=0` 时 PIT 中断不执行调度逻辑
- `car_flow_state`: IDLE(0)→WAIT_MAP(1)→PLAN_PATH(2)→EXEC_PATH(3)→FINISHED(4), ERROR(5)
- `position_ring_mode`: 0=视觉定点保持, 1=轨迹运动

---

## 🔴 坐标系架构 — 车身系核心原则

### 三套坐标系

| 坐标系 | 手性 | X轴正向 | Y轴正向 | 用途 |
|--------|------|--------|--------|------|
| **视觉 (Camera)** | 左手 | 图像右 | 图像下 | 摄像头像素输入 |
| **全局物理 (Global)** | 左手 | 场地右 | 场地前 | 路点目标、位置追踪 (惯性系) |
| **车身 (Body)** | 右手 | 车体右 | 车体前 | **PID 控制、速度指令、麦轮分解** |

### 🔴 核心原则：所有运动控制必须在车身坐标系完成

麦克纳姆轮**横移效率 ≠ 纵移效率**（`Odom_Efficiency_X ≠ Odom_Efficiency_Y`，`Grid_Max_Vel_X ≠ Grid_Max_Vel_Y`）。

**因此 PID 参数、速度/加速度限制、死区、效率补偿 — 全部以车身系为基准。**

```
全局系 (惯性系) ←── 路点目标、位置追踪、视觉坐标
      ↑ 变换①                ↓ 变换②③
车身系 (旋转系) ←── PID控制、速度指令、麦轮分解
                   (麦轮 X/Y 效率不同, 各轴参数独立)
```

### 三处变换 (最小集, 运动学本质)

| # | 位置 | 方向 | 用途 |
|---|------|------|------|
| ① | `encoder_to_speed()` (5ms) | 车身→全局 | 编码器速度 → 全局位移积分 |
| ② | `moving_position()` (20ms) | 全局→车身 | 全局位置误差 → 车身误差 (PID输入) |
| ③ | `vision_hold_position()` (20ms) | 全局→车身 | 全局位置误差 → 车身误差 (PID输入) |

**为什么不能进一步减少：**
- 编码器给出的是**当前车身朝向**下的瞬时速度，车身系在旋转
- 位移是惯性量，必须在全局系中累加（不同时刻的车身速度不能直接积分）
- 全局系是位置基准，车身系是控制基准 — 两者之间的桥接不可避免

**严禁模式：Body→Global→Body 速度指令往返。** 两个反射矩阵互相抵消 (`M×M=I`)，纯属浪费运算。

### 视觉↔全局对准 (VISION_ROT 宏)

摄像头像素系→全局物理系：同手性 (均为左手)

```c
#define VISION_ROT_X(px, py)  (px)   // 视觉X → 全局X → body-Y (yaw=0时车头方向)
#define VISION_ROT_Y(px, py)  (py)   // 视觉Y → 全局Y → body-X (yaw=0时车身右侧)
```

恒等宏假设：摄像头X轴 = 场地横向 (也是 yaw=0 时车头方向)。若摄像头转了 90° 则改为 `ROT_X=py, ROT_Y=px`。

### Target_V_X/Y 语义

`Target_V_X/Y` 为**车身系**速度 (X=横移, Y=纵移)，直接用于麦轮逆运动学分解，无需再旋转。

---

## 核心全局变量速查

### 位置/速度
| 变量 | 类型 | 含义 |
|------|------|------|
| `Vision_Pos_X/Y` | `volatile uint16` | 视觉像素坐标 (0~239, 0~179) |
| `Active_Pos_X/Y` | `float` | 融合后全局米制位置 |
| `Target_Pos_X/Y` | `float` | 目标全局米制位置 |
| `Target_V_X/Y` | `float` | **车身系**目标速度 m/s (X=横移, Y=纵移) |
| `Global_Vel_X/Y` | `float` | 全局速度 m/s (由 encoder_to_speed 变换①产生) |
| `Encoder_Rel_X/Y` | `float` | 编码器全局相对位移 m |
| `IMU_Yaw_Total` | `float` | 累积偏航角 (度) |

### 融合/状态
| 变量 | 类型 | 含义 |
|------|------|------|
| `Encoder_Fusion_Enable` | `uint8` | 编码器融合: 1=融合, 0=纯视觉 |
| `position_ring_mode` | `uint8` | 0=视觉定点, 1=运动中 |
| `Car_Fusion_Phase` | `uint8` | 融合阶段 0/1/2 |
| `Car_Fusion_Trust` | `float` | 融合信任度 0.0~1.0 |
| `Segment_Distance` | `float` | 当前段总距离 m |
| `car_flow_state` | `volatile uint8` | 主状态机 (0~5) |
| `car_error_code` | `volatile uint8` | 错误码 |
| `action_state` | `uint8` | 动作子状态 |

### 编码器
| 变量 | 类型 | 含义 |
|------|------|------|
| `Filtered_Encoder[4]` | `float` | 滤波后编码器值 [0]=LR, [1]=RR, [2]=RF, [3]=LF |
| `Target_Encoder[4]` | `float` | 目标编码器值 |
| `Encoder_Data[4]` | `int16` | 原始脉冲增量 (每5ms) |

### 地图 (map_unify.h)
- `MAP_ROWS=12, MAP_COLS=16, GRID_SIZE=0.2m, PX_STEP=15px`
- 转换: `map_px_to_meter(px_x, px_y, *mx, *my)` — px × (0.2/15)

---

## 编码约定

- 全局变量: `.c` 定义, `.h` 用 `extern`
- 中断上下文: `volatile`
- 1ms PIT: 5ms (IMU+编码器+电机) / 20ms (融合+位置控制) 两时隙
- `display_set_page()`: 唯一页面切换入口, 管理进入/退出生命周期
- 坐标系: 全局米制 (Active_Pos/Target_Pos) / 车身系 (Target_V_X/Y, PID参数) / 像素 (Vision_Pos)
- 🔴 车身系原则: 所有运动控制参数必须在车身坐标系, 变换仅限 ①②③ 三处
- **PID 结构体就近原则**: PID_t 实例定义紧邻使用它的函数之前，不集中到文件顶部。好处是参数与逻辑就近，调参时一目了然
- **🔴 无需编译验证**: Keil 命令行工具不可用，代码修改后由用户在 Keil IDE 中手动编译，AI 无需尝试运行编译命令
