// ==========================================
// main.c — 主入口: 初始化、主循环、按键处理、IPS200显示
// ==========================================
// 职责:
//   1. 系统初始化 (时钟/外设/中断/模块)
//   2. 主循环调度 (控制/地图/按键/蜂鸣器/显示)
//   3. 按键扫描与响应 (翻页/微调开关/启动)
//   4. IPS200 调试页面渲染 (Page 1~2)
// ==========================================

#include "zf_common_headfile.h"
#include "car_control.h"
#include "art_uart.h"
#include "map_unify.h"
#include "wireless_uart.h"
#include "motor_control.h"
#include "encoder.h"
#include "beep.h"
#include "motor.h"
#include "imu.h"
#include "pid.h"

// ==========================================
// 外部引用 — 系统与状态
// ==========================================
extern volatile uint32 System_Run_Ms;
uint32 Last_Oscilloscope_Time = 0;           // 虚拟示波器上次发送时间戳
extern volatile uint8 car_flow_state;        // 主状态机 (0~5)
extern volatile uint8 car_error_code;        // 错误码

// ==========================================
// 页面与周期宏定义
// ==========================================
#define DISPLAY_PAGE_STATUS            1u     // 状态总览页
#define DISPLAY_PAGE_MAP               2u     // 地图显示页
#define DISPLAY_PAGE_MAX               2u     // 翻页循环上限
#define KEY_SCAN_PERIOD_MS        5u          // 按键扫描周期 (ms)
#define MAP_REQUEST_POLL_PERIOD_MS 300u       // 地图请求轮询周期 (ms)

// ==========================================
// 全局状态变量
// ==========================================
uint8 Run = 0;                               // 运行标志: 0=待机, 1=运行
uint8 Page = DISPLAY_PAGE_STATUS;            // 当前显示页
uint8 Turn_Page_Flag = 0;                    // 翻页刷新标记

// ==========================================
// 外部引用 — 视觉定位
// ==========================================
extern volatile uint16 Vision_Pos_X;          // 视觉像素坐标 X
extern volatile uint16 Vision_Pos_Y;          // 视觉像素坐标 Y
extern volatile uint32 Vision_Last_Update_Time; // 视觉数据最后更新时间

// ==========================================
// 按键硬件定义
// ==========================================
static const gpio_pin_enum display_key_pin[KEY_NUMBER] = KEY_LIST;

// ==========================================
// display_key_all_released — 检测所有按键是否已释放
// 返回: 1=全部释放, 0=仍有按键按下
// ==========================================
static uint8 display_key_all_released(void)
{
    uint8 i;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        if (KEY_RELEASE_LEVEL != gpio_get_level(display_key_pin[i]))
        {
            return 0;
        }
    }

    return 1;
}

// ==========================================
// display_set_page — 统一页面切换入口
// 自动处理翻页循环 (超出范围时环形翻转)
// 设置 Turn_Page_Flag 触发 ips200_show() 清屏重绘
// ==========================================
static void display_set_page(uint8 page)
{
    if (page < DISPLAY_PAGE_STATUS)
    {
        page = DISPLAY_PAGE_MAX;
    }
    else if (page > DISPLAY_PAGE_MAX)
    {
        page = DISPLAY_PAGE_STATUS;
    }

    if (Page != page)
    {
        Page = page;
        Turn_Page_Flag = 1;
    }
}

// ==========================================
// key_short_pressed — 按键短按判定封装
// ==========================================
static uint8 key_short_pressed(key_index_enum key)
{
    return (key_get_state(key) == KEY_SHORT_PRESS);
}

// ==========================================
// key_execute — 按键响应分发
// KEY_1: 翻页 (Page 1↔2 循环)
// KEY_2: Page1=Target_Pos_X调节 / Page2=视觉快照使能切换
// KEY_3: Page1=电机测试模式循环(0→1→2→0) / Page2=Target_Pos_Y调节
// KEY_4: 发车 (Run=1) — 仅启动, 不停车
// 电机测试模式: 0=正常PID, 1=直驱(Ch0~3), 2=PID跟随(Ch4~7)
// ==========================================
void key_execute(void)
{
    // ---- KEY_1: 翻页 ----
    if (key_short_pressed(KEY_1))
    {
        display_set_page(Page + 1);
    }

    // ---- KEY_2: Page1=Target_Pos_X调节 / Page2=视觉快照使能切换 ----
    if (key_short_pressed(KEY_2) && Page == DISPLAY_PAGE_STATUS)
    {
        Target_Pos_X += 0.2f;
        if (Target_Pos_X > 3.0f) Target_Pos_X = 0.0f;
        move_to_position(Target_Pos_X, Target_Pos_Y);  // 重置段/查LUT/触发moving_position
    }
    if (key_short_pressed(KEY_2) && Page == DISPLAY_PAGE_MAP)
    {
        Vision_Trim_Enable = !Vision_Trim_Enable;  // 视觉快照使能切换
    }

    // ---- KEY_3: Page1=电机测试模式循环 / Page2=Target_Pos_Y调节 ----
    if (key_short_pressed(KEY_3) && Page == DISPLAY_PAGE_STATUS)
    {
        Motor_Test_Mode = !Motor_Test_Mode;   // 0=正常控制 ↔ 1=角度环调试
    }
    if (key_short_pressed(KEY_3) && Page == DISPLAY_PAGE_MAP)
    {
        Target_Pos_Y += 0.2f;
        if (Target_Pos_Y > 3.0f) Target_Pos_Y = 0.0f;
        move_to_position(Target_Pos_X, Target_Pos_Y);  // 重置段/查LUT/触发moving_position
    }

    // ---- KEY_4: 发车 (置位 + 清debug — 任务流程由 car_control_main_task 自动推进) ----
    if (key_short_pressed(KEY_4))
    {
        // 🔴 清除 debug/侦察信息 (fresh start — 不在 Run=0 分支清, 保留错误现场)
        car_error_code = CAR_ERROR_NONE;
        scout_active = 0;
        scout_wait_scan = 0;
        scout_current_idx = 0;
        scout_item_count = 0;
        scout_scan_timeout = 0;
        scout_uart4_voted_raw = 0xFF;
        vision_snapshot_count = 0;
        vision_snapshot_cooldown = 0;

        Run = 1;
    }

    key_clear_all_state();     // 消费本次按键状态，防止重复触发
}

// ==========================================
// key_scan_is_allowed — 按键扫描安全门
// 返回 0 (禁止扫描) 的情况:
//   - 运行中且正在执行路径 (EXEC_PATH)
//   - 运行中且子动作进行中 (action_state≠0)
//   - 运行中且位置环模式激活 (position_ring_mode≠0)
// 待机 (Run=0) 时始终允许扫描
// ==========================================
static uint8 key_scan_is_allowed(void)
{
    if (!Run)
    {
        return 1;
    }

    // Run=1: 仅在 IDLE 态允许按键 (WAIT_MAP/PLAN_PATH/EXEC_PATH 期间禁止)
    if (car_flow_state != CAR_FLOW_IDLE ||
        action_state != 0 ||
        position_ring_mode != 0)
    {
        return 0;
    }

    return 1;
}

// ==========================================
// key_task — 按键扫描任务
// 采用状态锁防止运动中误触:
//   运行中→先锁死 (丢弃按键), 等全部释放后才解锁
//   解锁后按 KEY_SCAN_PERIOD_MS 周期正常扫描
// ==========================================
static void key_task(void)
{
    static uint32 last_key_scan_ms = 0;
    static uint8 key_scan_locked = 0;

    if (!key_scan_is_allowed())
    {
        if (!key_scan_locked)
        {
            key_clear_all_state();
            key_scan_locked = 1;
        }
        last_key_scan_ms = System_Run_Ms;
        return;
    }

    if (key_scan_locked)
    {
        if (!display_key_all_released())
        {
            last_key_scan_ms = System_Run_Ms;
            return;
        }

        key_scanner();
        key_clear_all_state();
        key_scan_locked = 0;
        last_key_scan_ms = System_Run_Ms;
    }

    if ((System_Run_Ms - last_key_scan_ms) >= KEY_SCAN_PERIOD_MS)
    {
        last_key_scan_ms = System_Run_Ms;
        key_scanner();
        key_execute();
    }
}

// ==========================================
// map_request_poll_task — 地图请求轮询任务
// 仅在 Run=1 且状态为 WAIT_MAP 时生效
// 每隔 MAP_REQUEST_POLL_PERIOD_MS 向摄像头请求一次地图帧
// ==========================================
static void map_request_poll_task(void)
{
    static uint32 last_map_request_poll_ms = 0;

    if (!Run || car_flow_state != CAR_FLOW_WAIT_MAP)
    {
        last_map_request_poll_ms = System_Run_Ms;
        return;
    }

    if ((System_Run_Ms - last_map_request_poll_ms) >= MAP_REQUEST_POLL_PERIOD_MS)
    {
        last_map_request_poll_ms = System_Run_Ms;
        vision_uart_poll_map_request();
    }
}

// ==========================================
// 外部引用 — 显示变量 (ips200_show 使用)
// ==========================================
extern float Active_Pos_X;            // 融合后全局米制位置 X
extern float Active_Pos_Y;            // 融合后全局米制位置 Y
extern float Target_Pos_X;            // 目标全局位置 X
extern float Target_Pos_Y;            // 目标全局位置 Y
extern float Segment_Distance;        // 当前段总距离
extern float Global_Vel_X;            // 全局速度 X
extern float Global_Vel_Y;            // 全局速度 Y
extern float Target_V_X;              // 车身系目标速度 X (横移, m/s)
extern float Target_V_Y;              // 车身系目标速度 Y (纵移, m/s)
extern float Encoder_Rel_X;           // 编码器相对位移 X
extern float Encoder_Rel_Y;           // 编码器相对位移 Y
extern float IMU_Yaw_360;            // 包装航向角 [0, 360) (度)

extern uint8 action_state;            // 动作子状态

// ---- 旋转角度环调试 (Motor_Test_Mode==1) ----
extern PID_t Rotation_Pid;              // 外环旋转角度 PID (car_control.c)
extern float Angle_Test_Target;         // 目标偏航角 (car_control.c)
extern float IMU_Gyro_Z_deg_s;         // 瞬时角速度 (°/s, imu.c)
extern PID_t gyro_pid;                 // 角速度内环 PID (imu.c)

// ==========================================
// ips200_show — IPS200 调试显示屏渲染 (人眼观察)
// 240×320 竖屏, 8×16 默认字体
// Page 1: 状态总览 (位姿/速度/编码器/融合) — 50ms 刷新限流
// Page 2: 地图显示 (ips200_show_map) — 100ms 刷新限流
// 翻页时 (Turn_Page_Flag) 先清屏再重绘
// ==========================================
void ips200_show(void)
{
    static uint32 last_status_show_ms = 0;   // Page1 上次刷新时间

    if(Turn_Page_Flag)
    {
        ips200_clear();
        Turn_Page_Flag = 0;
        last_status_show_ms = 0;             // 翻页强制刷新
    }

    if(1 == Page)
    {
        // Page1 限流 50ms (主循环无节制的 SPI 刷新会严重拖慢响应)
        if (System_Run_Ms - last_status_show_ms < 50)
            return;
        last_status_show_ms = System_Run_Ms;
        // ===== Page 1: 精简状态概览 (240x320, 8x16font) =====
        // Row 0: 状态条
        ips200_show_string(0, 0, "F:");
        ips200_show_int   (16, 0, car_flow_state, 1);
        ips200_show_string(40, 0, "E:");
        ips200_show_int   (56, 0, car_error_code, 1);
        ips200_show_string(80, 0, "R");
        ips200_show_int   (96, 0, Run, 1);
        ips200_show_string(112, 0, "a:");
        ips200_show_int   (128, 0, action_state, 1);//导航状态

        // Row 1: 位置环状态
        ips200_show_string(0, 18, "ring:");
        ips200_show_int   (40, 18, position_ring_mode, 1);

        // Row 3-7: 位置 (每行 Y 间隔 18px)
        ips200_show_string(0, 44, "APosX:");
        ips200_show_float (48, 44, Active_Pos_X, 3, 2);
        ips200_show_string(0, 62, "APosY:");
        ips200_show_float (48, 62, Active_Pos_Y, 3, 2);
        ips200_show_string(0, 80, "TPosX:");
        ips200_show_float (48, 80, Target_Pos_X, 3, 2);
        ips200_show_string(0, 98, "TPosY:");
        ips200_show_float (48, 98, Target_Pos_Y, 3, 2);

        // Row 8-9: 速度
        ips200_show_string(0, 140, "GVelX:");
        ips200_show_float (48, 140, Global_Vel_X, 3, 2);
        ips200_show_string(0, 158, "GVelY:");
        ips200_show_float (48, 158, Global_Vel_Y, 3, 2);

        // Row 10-13: UART4 接收诊断 (替换编码器 FE/TE)
        {
            uint32 u4_age = 0;
            if (uart4_last_rx_time != 0) {
                u4_age = System_Run_Ms - uart4_last_rx_time;
            }

            ips200_show_string(0, 182, "U4B:");
            ips200_show_int(32, 182, uart4_rx_byte_count, 5);
            ips200_show_string(88, 182, "U4F:");
            ips200_show_int(120, 182, uart4_valid_frame_count, 5);

            ips200_show_string(0, 200, "U4N:");
            ips200_show_int(32, 200, uart4_last_number, 3);
            ips200_show_string(80, 200, "U4R:");
            ips200_show_int(112, 200, uart4_received_number, 3);

            ips200_show_string(0, 218, "U4E:");
            ips200_show_int(32, 218, uart4_bad_frame_count, 5);
            ips200_show_string(88, 218, "AGE:");
            ips200_show_int(120, 218, u4_age, 5);

            ips200_show_string(0, 238, "U4L:");
            ips200_show_int(32, 238, uart4_last_byte, 3);
            ips200_show_string(80, 238, "U4V:");
            ips200_show_int(112, 238, scout_uart4_voted_raw, 3);
        }

        // Row 14: 偏航角
        ips200_show_string(0, 266, "Yaw:");
        ips200_show_float (40, 266, IMU_Yaw_360, 3, 2);

        // 🔴 旋转角度环调试模式 — 实时数据显示
        if (Motor_Test_Mode == 1) {
            // Y=280: 目标角度 vs 实际角度
            ips200_show_string(0, 280, "Rot T:");
            ips200_show_float (48, 280, Angle_Test_Target, 3, 1);
            ips200_show_string(112, 280, "A:");
            ips200_show_float (128, 280, IMU_Yaw_360, 3, 1);
            // Y=296: 误差 + Kp + 外环输出
            ips200_show_string(0, 296, "E:");
            ips200_show_float (16, 296, Rotation_Pid.Error0, 3, 1);
            ips200_show_string(72, 296, "Kp:");
            ips200_show_float (96, 296, Rotation_Pid.Kp, 2, 2);
            ips200_show_string(144, 296, "Out:");
            ips200_show_float (176, 296, Rotation_Pid.Out, 4, 1);
        } else {
            // 🔴 临时调试: 原始按键电平
            ips200_show_string(0, 280, "K:");
            ips200_show_int(16, 280, gpio_get_level(C15), 1);
            ips200_show_int(32, 280, gpio_get_level(C14), 1);
            ips200_show_int(48, 280, gpio_get_level(C13), 1);
            ips200_show_int(64, 280, gpio_get_level(C12), 1);

            ips200_show_string(56, 296, "[2]TPX [3]TPY [4]GO");
        }
    }

    ips200_show_map();
}

// ==========================================
// main — 程序入口
// 启动流程: 时钟→调试→模块初始化→中断→主循环
// 主循环: 控制→地图轮询→按键→蜂鸣器→显示
// ==========================================
int main(void)
{
    // ---- 第1阶段: 核心初始化 ----
    clock_init(SYSTEM_CLOCK_600M);        // 系统时钟 600MHz
    debug_init();                          // 调试串口

    system_delay_ms(300);                  // 等待外设上电稳定

    // ---- 第2阶段: 外设模块初始化 ----
    key_init(5);                           // 5键扫描
    beep_init();                           // 蜂鸣器
    imu660ra_init();                       // IMU660RA (SPI)
    my_motor_init();                       // 电机 GPIO/PWM
    my_encoder_init();                     // 四路编码器 (QTIMER)
    my_uart_init();                        // UART1(摄像头) + UART4(无线)
    my_ips200_init();                      // IPS200 调试屏 (SPI)
    my_wireless_uart_init();               // 无线调试/虚拟示波器: 4路编码器+4路PWM

    system_delay_ms(500);                  // 等待传感器稳定
    imu_gyroOffset_init();                 // 陀螺仪零偏校准 (静止)

    map_init();                            // 地图结构初始化 (12×16 网格)

    // 🔴 位姿初始化移至 CAR_FLOW_PREPARE_START (发车时 car_pose_init(0.15,1.2,270))
    //    此处不再调用 car_pose_init / waypoint_clear, 避免与发车流程重复
    // ---- 第3阶段: 中断配置 ----
    // 优先级: PIT(0) > 摄像头UART(1) > 无线UART(2)
    interrupt_set_priority(PIT_IRQn, 0);         // 1ms PIT — 最高优先级
    interrupt_set_priority(LPUART1_IRQn, 1);     // 摄像头 UART
    interrupt_set_priority(LPUART4_IRQn, 2);     // 无线调试 UART

    pit_ms_init(PIT_CH0, 1);                     // PIT 通道0, 1ms 周期
    uart_rx_interrupt(UART_1, ZF_ENABLE);        // 使能摄像头串口接收中断
    uart_rx_interrupt(UART_4, ZF_ENABLE);        // 🔴 使能 UART4 接收中断 (侦察数字识别)
    interrupt_global_enable(0);                  // 全局中断开启 (优先级阈值0)

    beep_trigger = 1;                            // 启动蜂鸣提示

    // ---- 第4阶段: 主循环 (无限循环) ----
    while(1)
    {
        map_request_poll_task();          // 地图请求轮询 (WAIT_MAP 期间)
        car_control_main_task();          // 任务流程状态机
        key_task();                       // 按键扫描与响应
        beep_run();                       // 蜂鸣器状态机
        ips200_show();                    // IPS200 调试显示刷新
        wireless_turn_para();             // 无线调参 (角速度环测试用)

        // 虚拟示波器 — 20ms 周期发送: 4路编码器 + 4路PWM
        if(System_Run_Ms - Last_Oscilloscope_Time >= 20)
        {
            Last_Oscilloscope_Time = System_Run_Ms;
            wireless_uart_update();
        }
    }
}
