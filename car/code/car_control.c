#include "zf_common_headfile.h"
#include "car_control.h"
#include "art_uart.h"
#include "pid.h"
#include "imu.h"
#include "encoder.h"
#include "motor_control.h"

// ---- 运动学常数 ----
#define K_PARAM          0.192f      // 麦克纳姆轮运动学参数 (宏, 内部使用)
#define PULSE_PER_METER  3025.58f    // 每米对应编码器脉冲数 (宏, 内部使用)

// ---- 控制周期 ----
#define CTRL_PERIOD_5MS    0.005f                                // 5ms 控制周期
#define CTRL_PERIOD_20MS    0.02f
#define POSITION_TOLERANCE    0.012f // 到位容差
#define SPEED_ERR_THRESHOLD   10.0f    // 轮速误差阈值 (脉冲, 调试2~5)
#define ODOM_EFFICIENCY_X    0.934f   // 里程计效率补偿 X (横移) — 2.8m实测标定: 0.928×2.79/2.80
#define ODOM_EFFICIENCY_Y    0.98f    // 里程计效率补偿 Y (纵移)

// ---- 🔴 正交前馈解耦与里程计补偿 ----
// 标定值: 线性插值收敛 0.0107 + (0.04/0.05)*(0.0143-0.0107) = 0.0136f
#define CROSS_COUPLE_Y_FROM_X  0.0148f    // 前馈补偿：令电机向 Y+ 主动发力对抗滑移
#define ODOM_Y_DRIFT_PER_X    (-0.0148f)  // 里程计补偿：注入物理滑移量，防止位置环将其抵消

// ---- 视觉快照融合参数 ----
#define VISION_COOLDOWN_MAX  1   // 快照间隔: 两次快照之间间隔路点

// ---- 梯形轨迹规划器物理参数 (示波器测定后固定，X/Y必须解耦) ----
// 麦轮横移(X)阻力大于纵移(Y)，加速度需降低防滑
#define TRAPZ_MAX_V_X     0.50f   // X轴最大速度 (m/s)
#define TRAPZ_MAX_A_X     2.0f    // X轴最大加速度 (m/s²)
#define TRAPZ_MAX_D_X     2.5f    // X轴最大减速度 (m/s²)
#define TRAPZ_TRACK_KP_X  4.5f    // X轴位置追踪 P 增益 (折中: 2.5偏软/4.5过冲)

#define TRAPZ_MAX_V_Y     0.60f   // Y轴最大速度 (m/s)
#define TRAPZ_MAX_A_Y     3.0f    // Y轴最大加速度 (m/s²)
#define TRAPZ_MAX_D_Y     3.5f    // Y轴最大减速度 (m/s²)
#define TRAPZ_TRACK_KP_Y  2.5f    // Y轴位置追踪 P 增益

// ---- 四个轮子的目标编码器值 ----
float Target_Encoder[4] = {0};

// ---- 麦克纳姆轮分解速度 ----
float V_Fl_Move, V_Fr_Move, V_Rl_Move, V_Rr_Move;

// ---- 车身坐标系目标速度与角速度 ----
// Target_V_X/Y = 车身系速度 (X=横移, Y=纵移), 直接用于麦轮运动学分解
float Target_V_X = 0.0f;
float Target_V_Y = 0.0f;
float Target_W = 0.0f;

// ---- 锁定航向角 (自旋到位后锁定的目标角度) ----
float Lock_Yaw_Angle = 0.0f;

// ---- 段起点、编码器相对位移 ----
float Segment_Start_X = 0.0f;
float Segment_Start_Y = 0.0f;

float Encoder_Pos_X = 0.0f;		//编码器积分出来的全局坐标
float Encoder_Pos_Y = 0.0f;

// ---- 初始位姿 (car_pose_init 使用) ----
float Car_Start_X   = 0.165f;            // 初始 X 坐标 (m)
float Car_Start_Y   = 1.25f;             // 初始 Y 坐标 (m)
float Car_Start_Yaw = 270.0f;           // 初始偏航角 (度)

// ---- 实时位置 ----
float Active_Pos_X = 0.0f;
float Active_Pos_Y = 0.0f;

// ---- 全局速度 ----
float Global_Vel_X = 0.0f;
float Global_Vel_Y = 0.0f;

// ---- 目标位置 ----
float Target_Pos_X = 0.0f, Target_Pos_Y = 0.0f;

// ---- 编码器锁位目标 ----
float Encoder_Lock_Pos_X = 0.0f;
float Encoder_Lock_Pos_Y = 0.0f;

// ---- 外部变量声明 ----
extern uint8 Run;
extern volatile uint32 System_Run_Ms;
extern float IMU_Yaw_360;
extern float IMU_Yaw_Total;             // car_pose_init 需同时初始化累加器
extern float Filtered_Encoder[4];
extern volatile uint8 beep_trigger;
extern volatile uint8 beep_count;             // 多声蜂鸣计数

// ---- 电机测试模式 (motor_control.c) ----
extern uint8  Motor_Test_Mode;               // 0=正常控制, 1=角度环调试, 2=定位测试

// ---- 状态标志 ----
uint8 move_finish_flag = 1;           // 平移完成标志
uint8 rotate_finish_flag = 1;         // 旋转完成标志
float Rotation_Angle = 0.0f;          // 目标旋转角度

uint8 angle_ring_mode = 0;        // 0：锁yaw角度环   1：自转角度环
uint8 position_ring_mode = 0;     // 0：锁定位置环    1：移动位置环

// ---- 梯形轨迹规划器实例 (X/Y 独立) ----
Trapz_Profile_t Profile_X = {0};
Trapz_Profile_t Profile_Y = {0};

// ---- 视觉投票 (路点完成后连续帧不变确认) ----
#define VISION_VOTE_STREAK_N  3     // 连续不变帧数阈值
#define VISION_VOTE_TIMEOUT_MS 500  // 投票超时 (ms)

static uint16 vision_vote_last_x = 0;     // 上一帧X值
static uint16 vision_vote_last_y = 0;     // 上一帧Y值
static uint8  vision_vote_x_streak = 0;   // X连续不变计数
static uint8  vision_vote_y_streak = 0;   // Y连续不变计数
static uint16 vision_voted_x = 0;         // X确认值 (像素)
static uint16 vision_voted_y = 0;         // Y确认值 (像素)
static uint8  vision_vote_x_done = 0;     // X确认完成
static uint8  vision_vote_y_done = 0;     // Y确认完成
static uint32 vision_vote_start_ms = 0;   // 投票开始时间戳
static uint8  vision_vote_active = 0;     // 投票进行中
static uint8  vision_vote_is_forced = 0;  // 本次投票由旋转标志触发 → 失败需回传
static uint8  vision_rotation_just_done = 0; // 上一个是旋转路点 → 下一个强制视觉

// ---- 视觉误差软吸收 (不硬覆盖, 每20ms逐步注入) ----
#define VISION_ABSORB_RATE   0.15f    // 每周期吸收比例
#define VISION_ABSORB_DONE   0.002f   // 残余阈值 (2mm)
#define VISION_ABSORB_MAX_MS 2000     // 最大吸收时间 (ms)
static float vision_corr_x = 0.0f;         // 待吸收视觉误差 X (米)
static float vision_corr_y = 0.0f;         // 待吸收视觉误差 Y (米)
static uint8  vision_absorb_active = 0;    // 1=正在吸收
static uint32 vision_absorb_start_ms = 0;  // 吸收开始时间
static uint8  vision_corr_pending = 0;     // 已有视觉误差, 等下一段吸收
static uint8  vision_absorb_started_this_segment = 0; // 本段是否已启动过吸收

uint8 action_state = 0;           // 路点状态机状态号 (0~5)
uint8 Nav_Curr_Waypoint = 0;      // 当前路点索引

// ---- 视觉快照融合状态 ----
uint8 Vision_Trim_Enable = 0;       // 视觉快照使能 (KEY_2切换, 默认关闭/纯编码器模式)
uint8 vision_snapshot_cooldown = 0; // 快照冷却计数 (>0=冷却中, 0=允许快照)
uint8 vision_snapshot_count = 0;    // 快照生效次数 (调试用)

// ---- 侦察执行状态 (EXEC_SCOUT 阶段) ----
uint8 scout_active = 0;              // 1=侦察阶段激活
uint8 scout_wait_scan = 0;          // 1=等待 UART4 识别
uint8 scout_current_idx = 0;        // 当前侦察点索引
uint8 scout_item_count = 0;         // 侦察点总数
ScoutItem_t scout_items[32];        // 侦察元数据 (含 UART4 识别结果)

// ---- UART4 识别超时计数 (20ms 周期) ----
#define SCOUT_SCAN_TIMEOUT 50      // 1秒超时 (50 × 20ms)
uint16 scout_scan_timeout = 0;

// ==========================================
// UART4 投票容器 — 多帧投票排除单帧误识别
// ==========================================
#define UART4_SCAN_BUF_LEN     8
#define UART4_VOTE_NO_RESULT   0xFF
#define UART4_VOTE_MAX_VALUE   19

static uint8 scout_uart4_buf[UART4_SCAN_BUF_LEN];
static uint8 scout_uart4_buf_count = 0;
uint8 scout_uart4_voted_raw = 0xFF;  // 全局可见 (Page1 显示)
uint8 scout_no_pattern_mode = 0;     //无图案快速模式标志 (UART4收到21触发→匈牙利推箱)
GridPos_t g_fast_push_player = {0, 0}; // 21触发时保存的车位 (grid坐标), fast_push_plan 起点

// ---- 投票: 找出现次数 > 1 且超过 2/3 多数的值 ----
static uint8 findDominantUart4Number(uint8 *arr, uint8 length)
{
    uint8 counts[UART4_VOTE_MAX_VALUE + 1] = {0};
    uint8 valid_count = 0;
    uint8 best_value = UART4_VOTE_NO_RESULT;
    uint8 best_count = 0;

    if (arr == NULL || length == 0) return UART4_VOTE_NO_RESULT;

    for (uint8 i = 0; i < length; i++) {
        uint8 v = arr[i];
        if (v <= UART4_VOTE_MAX_VALUE) {
            counts[v]++;
            valid_count++;
        }
    }

    if (valid_count == 0) return UART4_VOTE_NO_RESULT;

    for (uint8 v = 0; v <= UART4_VOTE_MAX_VALUE; v++) {
        if (counts[v] > best_count) {
            best_count = counts[v];
            best_value = v;
        }
    }

    if (best_count > 1 && ((uint16)best_count * 3 > (uint16)valid_count * 2)) {
        return best_value;
    }

    return UART4_VOTE_NO_RESULT;
}

static void scout_uart4_vote_reset(void)
{
    memset(scout_uart4_buf, 0xFF, sizeof(scout_uart4_buf));
    scout_uart4_buf_count = 0;
    scout_uart4_voted_raw = 0xFF;
}

static void scout_uart4_vote_push(uint8 raw)
{
    if (raw > UART4_VOTE_MAX_VALUE) return;

    if (scout_uart4_buf_count < UART4_SCAN_BUF_LEN) {
        scout_uart4_buf[scout_uart4_buf_count++] = raw;
    } else {
        for (uint8 i = 1; i < UART4_SCAN_BUF_LEN; i++) {
            scout_uart4_buf[i - 1] = scout_uart4_buf[i];
        }
        scout_uart4_buf[UART4_SCAN_BUF_LEN - 1] = raw;
    }
}

// ==========================================
// 函数名称：scout_scan_poll
// ==========================================
static void scout_scan_poll(void) {
    if (!scout_wait_scan) return;
    if (scout_current_idx >= scout_item_count) {
        scout_wait_scan = 0;
        return;
    }

    if (uart4_received_number != 0xFF) {
        uint8 raw = uart4_received_number;
        uart4_received_number = 0xFF;

        if (raw == 21) {
            scout_items[scout_current_idx].id = 0xFF;
            scout_items[scout_current_idx].valid = 0;
            scout_current_idx++;

            scout_uart4_vote_reset();
            scout_uart4_voted_raw = 0xFF;
            uart4_received_number = 0xFF;
            scout_scan_timeout = 0;
            scout_wait_scan = 0;

            Nav_Curr_Waypoint++;
            action_state = 1;
            return;
        }

        {
            uint8 is_box = scout_items[scout_current_idx].is_box;
            uint8 type_ok;
            if (is_box) type_ok = (raw >= 10 && raw <= 19);
            else        type_ok = (raw <= 9);

            if (type_ok) {
                scout_uart4_vote_push(raw);
            }
        }

        uint8 voted = findDominantUart4Number(scout_uart4_buf, scout_uart4_buf_count);
        scout_uart4_voted_raw = voted;

        if (voted != UART4_VOTE_NO_RESULT) {
            uint8 id;
            if (scout_accept_number(voted, scout_items[scout_current_idx].is_box, &id)) {
                scout_items[scout_current_idx].id = id;
                scout_items[scout_current_idx].valid = 1;

                scout_wait_scan = 0;
                scout_scan_timeout = 0;
                scout_current_idx++;
                Nav_Curr_Waypoint++;
                action_state = 1;
            }
        }
        return;
    }

    scout_scan_timeout++;
    if (scout_scan_timeout >= SCOUT_SCAN_TIMEOUT) {
        scout_items[scout_current_idx].id = 0xFF;
        scout_items[scout_current_idx].valid = 0;

        scout_wait_scan = 0;
        scout_scan_timeout = 0;
        scout_uart4_vote_reset();
        scout_uart4_voted_raw = 0xFF;
        uart4_received_number = 0xFF;

        scout_current_idx++;
        Nav_Curr_Waypoint++;
        action_state = 1;
    }
}

// ==========================================
// 函数名称：xy_speed_to_encoder
// ==========================================
volatile uint8 car_flow_state = 0;
volatile uint8 car_error_code = 0;

void xy_speed_to_encoder(float Target_V_X, float Target_V_Y) {
    V_Fl_Move = Target_V_Y + Target_V_X;
    V_Fr_Move = Target_V_Y - Target_V_X;
    V_Rl_Move = Target_V_Y - Target_V_X;
    V_Rr_Move = Target_V_Y + Target_V_X;
}

// ==========================================
// 函数名称：w_speed_to_encoder
// ==========================================
void w_speed_to_encoder(float Target_W) {
    float V_Fl = V_Fl_Move - Target_W * K_PARAM;
    float V_Fr = V_Fr_Move + Target_W * K_PARAM;
    float V_Rl = V_Rl_Move - Target_W * K_PARAM;
    float V_Rr = V_Rr_Move + Target_W * K_PARAM;

    Target_Encoder[0] = V_Rl * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[1] = V_Rr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[2] = V_Fr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[3] = V_Fl * PULSE_PER_METER * MAP_PERIOD_20MS;
}

// ==========================================
// 函数名称：angle_diff
// ==========================================
static float angle_diff(float target, float actual) {
    float diff = fmodf(target - actual, 360.0f);
    if (diff > 180.0f) diff -= 360.0f;
    else if (diff < -180.0f) diff += 360.0f;
    return diff;
}

// ==========================================
// 函数名称：lock_yaw_pid_update
// ==========================================
PID_t Angle_Pid = {
    .Kp = 4.5f,
    .Ki = 0.08f,
    .Kd = 0.0f,
    .OutMax = 60.0f,
    .OutMin = -60.0f
};
float Angle_Test_Target = 0.0f;
void lock_yaw_pid_update(void) {
    float yaw_error = angle_diff(Lock_Yaw_Angle, IMU_Yaw_360);

    Angle_Pid.Target = 0.0f;
    Angle_Pid.Actual = -yaw_error;

    if (fabsf(yaw_error) < 8.0f) {
        if (Motor_Test_Mode != 1) {
            Angle_Pid.Ki = 0.08f;
        }
    } else {
        if (Motor_Test_Mode != 1) {
            Angle_Pid.Ki = 0.0f;
        }
        Angle_Pid.ErrorInt = 0.0f;
    }

    position_pid_update(&Angle_Pid);

    float max_i_out = 15.0f;
    if (Angle_Pid.Ki > 0.0f) {
        if ((Angle_Pid.ErrorInt * Angle_Pid.Ki) > max_i_out) {
            Angle_Pid.ErrorInt = max_i_out / Angle_Pid.Ki;
        } else if ((Angle_Pid.ErrorInt * Angle_Pid.Ki) < -max_i_out) {
            Angle_Pid.ErrorInt = -max_i_out / Angle_Pid.Ki;
        }
    }

    if (fabsf(Target_V_X) < 0.01f && fabsf(Target_V_Y) < 0.01f && fabsf(yaw_error) < 0.3f) {
        Angle_Pid.Out = 0.0f;
        Angle_Pid.ErrorInt = 0.0f;
    }
}

// ==========================================
// 函数名称：self_rotation_pid_update
// ==========================================
PID_t Rotation_Pid = {
    .Kp = 50.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .OutMax = 420.0f,
    .OutMin = -420.0f
};

void self_rotation_pid_update(float Rotation_Angle)
{
    float yaw_error = angle_diff(Rotation_Angle, IMU_Yaw_360);

    if(fabsf(yaw_error) < ROTATE_FINISH_ERR) {
        rotate_finish_flag = 1;
        Lock_Yaw_Angle = Rotation_Angle;
        angle_ring_mode = 0;
        Rotation_Pid.Out = 0.0f;
        return;
    }

    Rotation_Pid.Target = 0.0f;
    Rotation_Pid.Actual = -yaw_error;
    position_pid_update(&Rotation_Pid);

    float max_dec_w = 900.0f;
    float limit_w = sqrtf(2.0f * max_dec_w * fabsf(yaw_error));
    if (fabsf(Rotation_Pid.Out) > limit_w) {
        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? limit_w : -limit_w;
    }

    float min_w = 15.0f;
    if (fabsf(Rotation_Pid.Out) < min_w) {
        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? min_w : -min_w;
    }
}

// ==========================================
// 函数名称：encoder_to_speed
// ==========================================
void encoder_to_speed(void) {
    float V_Rl = (Filtered_Encoder[0] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Rr = (Filtered_Encoder[1] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fr = (Filtered_Encoder[2] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fl = (Filtered_Encoder[3] / PULSE_PER_METER) / MAP_PERIOD_20MS;

    float Actual_Local_Vy = (V_Fl + V_Fr + V_Rl + V_Rr) / 4.0f;
    float Actual_Local_Vx = (V_Fl - V_Fr - V_Rl + V_Rr) / 4.0f;

    Actual_Local_Vy *= ODOM_EFFICIENCY_Y;
    Actual_Local_Vx *= ODOM_EFFICIENCY_X;

    // 将 X 轴横移带来的隐性 Y 轴滑移注入到里程计实际速度中
    Actual_Local_Vy += Actual_Local_Vx * ODOM_Y_DRIFT_PER_X;

    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    Global_Vel_X =  Actual_Local_Vx * cosf(Yaw_Rad) + Actual_Local_Vy * sinf(Yaw_Rad);
    Global_Vel_Y =  Actual_Local_Vx * sinf(Yaw_Rad) - Actual_Local_Vy * cosf(Yaw_Rad);

    Encoder_Pos_X += Global_Vel_X * CTRL_PERIOD_20MS;
    Encoder_Pos_Y += Global_Vel_Y * CTRL_PERIOD_20MS;
}

// =======================================================================
// 静态锁位PID
// =======================================================================
PID_t Lock_Pos_X_Pid = {
    .Kp = 1.4f, .Ki = 0.00015f, .Kd = 0.004f,
    .OutMax = 1.0f, .OutMin = -1.0f
};
PID_t Lock_Pos_Y_Pid = {
    .Kp = 1.26f, .Ki = 0.000002f, .Kd = 0.008f,
    .OutMax = 0.8f, .OutMin = -0.8f
};

PID_t Lock_Pos_X_Rotate_Pid = {
    .Kp = 1.30f, .Ki = 0.01f, .Kd = 0.006f,
    .OutMax = 0.5f, .OutMin = -0.5f
};
PID_t Lock_Pos_Y_Rotate_Pid = {
    .Kp = 1.40f, .Ki = 0.012f, .Kd = 0.008f,
    .OutMax = 0.5f, .OutMin = -0.5f
};

void encoder_lock_position(void) {
    float Err_X_Global = Encoder_Lock_Pos_X - Active_Pos_X;
    float Err_Y_Global = Encoder_Lock_Pos_Y - Active_Pos_Y;

    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);
    float Err_X_Local = Err_X_Global * cos_y + Err_Y_Global * sin_y;
    float Err_Y_Local = Err_X_Global * sin_y - Err_Y_Global * cos_y;

    PID_t *pid_x = (angle_ring_mode == 1) ? &Lock_Pos_X_Rotate_Pid : &Lock_Pos_X_Pid;
    PID_t *pid_y = (angle_ring_mode == 1) ? &Lock_Pos_Y_Rotate_Pid : &Lock_Pos_Y_Pid;

    float Out_V_X_Local = 0.0f, Out_V_Y_Local = 0.0f;

    if(fabsf(Err_Y_Local) < POSITION_TOLERANCE) {
        Out_V_Y_Local = 0.0f;
        pid_y->ErrorInt = 0.0f;
    } else {
        pid_y->Target = 0;
        pid_y->Actual = -Err_Y_Local;
        position_pid_update(pid_y);
        Out_V_Y_Local = pid_y->Out;
    }

    if(fabsf(Err_X_Local) < POSITION_TOLERANCE) {
        Out_V_X_Local = 0.0f;
        pid_x->ErrorInt = 0.0f;
    } else {
        pid_x->Target = 0;
        pid_x->Actual = -Err_X_Local;
        position_pid_update(pid_x);
        Out_V_X_Local = pid_x->Out;
    }

    Target_V_X = Out_V_X_Local;
    Target_V_Y = Out_V_Y_Local;
}

// ==========================================
// 视觉相关函数
// ==========================================
static void vision_vote_start(void)
{
    vision_uart_enable_position_rx(1);

    vision_vote_last_x = 0;
    vision_vote_last_y = 0;
    vision_vote_x_streak = 0;
    vision_vote_y_streak = 0;
    vision_vote_x_done = 0;
    vision_vote_y_done = 0;
    vision_voted_x = 0;
    vision_voted_y = 0;
    vision_vote_active = 1;
    vision_vote_start_ms = System_Run_Ms;
}

static uint8 car_near_special_element(void)
{
    uint8 row, col;
    map_meter_to_grid(Active_Pos_X, Active_Pos_Y, &row, &col);

    const int8 dr[4] = {-1, 1, 0, 0};
    const int8 dc[4] = {0, 0, -1, 1};

    for (uint8 i = 0; i < 4; i++) {
        int8 nr = (int8)row + dr[i];
        int8 nc = (int8)col + dc[i];
        if (nr >= 0 && nr < MAP_ROWS && nc >= 0 && nc < MAP_COLS) {
            uint8 ch = grid_map[nr][nc];
            if (ch == '$' || ch == '.' || ch == MAP_CELL_BOMB) {
                return 1;
            }
        }
    }
    return 0;
}

static uint8 vision_vote_task(void)
{
    if (!vision_vote_active) return 1;

    if (System_Run_Ms - vision_vote_start_ms > VISION_VOTE_TIMEOUT_MS) {
        vision_vote_active = 0;
        if (vision_vote_is_forced) {
            vision_rotation_just_done = 1;
            vision_vote_is_forced = 0;
        }
        return 1;
    }

    if (vision_pos_ready && Vision_Last_Update_Time >= vision_vote_start_ms) {
        vision_pos_ready = 0;

        uint16 rx = Vision_Pos_X;
        uint16 ry = Vision_Pos_Y;

        if (!vision_vote_x_done) {
            if (rx == vision_vote_last_x) {
                if (++vision_vote_x_streak >= VISION_VOTE_STREAK_N) {
                    vision_vote_x_done = 1;
                    vision_voted_x = rx;
                }
            } else {
                vision_vote_last_x = rx;
                vision_vote_x_streak = 1;
            }
        }

        if (!vision_vote_y_done) {
            if (ry == vision_vote_last_y) {
                if (++vision_vote_y_streak >= VISION_VOTE_STREAK_N) {
                    vision_vote_y_done = 1;
                    vision_voted_y = ry;
                }
            } else {
                vision_vote_last_y = ry;
                vision_vote_y_streak = 1;
            }
        }
    }

    if (vision_vote_x_done && vision_vote_y_done) {
        float vis_x, vis_y;
        map_px_to_meter(vision_voted_x, vision_voted_y, &vis_x, &vis_y);

        vision_corr_x = vis_x - Active_Pos_X;
        vision_corr_y = vis_y - Active_Pos_Y;
        vision_corr_pending = 1;

        vision_snapshot_cooldown = VISION_COOLDOWN_MAX;
        vision_snapshot_count++;
        vision_vote_active = 0;
        vision_vote_is_forced = 0;
        beep_count = 1;
        return 1;
    }

    return 0;
}

static uint8 vision_absorb_task(void)
{
    if (!vision_absorb_active) return 1;

    if (System_Run_Ms - vision_absorb_start_ms > VISION_ABSORB_MAX_MS) {
        vision_absorb_active = 0;
        vision_corr_x = 0.0f;
        vision_corr_y = 0.0f;
        return 1;
    }

    float step_x = vision_corr_x * VISION_ABSORB_RATE;
    float step_y = vision_corr_y * VISION_ABSORB_RATE;

    Segment_Start_X += step_x;
    Segment_Start_Y += step_y;
    Active_Pos_X    += step_x;
    Active_Pos_Y    += step_y;

    vision_corr_x -= step_x;
    vision_corr_y -= step_y;

    if (fabsf(vision_corr_x) < VISION_ABSORB_DONE &&
        fabsf(vision_corr_y) < VISION_ABSORB_DONE) {
        vision_absorb_active = 0;
        vision_corr_x = 0.0f;
        vision_corr_y = 0.0f;
        return 1;
    }
    return 0;
}

// ==========================================
// 函数名称：trapz_profile_init
// ==========================================
void trapz_profile_init(Trapz_Profile_t *prof, float start, float target, float vmax, float amax, float dmax, float kp)
{
    prof->start_pos = start;
    prof->target_pos = target;
    prof->v_max = vmax;
    prof->a_max = amax;
    prof->d_max = dmax;
    prof->track_kp = kp;
    prof->t_current = 0.0f;
    prof->is_finished = 0;

    prof->p_ref = start;
    prof->v_ref = 0.0f;

    float dist = target - start;
    prof->sign = (dist > 0.0f) ? 1.0f : ((dist < 0.0f) ? -1.0f : 0.0f);
    prof->total_dist = fabsf(dist);

    if (prof->total_dist < 0.001f) {
        prof->t_total = 0.0f;
        prof->is_finished = 1;
        return;
    }

    float s_accel = (vmax * vmax) / (2.0f * amax);
    float s_decel = (vmax * vmax) / (2.0f * dmax);

    if (s_accel + s_decel > prof->total_dist) {
        prof->v_peak = sqrtf((2.0f * prof->total_dist * amax * dmax) / (amax + dmax));
        prof->t_accel = prof->v_peak / amax;
        prof->t_decel = prof->v_peak / dmax;
        prof->t_cruise = 0.0f;
    } else {
        prof->v_peak = vmax;
        prof->t_accel = vmax / amax;
        prof->t_decel = vmax / dmax;
        prof->t_cruise = (prof->total_dist - s_accel - s_decel) / vmax;
    }

    prof->t_total = prof->t_accel + prof->t_cruise + prof->t_decel;
}

// ==========================================
// 函数名称：trapz_profile_update
// ==========================================
void trapz_profile_update(Trapz_Profile_t *prof, float dt)
{
    if (prof->is_finished) {
        prof->v_ref = 0.0f;
        prof->p_ref = prof->target_pos;
        return;
    }

    prof->t_current += dt;
    float t = prof->t_current;

    if (t < prof->t_accel) {
        prof->v_ref = prof->a_max * t;
        prof->p_ref = 0.5f * prof->a_max * t * t;
    }
    else if (t < prof->t_accel + prof->t_cruise) {
        prof->v_ref = prof->v_peak;
        float s_accel = 0.5f * prof->a_max * prof->t_accel * prof->t_accel;
        float t_cruise_elapsed = t - prof->t_accel;
        prof->p_ref = s_accel + prof->v_peak * t_cruise_elapsed;
    }
    else if (t < prof->t_total) {
        float t_decel_elapsed = t - prof->t_accel - prof->t_cruise;
        prof->v_ref = prof->v_peak - prof->d_max * t_decel_elapsed;

        float s_accel = 0.5f * prof->a_max * prof->t_accel * prof->t_accel;
        float s_cruise = prof->v_peak * prof->t_cruise;
        prof->p_ref = s_accel + s_cruise
                    + (prof->v_peak * t_decel_elapsed)
                    - (0.5f * prof->d_max * t_decel_elapsed * t_decel_elapsed);
    }
    else {
        prof->v_ref = 0.0f;
        prof->p_ref = prof->total_dist;
        prof->is_finished = 1;
    }

    prof->v_ref *= prof->sign;
    prof->p_ref = prof->start_pos + (prof->p_ref * prof->sign);
}

// ==========================================
// 函数名称：move_position_continuous
// ==========================================
void move_position_continuous(void)
{
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);

    trapz_profile_update(&Profile_X, CTRL_PERIOD_20MS);
    trapz_profile_update(&Profile_Y, CTRL_PERIOD_20MS);

    float Err_X_Global = Profile_X.p_ref - Active_Pos_X;
    float Err_Y_Global = Profile_Y.p_ref - Active_Pos_Y;

    float Err_X_Local = Err_X_Global * cos_y + Err_Y_Global * sin_y;
    float Err_Y_Local = Err_X_Global * sin_y - Err_Y_Global * cos_y;

    float V_Ref_X_Local = Profile_X.v_ref * cos_y + Profile_Y.v_ref * sin_y;
    float V_Ref_Y_Local = Profile_X.v_ref * sin_y - Profile_Y.v_ref * cos_y;

    Target_V_X = V_Ref_X_Local + Profile_X.track_kp * Err_X_Local;
    Target_V_Y = V_Ref_Y_Local + Profile_Y.track_kp * Err_Y_Local;

    // 死区强穿透
    if (Profile_X.is_finished && fabsf(Err_X_Local) >= GRID_TOLERANCE) {
        float min_vx = 0.08f;
        if (fabsf(Target_V_X) < min_vx) {
            Target_V_X = (Err_X_Local > 0.0f) ? min_vx : -min_vx;
        }
    }
    if (Profile_Y.is_finished && fabsf(Err_Y_Local) >= GRID_TOLERANCE) {
        float min_vy = 0.08f;
        if (fabsf(Target_V_Y) < min_vy) {
            Target_V_Y = (Err_Y_Local > 0.0f) ? min_vy : -min_vy;
        }
    }

    // 正交前馈解耦: 与里程计注入完美配合
    Target_V_Y += Target_V_X * CROSS_COUPLE_Y_FROM_X;

    if (Profile_X.is_finished && Profile_Y.is_finished) {
        float final_err_x = fabsf(Target_Pos_X - Active_Pos_X);
        float final_err_y = fabsf(Target_Pos_Y - Active_Pos_Y);

        if (final_err_x < GRID_TOLERANCE && final_err_y < GRID_TOLERANCE) {
            Target_V_X = 0.0f;
            Target_V_Y = 0.0f;
            position_ring_mode = 0;
            Encoder_Lock_Pos_X = Target_Pos_X;
            Encoder_Lock_Pos_Y = Target_Pos_Y;
            move_finish_flag = 1;

            if (vision_corr_pending
                && !vision_absorb_active
                && !vision_absorb_started_this_segment
                && Vision_Trim_Enable) {

                vision_corr_pending = 0;
                vision_absorb_active = 1;
                vision_absorb_started_this_segment = 1;
                vision_absorb_start_ms = System_Run_Ms;
            }
        }
    }
}

// ==========================================
// 函数名称：encoder_update_active_position
// ==========================================
void encoder_update_active_position(void) {
    Active_Pos_X = Segment_Start_X + Encoder_Pos_X;
    Active_Pos_Y = Segment_Start_Y + Encoder_Pos_Y;
}

// ==========================================
// 函数名称：move_to_position
// ==========================================
void move_to_position(float x, float y) {
    Segment_Start_X = Active_Pos_X;
    Segment_Start_Y = Active_Pos_Y;
    Encoder_Pos_X = 0.0f;
    Encoder_Pos_Y = 0.0f;
    Target_Pos_X = x;
    Target_Pos_Y = y;
    Encoder_Lock_Pos_X = x;
    Encoder_Lock_Pos_Y = y;

    vision_absorb_started_this_segment = 0;

    trapz_profile_init(&Profile_X, Active_Pos_X, x, TRAPZ_MAX_V_X, TRAPZ_MAX_A_X, TRAPZ_MAX_D_X, TRAPZ_TRACK_KP_X);
    trapz_profile_init(&Profile_Y, Active_Pos_Y, y, TRAPZ_MAX_V_Y, TRAPZ_MAX_A_Y, TRAPZ_MAX_D_Y, TRAPZ_TRACK_KP_Y);

    move_finish_flag = 0;
    position_ring_mode = 1;
}

// ==========================================
// 函数名称：rotate_to_angle
// ==========================================
void rotate_to_angle(float angle) {
    Rotation_Angle = angle;
    rotate_finish_flag = 0;
    angle_ring_mode = 1;

    Lock_Pos_X_Rotate_Pid.ErrorInt = 0.0f;
    Lock_Pos_Y_Rotate_Pid.ErrorInt = 0.0f;
}

// ==========================================
// 函数名称：car_pose_init
// ==========================================
void car_pose_init(float init_x_meter, float init_y_meter, float init_yaw_deg) {
    Segment_Start_X = init_x_meter;
    Segment_Start_Y = init_y_meter;
    Active_Pos_X = init_x_meter;
    Active_Pos_Y = init_y_meter;
    Encoder_Pos_X = 0.0f;
    Encoder_Pos_Y = 0.0f;

    Target_Pos_X = init_x_meter;
    Target_Pos_Y = init_y_meter;
    Encoder_Lock_Pos_X = init_x_meter;
    Encoder_Lock_Pos_Y = init_y_meter;

    IMU_Yaw_Total = init_yaw_deg;
    IMU_Yaw_360  = init_yaw_deg;
    Lock_Yaw_Angle = init_yaw_deg;

    position_ring_mode = 0;
    angle_ring_mode = 0;
    move_finish_flag = 1;
    rotate_finish_flag = 1;
    Target_V_X = 0.0f;
    Target_V_Y = 0.0f;
}

// ==========================================
// 函数名称：waypoint_clear
// ==========================================
void waypoint_clear(void) {
    Global_Nav_Path.count = 0;
    Nav_Curr_Waypoint = 0;
}

// ==========================================
// 函数名称：waypoint_add
// ==========================================
void waypoint_add(float x, float y, float yaw) {
    if (Global_Nav_Path.count < MAX_WAYPOINTS) {
        uint8 i = Global_Nav_Path.count;
        Global_Nav_Path.points[i].target_x   = x;
        Global_Nav_Path.points[i].target_y   = y;
        Global_Nav_Path.points[i].target_yaw = yaw;
        Global_Nav_Path.count++;
    }
}

// ==========================================
// 路点状态机与主任务
// ==========================================
void execute_global_path(void)
{
    if (Global_Nav_Path.count > 0)
    {
        Nav_Curr_Waypoint = 0;
        action_state = 1;
    }
}

void car_control_main_task(void)
{
    if (!Run)
    {
        if (car_flow_state != CAR_FLOW_IDLE)
        {
            car_flow_state = CAR_FLOW_IDLE;
        }
        return;
    }

    switch (car_flow_state)
    {
        case CAR_FLOW_IDLE:
            car_flow_state = CAR_FLOW_PREPARE_START;
            car_error_code = CAR_ERROR_NONE;
            break;

        case CAR_FLOW_PREPARE_START:
        {
            if (Motor_Test_Mode != 0) {
                car_flow_state = CAR_FLOW_FINISHED;
                break;
            }

            car_error_code = CAR_ERROR_NONE;
            scout_active = 0;
            scout_wait_scan = 0;
            scout_current_idx = 0;
            scout_item_count = 0;
            scout_scan_timeout = 0;
            scout_uart4_voted_raw = 0xFF;
            vision_snapshot_count = 0;
            vision_snapshot_cooldown = 0;

            car_pose_init(Car_Start_X, Car_Start_Y, Car_Start_Yaw);

            waypoint_clear();
            waypoint_add(0.5f, 1.3f, 270.0f);
            execute_global_path();

            car_flow_state = CAR_FLOW_EXEC_START_MOVE;
            break;
        }

        case CAR_FLOW_EXEC_START_MOVE:
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count && action_state == 0)
            {
                car_flow_state = CAR_FLOW_WAIT_MAP;
                vision_uart_request_map();
            }
            break;

        case CAR_FLOW_WAIT_MAP:
            if (vision_uart_consume_map_ready())
            {
                car_flow_state = CAR_FLOW_PLAN_SCOUT;
            }
            else if (vision_uart_is_map_failed())
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_MAP_TIMEOUT;
                Run = 0;
            }
            break;

        case CAR_FLOW_PLAN_SCOUT:
        {
            if (plan_scout_path(grid_map, scout_items, &scout_item_count))
            {
                car_flow_state = CAR_FLOW_EXEC_SCOUT;
                scout_active = 1;
                scout_current_idx = 0;
                scout_wait_scan = 0;
                execute_global_path();
            }
            else
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_PLAN_FAILED;
                Run = 0;
            }
            break;
        }

        case CAR_FLOW_EXEC_SCOUT:
            if (scout_current_idx >= scout_item_count
                && Nav_Curr_Waypoint >= Global_Nav_Path.count
                && action_state == 0)
            {
                beep_count = 1;
                scout_active = 0;
                scout_wait_scan = 0;

                car_flow_state = CAR_FLOW_PLAN_PUSH;
            }
            break;

        case CAR_FLOW_PLAN_PUSH:
        {
            if (push_box_plan_from_scout(grid_map, scout_items, scout_item_count))
            {
                car_flow_state = CAR_FLOW_EXEC_PUSH;
                execute_global_path();
            }
            else
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_PLAN_FAILED;
                Run = 0;
            }
            break;
        }

        case CAR_FLOW_EXEC_PUSH:
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count
                && action_state == 0)
            {
                car_flow_state = CAR_FLOW_RETURN_HOME;
            }
            break;

        case CAR_FLOW_RETURN_HOME:
            waypoint_clear();
            waypoint_add(Car_Start_X, Car_Start_Y, Car_Start_Yaw);
            execute_global_path();
            car_flow_state = CAR_FLOW_EXEC_RETURN_HOME;
            break;

        case CAR_FLOW_EXEC_RETURN_HOME:
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count && action_state == 0)
            {
                car_flow_state = CAR_FLOW_FINISHED;
                Run = 0;
            }
            break;

        case CAR_FLOW_FINISHED:
        case CAR_FLOW_ERROR:
            break;

        default:
            car_flow_state = CAR_FLOW_IDLE;
            break;
    }
}

void move_state_machine(void)
{
    if (!Run)
    {
        action_state = 0;
        return;
    }

    if (scout_wait_scan) return;

    switch (action_state)
    {
        case 0:
            break;

        case 1:
            if (Nav_Curr_Waypoint < Global_Nav_Path.count) {
                Waypoint_t *wp = &Global_Nav_Path.points[Nav_Curr_Waypoint];
                move_to_position(wp->target_x, wp->target_y);

                if (scout_active && wp->target_yaw >= 0.0f) {
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                }
                action_state = 2;
            } else {
                action_state = 0;
            }
            break;

        case 2:
            if (move_finish_flag)
            {
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                if (yaw >= 0.0f && fabsf(angle_diff(yaw, IMU_Yaw_360)) > ANGLE_TOLERANCE)
                {
                    action_state = 3;
                }
                else
                {
                    if (scout_active && yaw >= 0.0f) {
                        scout_uart4_vote_reset();
                        uart4_received_number = 0xFF;
                        scout_scan_timeout = 0;
                        scout_wait_scan = 1;
                    } else {
                        if (car_near_special_element()) {
                            Nav_Curr_Waypoint++;
                            action_state = 1;
                        } else if (vision_rotation_just_done) {
                            vision_rotation_just_done = 0;
                            vision_vote_is_forced = 1;
                            if (car_flow_state != CAR_FLOW_EXEC_START_MOVE
                                && Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                                vision_vote_start();
                                action_state = 5;
                            } else {
                                vision_vote_is_forced = 0;
                                Nav_Curr_Waypoint++;
                                action_state = 1;
                            }
                        } else if (vision_snapshot_cooldown > 0) {
                            vision_snapshot_cooldown--;
                            Nav_Curr_Waypoint++;
                            action_state = 1;
                        } else if (car_flow_state != CAR_FLOW_EXEC_START_MOVE
                                   && Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                            vision_vote_start();
                            action_state = 5;
                        } else {
                            Nav_Curr_Waypoint++;
                            action_state = 1;
                        }
                    }
                }
            }
            break;

        case 3:
            {
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                rotate_to_angle(yaw);

                if (scout_active) {
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                }
                action_state = 4;
            }
            break;

        case 4:
            if (rotate_finish_flag)
            {
                if (scout_active) {
                    scout_uart4_vote_reset();
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                    scout_wait_scan = 1;
                } else {
                    vision_rotation_just_done = 1;
                    Nav_Curr_Waypoint++;
                    action_state = 1;
                }
            }
            break;

        case 5:
            if (vision_vote_task()) {
                Nav_Curr_Waypoint++;
                action_state = 1;
            }
            break;

        default:
            action_state = 0;
            break;
    }
}

// ==========================================
// 函数名称：system_1ms_interrupt_scheduler
// ==========================================
void system_1ms_interrupt_scheduler(void)
{
    // ==========================================
    // 5ms 任务：高频实时闭环
    // ==========================================
    if (System_Run_Ms % 5 == 0)
    {
        imu_update();
        encoder_get();

        if (!Run)
        {
            Target_W = 0.0f;
            V_Fl_Move = 0.0f; V_Fr_Move = 0.0f; V_Rl_Move = 0.0f; V_Rr_Move = 0.0f;
            for (uint8 i = 0; i < 4; i++) { Target_Encoder[i] = 0.0f; }
            motor_control();
            return;
        }

        if (Motor_Test_Mode == 1) {
            Target_W = gyro_control(Rotation_Pid.Out) * (3.14159265f / 180.0f);
        } else if (angle_ring_mode == 0) {
            Target_W = gyro_control(Angle_Pid.Out) * (3.14159265f / 180.0f);
        } else {
            Target_W = gyro_control(Rotation_Pid.Out) * (3.14159265f / 180.0f);
        }

        w_speed_to_encoder(Target_W);
        motor_control();
    }

    // ==========================================
    // 20ms 任务：低频外环控制
    // ==========================================
    if (System_Run_Ms % 20 == 2)
    {
		if (!Run)
        {
            return;
        }

        if (Motor_Test_Mode == 1) {
            encoder_to_speed();
            encoder_update_active_position();
            Target_V_X = 0.0f;
            Target_V_Y = 0.0f;
            xy_speed_to_encoder(Target_V_X, Target_V_Y);

            {
                float yaw_error = angle_diff(Angle_Test_Target, IMU_Yaw_360);
                if (fabsf(yaw_error) < ROTATE_FINISH_ERR) {
                    Rotation_Pid.Out = 0.0f;
                } else {
                    Rotation_Pid.Target = 0.0f;
                    Rotation_Pid.Actual = -yaw_error;
                    position_pid_update(&Rotation_Pid);
                    float max_dec_w = 800.0f;
                    float limit_w = sqrtf(2.0f * max_dec_w * fabsf(yaw_error));
                    if (fabsf(Rotation_Pid.Out) > limit_w) {
                        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? limit_w : -limit_w;
                    }
                    float min_w = 15.0f;
                    if (fabsf(Rotation_Pid.Out) < min_w) {
                        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? min_w : -min_w;
                    }
                }
            }
            return;
        }

        if (Motor_Test_Mode == 2) {
            encoder_to_speed();
            encoder_update_active_position();

            if (position_ring_mode == 1) {
                move_position_continuous();
            } else {
                encoder_lock_position();
            }

            xy_speed_to_encoder(Target_V_X, Target_V_Y);
            lock_yaw_pid_update();
            return;
        }

        // 正常运行模式 (Motor_Test_Mode==0)
        encoder_to_speed();

        encoder_update_active_position();

        if (vision_absorb_active && Vision_Trim_Enable) {
            vision_absorb_task();
        }

        if (position_ring_mode == 1) {
            move_position_continuous();
        } else {
            encoder_lock_position();
        }

        xy_speed_to_encoder(Target_V_X, Target_V_Y);

        if(angle_ring_mode == 0) lock_yaw_pid_update();
        else                     self_rotation_pid_update(Rotation_Angle);

        move_state_machine();

        scout_scan_poll();
    }
}