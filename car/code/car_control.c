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
#define POSITION_TOLERANCE    0.012f //� ��位容差
#define SPEED_ERR_THRESHOLD   10.0f    // 轮速误差阈值 (脉冲, 调试2~5)
#define ODOM_EFFICIENCY_X    0.95f    // 里程计效率补偿 X (横移)----//实测远了就改大
#define ODOM_EFFICIENCY_Y    0.98f    // 里程计效率补偿 Y (纵移)

// ---- 视觉快照融合参数 ----
#define VISION_COOLDOWN_MAX  1   // 快照间隔: 两次快照之间间隔路点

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

// ---- 运动控制参数 ----
float Max_Vel_X   = 0.4f;               // X 轴最大速度 (m/s)
float Max_Acc_X   = 1.2f;               // X 轴最大加速度 (m/s²) — 无线调参用, move_position 走LUT
float Max_Dec_X   = 0.5f;               // X 轴最大减速度 (m/s²)
float Near_Kp_X   = 0.8f;               // X 轴逼近比例增益 — 无线调参用, move_position 走LUT

float Max_Vel_Y   = 0.3f;               // Y 轴最大速度 (m/s)
float Max_Acc_Y   = 0.5f;               // Y 轴最大加速度 (m/s²) — 无线调参用, move_position 走LUT
float Max_Dec_Y   = 0.5f;               // Y 轴最大减速度 (m/s²)
float Near_Kp_Y   = 0.8f;               // Y 轴逼近比例增益 — 无线调参用, move_position 走LUT

float Cross_Coupling_Gain = 0;//0.154f;       // 横移启动交叉耦合补偿 (加速段)----//实测车身x+方向移动，会y-偏移

// ---- 分段调参: 按网格步数查表 (0=默认, 1~5=走1~5格) ----
typedef struct {
    float max_vel;     // 最大速度 (m/s)
    float max_acc;     // 最大加速度 (m/s²)
    float max_dec;     // 最大减速度 (m/s²)
    float near_kp;     // P增益: V_cmd = kp*err, 与刹车曲线sqrt(2*a*err)取min
    float predict_dt;  // 机械延迟预判时间 (s)
} Grid_Step_Param_t;

Grid_Step_Param_t Step_Param_X[6] = {
    // max_vel, max_acc, max_dec, near_kp, predict_dt
    {0.40f, 3.0f, 3.0f, 1.1f, 0.005f}, // [0] 默认 (steps=0: 无该轴移动, 但参数不可为0!)
    {0.40f, 3.8f, 1.7f, 1.1f, 0.00f},  // [1] 走1格 (短距→低速防超调)
    {0.40f, 3.2f, 1.5f, 1.3f, 0.005f}, // [2]
    {0.40f, 3.0f, 1.5f, 1.5f, 0.005f}, // [3]
    {0.40f, 3.0f, 1.5f, 1.5f, 0.005f}, // [4]
    {0.40f, 1.5f, 1.5f, 1.7f, 0.005f}  // [5] 走5格及以上 (长距→高速)
};

Grid_Step_Param_t Step_Param_Y[6] = {
    // max_vel, max_acc, max_dec, near_kp, predict_dt
    {0.50f, 2.0f, 2.0f, 1.1f, 0.004f}, // [0] 默认 (steps=0: 无该轴移动, 但参数不可为0!)
    {0.50f, 3.6f, 3.6f, 1.1f, 0.00f},  // [1] 走1格
    {0.50f, 3.0f, 3.0f, 1.3f, 0.004f}, // [2]
    {0.50f, 2.8f, 2.8f, 1.5f, 0.004f}, // [3]
    {0.50f, 2.0f, 2.0f, 1.5f, 0.004f}, // [4]
    {0.50f, 2.0f, 2.0f, 1.7f, 0.004f}  // [5] 走5格及以上
};

// ---- 外部变量声明 ----
extern uint8 Run;
extern volatile uint32 System_Run_Ms;
extern float IMU_Yaw_360;
extern float IMU_Yaw_Total;             // car_pose_init 需同时初始化累加器
extern float Filtered_Encoder[4];
extern volatile uint8 beep_trigger;
extern volatile uint8 beep_count;             // 多声蜂鸣计数

// ---- 电机测试模式 (motor_control.c) ----
extern uint8  Motor_Test_Mode;               // 0=正常控制, 1=角度环调试

// ---- 状态标志 ----
uint8 move_finish_flag = 1;           // 平移完成标志
uint8 rotate_finish_flag = 1;         // 旋转完成标志
float Rotation_Angle = 0.0f;          // 目标旋转角度

uint8 angle_ring_mode = 0;        // 0：锁yaw角度环   1：自转角度环
uint8 position_ring_mode = 0;     // 0：锁定位置环    1：移动位置环

// ---- 🔴 独立轴到位状态机 (move_position 内部) ----
#define AXIS_LOCK_TOLERANCE      0.018f  // 动态→静态锁轴阈值 (必须 >= GRID_TOLERANCE)
#define AXIS_ARRIVE_CONFIRM_COUNT 3     // 静态锁轴后连续进容差次数阈值
static uint8 axis_x_lock_mode = 0;    // 0=动态追踪, 1=静态锁轴
static uint8 axis_y_lock_mode = 0;
static uint8 axis_x_arrived = 0;      // 到位锁存 (连续3次容差后置1)
static uint8 axis_y_arrived = 0;
static uint8 axis_x_arrive_count = 0; // 静态锁轴后连续进容差计数
static uint8 axis_y_arrive_count = 0;
static int8  axis_x_lock_dir = 0;     // X进入锁轴时的运动方向: 1=正 -1=负 0=无
static int8  axis_y_lock_dir = 0;
static int8  axis_x_lock_err_sign = 0; // X进入锁轴时误差方向
static int8  axis_y_lock_err_sign = 0;

// ---- 🔴 静态捕获模式参数 ----
#define X_STATIC_CAPTURE_KI   0.0005f  // 捕获时Ki
#define X_STATIC_I_LIMIT      0.03f    // I限幅
#define X_STATIC_MAX_V        0.18f    // 捕获最大速度
#define X_ZERO_CROSS_EPS      0.003f   // 过零判定 (3mm)
#define Y_STATIC_CAPTURE_KI   0.0005f
#define Y_STATIC_I_LIMIT      0.03f
#define Y_STATIC_MAX_V        0.18f
#define Y_ZERO_CROSS_EPS      0.003f

// ---- 🔴 视觉投票 (路点完成后连续帧不变确认) ----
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

// ---- 🔴 视觉误差软吸收 (不硬覆盖, 每20ms逐步注入) ----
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
uint8 Vision_Trim_Enable = 1;       // 视觉快照使能 (KEY_2切换, 默认开启)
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
// 🔴 UART4 投票容器 — 多帧投票排除单帧误识别
// ==========================================
#define UART4_SCAN_BUF_LEN     8
#define UART4_VOTE_NO_RESULT   0xFF
#define UART4_VOTE_MAX_VALUE   19

static uint8 scout_uart4_buf[UART4_SCAN_BUF_LEN];
static uint8 scout_uart4_buf_count = 0;
uint8 scout_uart4_voted_raw = 0xFF;  // 全局可见 (Page1 显示)
uint8 scout_no_pattern_mode = 0;     // 🔴 无图案快速模式标志 (UART4收到21触发→匈牙利推箱)
GridPos_t g_fast_push_player = {0, 0}; // 🔴 21触发时保存的车位 (grid坐标), fast_push_plan 起点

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

    // 需要: ①至少2票 ②超过2/3多数
    if (best_count > 1 && ((uint16)best_count * 3 > (uint16)valid_count * 2)) {
        return best_value;
    }

    return UART4_VOTE_NO_RESULT;
}

// ---- 清空投票缓冲区 ----
static void scout_uart4_vote_reset(void)
{
    memset(scout_uart4_buf, 0xFF, sizeof(scout_uart4_buf));
    scout_uart4_buf_count = 0;
    scout_uart4_voted_raw = 0xFF;
}

// ---- 向投票缓冲区追加一个值 (0~19) ----
static void scout_uart4_vote_push(uint8 raw)
{
    if (raw > UART4_VOTE_MAX_VALUE) return;  // 20/21 不进投票

    if (scout_uart4_buf_count < UART4_SCAN_BUF_LEN) {
        scout_uart4_buf[scout_uart4_buf_count++] = raw;
    } else {
        // 环形: 丢弃最旧的, 追加最新的
        for (uint8 i = 1; i < UART4_SCAN_BUF_LEN; i++) {
            scout_uart4_buf[i - 1] = scout_uart4_buf[i];
        }
        scout_uart4_buf[UART4_SCAN_BUF_LEN - 1] = raw;
    }
}

// ==========================================
// 函数名称：scout_scan_poll
// 函数功能：侦察扫描轮询 — 多帧投票 + 超时保护
//           🔴 收集 UART4 帧→投票→仅稳定多数通过后才配对
//           在 move_state_machine 之后调用
// 调用周期：每 20ms (system_1ms_interrupt_scheduler 末尾)
// ==========================================
static void scout_scan_poll(void) {
    if (!scout_wait_scan) return;
    if (scout_current_idx >= scout_item_count) {
        scout_wait_scan = 0;
        return;
    }

    // 检查 UART4 数据 → 投入投票容器
    if (uart4_received_number != 0xFF) {
        uint8 raw = uart4_received_number;
        uart4_received_number = 0xFF;

        // 🔴 21 = 当前点未识别 → 标记无效, 继续下一个侦察点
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

        // 🔴 类型预过滤: 不匹配的数据不进入投票容器
        //    看箱子 → 只收 10~19, 看目标 → 只收 0~9
        {
            uint8 is_box = scout_items[scout_current_idx].is_box;
            uint8 type_ok;
            if (is_box) type_ok = (raw >= 10 && raw <= 19);
            else        type_ok = (raw <= 9);

            if (type_ok) {
                scout_uart4_vote_push(raw);
            }
            // 类型不匹配 → 丢弃, 不污染投票
        }

        // 投票: 找稳定多数
        uint8 voted = findDominantUart4Number(scout_uart4_buf, scout_uart4_buf_count);
        scout_uart4_voted_raw = voted;

        if (voted != UART4_VOTE_NO_RESULT) {
            // 🔴 投票出结果 → 解析 id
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

    // 超时保护: 超时 → 标记未识别, 继续下一个侦察点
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
// 函数功能：将车身坐标系目标速度 (X, Y) 分解为四个麦克纳姆轮的期望速度
//           Target_V_X/Y 已是车身系速度，无需全局→局部旋转
//           按麦克纳姆轮逆运动学直接分配
// ==========================================
volatile uint8 car_flow_state = 0;
volatile uint8 car_error_code = 0;

void xy_speed_to_encoder(float Target_V_X, float Target_V_Y) {
    // 麦克纳姆轮逆运动学分配 (车身系速度 → 四轮速度)
    V_Fl_Move = Target_V_Y + Target_V_X;   // 左前 = Vy + Vx
    V_Fr_Move = Target_V_Y - Target_V_X;   // 右前 = Vy - Vx
    V_Rl_Move = Target_V_Y - Target_V_X;   // 左后 = Vy - Vx
    V_Rr_Move = Target_V_Y + Target_V_X;   // 右后 = Vy + Vx
}

// ==========================================
// 函数名称：w_speed_to_encoder
// 函数功能：将目标角速度叠加到四轮速度，并转为编码器脉冲目标值
//           自旋运动学：V_FL -= W*K, V_FR += W*K
//                       V_RL -= W*K, V_RR += W*K
// ==========================================
void w_speed_to_encoder(float Target_W) {
    // 将角速度叠加到四轮 (麦克纳姆轮自旋运动学)
    float V_Fl = V_Fl_Move - Target_W * K_PARAM;
    float V_Fr = V_Fr_Move + Target_W * K_PARAM;
    float V_Rl = V_Rl_Move - Target_W * K_PARAM;
    float V_Rr = V_Rr_Move + Target_W * K_PARAM;

    // 轮速 → 20ms 内的编码器脉冲目标值
    Target_Encoder[0] = V_Rl * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[1] = V_Rr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[2] = V_Fr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[3] = V_Fl * PULSE_PER_METER * MAP_PERIOD_20MS;
}


// ==========================================
// ==========================================
// 函数名称：angle_diff
// 函数功能：计算两个 [0,360) 角度之间的最短距离
//           解决跨 0°/360° 边界时直接减法的错误
//           例如 angle_diff(350, 10) = -20 (非 340)
// 返回参数：最短角距离 ∈ [-180, 180]
// ==========================================
static float angle_diff(float target, float actual) {
    float diff = fmodf(target - actual, 360.0f);
    if (diff > 180.0f) diff -= 360.0f;
    else if (diff < -180.0f) diff += 360.0f;
    return diff;
}

// ==========================================
// 函数名称：lock_yaw_pid_update
// 函数功能：航向锁定 PID 控制器 (专用于维持当前角度，抵抗平移扰动)
//           与自旋大角度环 (self_rotation_pid_update) 物理场景不同：
//           锁角时底盘通常伴随平移运动，处于动摩擦状态，
//           需要的是连续微调刚度 + 积分消除机械不对称，
//           而非静摩擦死区穿透。
// 调用周期：每 20ms
// ==========================================
PID_t Angle_Pid = {
    .Kp = 4.5f,      // 提高基础刚度，快速响应直线运动中的偏航扰动
    .Ki = 0.08f,     // 引入小积分，专杀机械不平衡导致的稳态漂移
    .Kd = 0.0f,      // 必须为0，系统阻尼已由角速度内环提供
    .OutMax = 60.0f, // 锁角微调不需要过大的角速度上限
    .OutMin = -60.0f
};
float Angle_Test_Target = 0.0f;  // Mode 1 目标偏航角 (无线调参Ch0注入阶跃)
void lock_yaw_pid_update(void) {
    // 计算最短角距离 (解决 [0,360) 跨边界问题)
    float yaw_error = angle_diff(Lock_Yaw_Angle, IMU_Yaw_360);

    Angle_Pid.Target = 0.0f;
    Angle_Pid.Actual = -yaw_error;

    // 1. 积分分离 (Integral Separation)
    // 仅在误差较小（进入锁定区间）时开启积分，防止车体被外力猛烈撞击或推走时，
    // 积分器深度饱和，导致恢复期间出现长时间反向"画龙"。
    if (fabsf(yaw_error) < 8.0f) {
        // Mode 1 (角度环调试) 下保留无线调参下发的 Ki，否则使用预设常数
        if (Motor_Test_Mode != 1) {
            Angle_Pid.Ki = 0.08f;
        }
    } else {
        if (Motor_Test_Mode != 1) {
            Angle_Pid.Ki = 0.0f;
        }
        Angle_Pid.ErrorInt = 0.0f; // 误差过大时直接清空历史积分
    }

    // 2. 更新 PID 计算
    position_pid_update(&Angle_Pid);

    // 3. 积分项严格限幅 (Anti-Windup)
    // 限制积分项最多只能提供 15°/s 的补偿角速度，防止长时间累积导致失控
    float max_i_out = 15.0f;
    if (Angle_Pid.Ki > 0.0f) {
        if ((Angle_Pid.ErrorInt * Angle_Pid.Ki) > max_i_out) {
            Angle_Pid.ErrorInt = max_i_out / Angle_Pid.Ki;
        } else if ((Angle_Pid.ErrorInt * Angle_Pid.Ki) < -max_i_out) {
            Angle_Pid.ErrorInt = -max_i_out / Angle_Pid.Ki;
        }
    }

    // 4. 动态连续输出与静态微小死区
    // 移除了强行赋予 15°/s 的错误逻辑，让 PID 线性输出，保证平移时的平滑修正。
    // 仅当车体完全静止 (无平移指令)，且角度误差极小 (<0.3°) 时，才彻底切断输出，
    // 避免陀螺仪微小底噪引发静止状态下的电机嗡震。
    if (fabsf(Target_V_X) < 0.01f && fabsf(Target_V_Y) < 0.01f && fabsf(yaw_error) < 0.3f) {
        Angle_Pid.Out = 0.0f;
        Angle_Pid.ErrorInt = 0.0f;
    }
}

// ==========================================
// 函数名称：self_rotation_pid_update
// 函数功能：自旋 PID 控制器 (用于原地旋转)
//           达到目标角度后自动切回航向锁定模式
// ==========================================
PID_t Rotation_Pid = {
    .Kp = 50.0f,    // 略微提高 Kp，提高中远距离的收敛响应
    .Ki = 0.0f,
    .Kd = 0.0f,    // 🔴 必须为0：级联架构下，内环角速度的 P 就是外环角度的 D
    .OutMax = 420.0f,
    .OutMin = -420.0f
};

void self_rotation_pid_update(float Rotation_Angle) 
{
    // 1. 计算最短角距离 (解决 [0,360) 跨边界问题)
    float yaw_error = angle_diff(Rotation_Angle, IMU_Yaw_360);

    // 2. 容差判断：一旦撞入容差圈，瞬间切断并交由锁位环接管
    if(fabsf(yaw_error) < ROTATE_FINISH_ERR) {
        rotate_finish_flag = 1;                    // 标记旋转完成 (段间切换信号)
        Lock_Yaw_Angle = Rotation_Angle;           // 锁定当前角度
        angle_ring_mode = 0;                       // 退出角度环，切回锁定模式
        Rotation_Pid.Out = 0.0f;                   // 彻底清零外环输出残余
        return;
    }

    // 3. 基础 P 控制计算
    Rotation_Pid.Target = 0.0f;
    Rotation_Pid.Actual = -yaw_error;
    position_pid_update(&Rotation_Pid);

    // 4. 运动学优化：非线性根号限幅 (防过冲)
    // 逻辑对齐 move_position 中的 sqrtf(2*a*s)
    float max_dec_w = 900.0f; // 设定系统最大可靠角减速度为 800°/s^2 (可微调)
    float limit_w = sqrtf(2.0f * max_dec_w * fabsf(yaw_error));
    if (fabsf(Rotation_Pid.Out) > limit_w) {
        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? limit_w : -limit_w;
    }

    // 5. 死区强穿透：避开底层的 2~15°/s "嗡嗡" 极限环
    // 强制托底角速度，拒绝落入底层死区计算陷阱，直接越过摩擦力阻碍
    float min_w = 15.0f;
    if (fabsf(Rotation_Pid.Out) < min_w) {
        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? min_w : -min_w;
    }
}
// ==========================================
// 函数名称：encoder_to_speed
// 函数功能：将编码器脉冲转为全局速度并积分相对位移
//           利用麦克纳姆轮运动学分解出车身速度
//           🔴 变换点①: 车身速度→全局速度 (IMU航向角旋转, 积分全局位移)
//           车身系效率补偿 (ODOM_EFFICIENCY_X/Y 宏, X/Y 独立) 在旋转前完成
// 调用周期：每 20ms
// ==========================================
void encoder_to_speed(void) {
    // 1. 将四个轮子的脉冲转换为轮速 (m/s)
    float V_Rl = (Filtered_Encoder[0] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Rr = (Filtered_Encoder[1] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fr = (Filtered_Encoder[2] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fl = (Filtered_Encoder[3] / PULSE_PER_METER) / MAP_PERIOD_20MS;

    // 2. 麦克纳姆轮运动学 → 局部坐标系速度
    float Actual_Local_Vy = (V_Fl + V_Fr + V_Rl + V_Rr) / 4.0f;  // 局部 Y 速度
    float Actual_Local_Vx = (V_Fl - V_Fr - V_Rl + V_Rr) / 4.0f;  // 局部 X 速度

    // 3. 效率补偿 (ODOM_EFFICIENCY_X/Y 宏, X/Y 独立)
    Actual_Local_Vy *= ODOM_EFFICIENCY_Y;
    Actual_Local_Vx *= ODOM_EFFICIENCY_X;

    // 4. 局部→全局坐标系旋转 (CCW=正, M=[[cos,sin],[sin,-cos]])
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    Global_Vel_X =  Actual_Local_Vx * cosf(Yaw_Rad) + Actual_Local_Vy * sinf(Yaw_Rad);
    Global_Vel_Y =  Actual_Local_Vx * sinf(Yaw_Rad) - Actual_Local_Vy * cosf(Yaw_Rad);

    // 5. 积分相对位移
    Encoder_Pos_X += Global_Vel_X * CTRL_PERIOD_20MS;
    Encoder_Pos_Y += Global_Vel_Y * CTRL_PERIOD_20MS;
}


// =======================================================================
// 静态锁位PID（X/Y独立参数）— 正常保持用
// =======================================================================
PID_t Lock_Pos_X_Pid = {
    .Kp = 1.4f, .Ki = 0.00015f, .Kd = 0.004f,
    .OutMax = 1.0f, .OutMin = -1.0f
};
PID_t Lock_Pos_Y_Pid = {
    .Kp = 1.26f, .Ki = 0.000002f, .Kd = 0.008f,
    .OutMax = 0.8f, .OutMin = -0.8f
};

// 🔴 旋转时锁位PID — 大积分对抗转动摩擦导致的漂移
PID_t Lock_Pos_X_Rotate_Pid = {
    .Kp = 1.30f, .Ki = 0.01f, .Kd = 0.006f,
    .OutMax = 0.5f, .OutMin = -0.5f
};
PID_t Lock_Pos_Y_Rotate_Pid = {
    .Kp = 1.40f, .Ki = 0.012f, .Kd = 0.008f,
    .OutMax = 0.5f, .OutMin = -0.5f
};

void encoder_lock_position(void) {
    // ---- 1. 全局位置误差 (全局惯性系 → 编码器里程计为参考) ----
    float Err_X_Global = Encoder_Lock_Pos_X - Active_Pos_X;  // 全局X误差 (场地横向)
    float Err_Y_Global = Encoder_Lock_Pos_Y - Active_Pos_Y;  // 全局Y误差 (场地纵向)

    // ---- 2. 坐标旋转: 全局误差 → 车身系误差 (CCW=正, M=[[cos,sin],[sin,-cos]]) ----
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);
    float Err_X_Local = Err_X_Global * cos_y + Err_Y_Global * sin_y;  // 车身X误差 (横向)
    float Err_Y_Local = Err_X_Global * sin_y - Err_Y_Global * cos_y;  // 车身Y误差 (纵向)

    // 🔴 旋转时切换高积分PID, 对抗转动摩擦导致的稳态漂移
    PID_t *pid_x = (angle_ring_mode == 1) ? &Lock_Pos_X_Rotate_Pid : &Lock_Pos_X_Pid;
    PID_t *pid_y = (angle_ring_mode == 1) ? &Lock_Pos_Y_Rotate_Pid : &Lock_Pos_Y_Pid;

    float Out_V_X_Local = 0.0f, Out_V_Y_Local = 0.0f;

    // ---- 4. 车身Y轴 PID (纵向) — 死区+积分清零 ----
    if(fabsf(Err_Y_Local) < POSITION_TOLERANCE) {
        Out_V_Y_Local = 0.0f;
        pid_y->ErrorInt = 0.0f;
    } else {
        pid_y->Target = 0;
        pid_y->Actual = -Err_Y_Local;
        position_pid_update(pid_y);
        Out_V_Y_Local = pid_y->Out;
    }

    // ---- 5. 车身X轴 PID (横向) — 死区+积分清零 ----
    if(fabsf(Err_X_Local) < POSITION_TOLERANCE) {
        Out_V_X_Local = 0.0f;
        pid_x->ErrorInt = 0.0f;
    } else {
        pid_x->Target = 0;
        pid_x->Actual = -Err_X_Local;
        position_pid_update(pid_x);
        Out_V_X_Local = pid_x->Out;
    }

    // ---- 7. 车身速度直接输出 (Target_V_X/Y 语义为车身系, 下游 xy_speed_to_encoder 直接使用) ----
    Target_V_X = Out_V_X_Local;   // 车身X速度 (横移)
    Target_V_Y = Out_V_Y_Local;   // 车身Y速度 (纵移)

}


// =======================================================================
// 🔴🔴🔴 视觉投票矫正 — 路点完成后多帧投票确认 🔴🔴🔴
// =======================================================================

// ==========================================
// 函数名称：vision_vote_start
// 函数功能：启动视觉投票 — 发送 '&' 请求位置帧, 复位连续计数
// 调用时机：路点完成后 (action_state 2→5 或 4→5)
// ==========================================
static void vision_vote_start(void)
{
    // 发送 '&' 给摄像头, 启用位置接收
    vision_uart_enable_position_rx(1);

    // 复位连续帧计数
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

// ==========================================
// 函数名称：car_near_special_element
// 函数功能：检查车模当前格四邻域是否存在特殊元素
//           特殊元素 = 箱子 '$' / 目标 '.' / 炸弹 '*'
//           存在 → 该路点不适合投票 (摄像头正对物体)
// 返回: 1=四邻域有特殊元素, 0=无
// ==========================================
static uint8 car_near_special_element(void)
{
    uint8 row, col;
    map_meter_to_grid(Active_Pos_X, Active_Pos_Y, &row, &col);

    // 四邻域偏移: 上/下/左/右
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

// ==========================================
// 函数名称：vision_vote_task
// 函数功能：视觉投票轮询 (每 20ms 调用一次)
//           X/Y 独立: 连续 VISION_VOTE_STREAK_N 帧不变 → 该轴通过
//           双轴均通过后 → map_px_to_meter → 覆盖里程计基点
// 返回: 1=投票结束 (成功或超时), 0=进行中
// ==========================================
static uint8 vision_vote_task(void)
{
    if (!vision_vote_active) return 1;

    // ---- 超时保护 ----
    if (System_Run_Ms - vision_vote_start_ms > VISION_VOTE_TIMEOUT_MS) {
        vision_vote_active = 0;
        // 🔴 由旋转触发的强制投票失败 → 回传标志, 下一个有效路点再试
        if (vision_vote_is_forced) {
            vision_rotation_just_done = 1;
            vision_vote_is_forced = 0;
        }
        return 1;
    }

    // ---- 消费新鲜坐标 (必须在投票开始之后收到) ----
    if (vision_pos_ready && Vision_Last_Update_Time >= vision_vote_start_ms) {
        vision_pos_ready = 0;

        uint16 rx = Vision_Pos_X;
        uint16 ry = Vision_Pos_Y;

        // -- X轴: 连续不变计数 --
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

        // -- Y轴: 连续不变计数 --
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

    // ---- 双轴均通过 → 计算视觉误差, 存为待吸收 ----
    if (vision_vote_x_done && vision_vote_y_done) {
        float vis_x, vis_y;
        map_px_to_meter(vision_voted_x, vision_voted_y, &vis_x, &vis_y);

        vision_corr_x = vis_x - Active_Pos_X;
        vision_corr_y = vis_y - Active_Pos_Y;
        vision_corr_pending = 1;   // 延后到下一段静态锁轴时吸收

        vision_snapshot_cooldown = VISION_COOLDOWN_MAX;
        vision_snapshot_count++;
        vision_vote_active = 0;
        vision_vote_is_forced = 0;
        beep_count = 1;
        return 1;
    }

    return 0;
}

// ==========================================
// 函数名称：vision_absorb_task
// 函数功能：每20ms注入一小部分视觉误差到里程计基点
//           不硬覆盖 Segment_Start/Active_Pos, 不碰 Encoder_Pos
//           静态锁位 PID 继续锁当前路点目标, 车被缓慢拉回
// 返回: 1=吸收完成 (残余<2mm 或超时), 0=进行中
// ==========================================
static uint8 vision_absorb_task(void)
{
    if (!vision_absorb_active) return 1;

    // 超时保护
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


// =======================================================================
// 动态位置控制（坐标点到点移动，带轨迹规划）
// 🔴 独立轴到位状态机: X/Y 各自动态追踪→静态锁轴→连续确认→到位锁存
//    只有 X/Y 均到位锁存后才 move_finish_flag = 1
// =======================================================================
void move_position(void)
{
    // ---- 🔴 变换②: 全局位置误差 → 车身系误差 (PID 输入) ----
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);

    // ---- 单轴移动距离 → 查表取参数 (车身系, 0.2m步距离散) ----
    float seg_dx = Target_Pos_X - Segment_Start_X;
    float seg_dy = Target_Pos_Y - Segment_Start_Y;
    float body_dx = seg_dx * cos_y + seg_dy * sin_y;  // 车身X移动距离
    float body_dy = seg_dx * sin_y - seg_dy * cos_y;  // 车身Y移动距离
    uint8 steps_x = (uint8)(fabsf(body_dx) / 0.2f + 0.5f); if (steps_x > 5) steps_x = 5;
    uint8 steps_y = (uint8)(fabsf(body_dy) / 0.2f + 0.5f); if (steps_y > 5) steps_y = 5;
    Grid_Step_Param_t *px = &Step_Param_X[steps_x];
    Grid_Step_Param_t *py = &Step_Param_Y[steps_y];

    // 前馈预测补偿 (全局系)
    float Sim_Pos_X = Active_Pos_X + Global_Vel_X * px->predict_dt;
    float Sim_Pos_Y = Active_Pos_Y + Global_Vel_Y * py->predict_dt;

    float Err_X_Global = Target_Pos_X - Sim_Pos_X;
    float Err_Y_Global = Target_Pos_Y - Sim_Pos_Y;
    float Real_Err_X_Global = Target_Pos_X - Active_Pos_X;
    float Real_Err_Y_Global = Target_Pos_Y - Active_Pos_Y;

    // 全局误差 → 车身误差 (CCW=正, M=[[cos,sin],[sin,-cos]])
    float Err_X = Err_X_Global * cos_y + Err_Y_Global * sin_y;  // 车身X误差 (横向)
    float Err_Y = Err_X_Global * sin_y - Err_Y_Global * cos_y;  // 车身Y误差 (纵向)
    float Real_Err_X = Real_Err_X_Global * cos_y + Real_Err_Y_Global * sin_y;
    float Real_Err_Y = Real_Err_X_Global * sin_y - Real_Err_Y_Global * cos_y;

    // ---- 加速度/减速度限幅 (车身系, 查表, 非对称加减速) ----
    float Max_Acc_Dv_X = px->max_acc * CTRL_PERIOD_20MS;
    float Max_Dec_Dv_X = px->max_dec * CTRL_PERIOD_20MS;
    float Max_Acc_Dv_Y = py->max_acc * CTRL_PERIOD_20MS;
    float Max_Dec_Dv_Y = py->max_dec * CTRL_PERIOD_20MS;

    // 保存本周期初速度 (交叉耦合补偿用)
    float Target_V_X_Prev = Target_V_X;

    // ================== X轴: 独立到位状态机 ==================
    float Cmd_V_X = 0.0f;

    if (!axis_x_lock_mode) {
        // ---- X轴动态追踪 (启停+方向用真实误差, 速度参考可用预测误差但加下限) ----
        float Abs_Real_Err_X = fabsf(Real_Err_X);
        if (Abs_Real_Err_X > AXIS_LOCK_TOLERANCE) {
            float Abs_Ctrl_Err_X = fabsf(Err_X);
            // 🔴 防止预测误差过小导致速度提前归零
            if (Abs_Ctrl_Err_X < GRID_TOLERANCE) {
                Abs_Ctrl_Err_X = GRID_TOLERANCE;
            }
            float P_Vel = px->near_kp * Abs_Ctrl_Err_X;
            float Sqrt_Vel = sqrtf(2.0f * px->max_dec * Abs_Real_Err_X);
            Cmd_V_X = (P_Vel < Sqrt_Vel) ? P_Vel : Sqrt_Vel;
            if (Cmd_V_X > px->max_vel) Cmd_V_X = px->max_vel;
            // 🔴 方向用真实误差
            if (Real_Err_X < 0.0f) Cmd_V_X = -Cmd_V_X;
        }
        if (Max_Acc_Dv_X <= 0.0f && Max_Dec_Dv_X <= 0.0f) {
            Target_V_X = Cmd_V_X;
        } else if (Cmd_V_X > Target_V_X) {
            if (Max_Acc_Dv_X <= 0.0f)                           Target_V_X = Cmd_V_X;
            else if (Cmd_V_X - Target_V_X > Max_Acc_Dv_X)        Target_V_X += Max_Acc_Dv_X;
            else                                                  Target_V_X = Cmd_V_X;
        } else if (Cmd_V_X < Target_V_X) {
            if (Max_Dec_Dv_X <= 0.0f)                           Target_V_X = Cmd_V_X;
            else if (Target_V_X - Cmd_V_X > Max_Dec_Dv_X)        Target_V_X -= Max_Dec_Dv_X;
            else                                                  Target_V_X = Cmd_V_X;
        } else {
            Target_V_X = Cmd_V_X;
        }

        // ---- X轴: 动态→静态锁轴判定 ----
        if (fabsf(Real_Err_X) <= AXIS_LOCK_TOLERANCE) {
            axis_x_lock_mode = 1;
            axis_x_arrive_count = 0;
            axis_x_lock_dir = (Target_V_X > 0.0f) ? 1 : ((Target_V_X < 0.0f) ? -1 : 0);
            axis_x_lock_err_sign = (Real_Err_X > 0.0f) ? 1 : -1;
            Lock_Pos_X_Pid.ErrorInt = 0.0f;  // 进入捕获前清I
            Encoder_Lock_Pos_X = Target_Pos_X;
            if (axis_y_lock_mode) {
                axis_x_arrive_count = 1;
            }
        }
    } else {
        // ---- X轴静态捕获模式 (P + 小限幅I 快速拉近) ----
        if (!axis_x_arrived) {
            int8 curr_sign = (Real_Err_X > 0.0f) ? 1 : -1;

            if (fabsf(Real_Err_X) <= POSITION_TOLERANCE) {
                // 🔴 误差极小 → 连续确认后到位
                if (++axis_x_arrive_count >= AXIS_ARRIVE_CONFIRM_COUNT) {
                    axis_x_arrived = 1;
                    Lock_Pos_X_Pid.ErrorInt = 0.0f;
                    Lock_Pos_X_Pid.Out = 0.0f;
                    Target_V_X = 0.0f;
                }
            } else if (curr_sign != axis_x_lock_err_sign) {
                // 🔴 误差反向 → 清I, 停速, 翻转方向, 重新计数 (不过早判到位)
                Lock_Pos_X_Pid.ErrorInt = 0.0f;
                Lock_Pos_X_Pid.Out = 0.0f;
                Target_V_X = 0.0f;
                axis_x_arrive_count = 0;
                axis_x_lock_err_sign = curr_sign;
            } else {
                // 🔴 同向 → 捕获PID拉近
                axis_x_arrive_count = 0;
                float old_ki = Lock_Pos_X_Pid.Ki;
                Lock_Pos_X_Pid.Ki = X_STATIC_CAPTURE_KI;
                Lock_Pos_X_Pid.Target = 0.0f;
                Lock_Pos_X_Pid.Actual = -Real_Err_X;
                position_pid_update(&Lock_Pos_X_Pid);
                Lock_Pos_X_Pid.Ki = old_ki;  // 🔴 恢复, 不污染后续

                if (Lock_Pos_X_Pid.ErrorInt > X_STATIC_I_LIMIT)
                    Lock_Pos_X_Pid.ErrorInt = X_STATIC_I_LIMIT;
                if (Lock_Pos_X_Pid.ErrorInt < -X_STATIC_I_LIMIT)
                    Lock_Pos_X_Pid.ErrorInt = -X_STATIC_I_LIMIT;

                Target_V_X = Lock_Pos_X_Pid.Out;
                if (Target_V_X > X_STATIC_MAX_V)  Target_V_X = X_STATIC_MAX_V;
                if (Target_V_X < -X_STATIC_MAX_V) Target_V_X = -X_STATIC_MAX_V;
            }
        } else {
            // 🔴 已到位: 继续正常PID保持
            Lock_Pos_X_Pid.Target = 0;
            Lock_Pos_X_Pid.Actual = -Real_Err_X;
            position_pid_update(&Lock_Pos_X_Pid);
            Target_V_X = Lock_Pos_X_Pid.Out;
        }
    }

    // ================== Y轴: 独立到位状态机 ==================
    float Cmd_V_Y = 0.0f;

    if (!axis_y_lock_mode) {
        // ---- Y轴动态追踪 (启停+方向用真实误差, 速度参考可用预测误差但加下限) ----
        float Abs_Real_Err_Y = fabsf(Real_Err_Y);
        if (Abs_Real_Err_Y > AXIS_LOCK_TOLERANCE) {
            float Abs_Ctrl_Err_Y = fabsf(Err_Y);
            // 🔴 防止预测误差过小导致速度提前归零
            if (Abs_Ctrl_Err_Y < GRID_TOLERANCE) {
                Abs_Ctrl_Err_Y = GRID_TOLERANCE;
            }
            float P_Vel = py->near_kp * Abs_Ctrl_Err_Y;
            float Sqrt_Vel = sqrtf(2.0f * py->max_dec * Abs_Real_Err_Y);
            Cmd_V_Y = (P_Vel < Sqrt_Vel) ? P_Vel : Sqrt_Vel;
            if (Cmd_V_Y > py->max_vel) Cmd_V_Y = py->max_vel;
            // 🔴 方向用真实误差
            if (Real_Err_Y < 0.0f) Cmd_V_Y = -Cmd_V_Y;
        }
        if (Max_Acc_Dv_Y <= 0.0f && Max_Dec_Dv_Y <= 0.0f) {
            Target_V_Y = Cmd_V_Y;
        } else if (Cmd_V_Y > Target_V_Y) {
            if (Max_Acc_Dv_Y <= 0.0f)                           Target_V_Y = Cmd_V_Y;
            else if (Cmd_V_Y - Target_V_Y > Max_Acc_Dv_Y)        Target_V_Y += Max_Acc_Dv_Y;
            else                                                  Target_V_Y = Cmd_V_Y;
        } else if (Cmd_V_Y < Target_V_Y) {
            if (Max_Dec_Dv_Y <= 0.0f)                           Target_V_Y = Cmd_V_Y;
            else if (Target_V_Y - Cmd_V_Y > Max_Dec_Dv_Y)        Target_V_Y -= Max_Dec_Dv_Y;
            else                                                  Target_V_Y = Cmd_V_Y;
        } else {
            Target_V_Y = Cmd_V_Y;
        }

        // ---- Y轴: 动态→静态锁轴判定 (实际误差首次进容差) ----
        if (fabsf(Real_Err_Y) <= AXIS_LOCK_TOLERANCE) {
            axis_y_lock_mode = 1;
            axis_y_arrive_count = 0;
            axis_y_lock_dir = (Target_V_Y > 0.0f) ? 1 : ((Target_V_Y < 0.0f) ? -1 : 0);
            axis_y_lock_err_sign = (Real_Err_Y > 0.0f) ? 1 : -1;
            Lock_Pos_Y_Pid.ErrorInt = 0.0f;  // 进入捕获前清I
            Encoder_Lock_Pos_Y = Target_Pos_Y;
            if (axis_x_lock_mode) {
                axis_y_arrive_count = 1;
            }
        }
    } else {
        // ---- Y轴静态捕获模式 (P + 小限幅I 快速拉近) ----
        if (!axis_y_arrived) {
            int8 curr_sign = (Real_Err_Y > 0.0f) ? 1 : -1;

            if (fabsf(Real_Err_Y) <= POSITION_TOLERANCE) {
                // 🔴 误差极小 → 连续确认后到位
                if (++axis_y_arrive_count >= AXIS_ARRIVE_CONFIRM_COUNT) {
                    axis_y_arrived = 1;
                    Lock_Pos_Y_Pid.ErrorInt = 0.0f;
                    Lock_Pos_Y_Pid.Out = 0.0f;
                    Target_V_Y = 0.0f;
                }
            } else if (curr_sign != axis_y_lock_err_sign) {
                // 🔴 误差反向 → 清I, 停速, 翻转方向, 重新计数 (不过早判到位)
                Lock_Pos_Y_Pid.ErrorInt = 0.0f;
                Lock_Pos_Y_Pid.Out = 0.0f;
                Target_V_Y = 0.0f;
                axis_y_arrive_count = 0;
                axis_y_lock_err_sign = curr_sign;
            } else {
                // 🔴 同向 → 捕获PID拉近
                axis_y_arrive_count = 0;
                float old_ki = Lock_Pos_Y_Pid.Ki;
                Lock_Pos_Y_Pid.Ki = Y_STATIC_CAPTURE_KI;
                Lock_Pos_Y_Pid.Target = 0.0f;
                Lock_Pos_Y_Pid.Actual = -Real_Err_Y;
                position_pid_update(&Lock_Pos_Y_Pid);
                Lock_Pos_Y_Pid.Ki = old_ki;  // 🔴 恢复, 不污染后续

                if (Lock_Pos_Y_Pid.ErrorInt > Y_STATIC_I_LIMIT)
                    Lock_Pos_Y_Pid.ErrorInt = Y_STATIC_I_LIMIT;
                if (Lock_Pos_Y_Pid.ErrorInt < -Y_STATIC_I_LIMIT)
                    Lock_Pos_Y_Pid.ErrorInt = -Y_STATIC_I_LIMIT;

                Target_V_Y = Lock_Pos_Y_Pid.Out;
                if (Target_V_Y > Y_STATIC_MAX_V)  Target_V_Y = Y_STATIC_MAX_V;
                if (Target_V_Y < -Y_STATIC_MAX_V) Target_V_Y = -Y_STATIC_MAX_V;
            }
        } else {
            // 🔴 已到位: 继续正常PID保持
            Lock_Pos_Y_Pid.Target = 0;
            Lock_Pos_Y_Pid.Actual = -Real_Err_Y;
            position_pid_update(&Lock_Pos_Y_Pid);
            Target_V_Y = Lock_Pos_Y_Pid.Out;
        }
    }

    // ---- 🔴 交叉耦合补偿: 仅在双轴均动态时启用 ----
    // Y 已静态锁轴时再注入 X→Y 补偿 → 破坏异步解耦, 故双动态前提
    if (axis_x_lock_mode == 0 && axis_y_lock_mode == 0) {
        // 横移启动交叉耦合补偿 (Vx+→寄生Vy-, Vx-→寄生Vy+)
        // 补偿=反向抵消寄生漂移, 不撤回(撤回=倒回抵消量→净漂移不变)
        // 三条件注入: ①纯X移动 ②有轮子滞后 ③加速段(accel与Tv同向); 超时0.8s停补
        static uint32 comp_start_ms = 0;
        static uint8  comp_active   = 0;

        float accel_x = Target_V_X - Target_V_X_Prev;

        uint8 any_lag = 0;
        for (uint8 i = 0; i < 4; i++) {
            if (fabsf(Target_Encoder[i]) > 0.0f &&
                fabsf(Target_Encoder[i] - Filtered_Encoder[i]) > SPEED_ERR_THRESHOLD) {
                any_lag = 1; break;
            }
        }
        uint8 is_accel  = (accel_x * Target_V_X > 0.0f);
        uint8 should_comp = (fabsf(Cmd_V_Y) < 0.001f) && any_lag && is_accel;

        if (should_comp) {
            if (!comp_active) {
                comp_active = 1;
                comp_start_ms = System_Run_Ms;
            }
            if (System_Run_Ms - comp_start_ms < 800) {
                Target_V_Y += Cross_Coupling_Gain * Cmd_V_X;
            }
        } else {
            comp_active = 0;
        }
    }

    // ---- 🔴 延后吸收: 下一段双轴锁轴后启动视觉误差软吸收 ----
    if (vision_corr_pending
        && !vision_absorb_active
        && !vision_absorb_started_this_segment
        && axis_x_lock_mode
        && axis_y_lock_mode) {

        vision_corr_pending = 0;
        vision_absorb_active = 1;
        vision_absorb_started_this_segment = 1;
        vision_absorb_start_ms = System_Run_Ms;
    }

    // ================== 整体到位判定 (双轴均到位锁存) ==================
    if (axis_x_arrived && axis_y_arrived) {
        // 🔴 清双轴PID残余, 避免 xy_speed_to_encoder 吃到残余 Target_V
        Lock_Pos_X_Pid.ErrorInt = 0.0f;
        Lock_Pos_Y_Pid.ErrorInt = 0.0f;
        Lock_Pos_X_Pid.Out = 0.0f;
        Lock_Pos_Y_Pid.Out = 0.0f;
        Target_V_X = 0.0f;
        Target_V_Y = 0.0f;

        position_ring_mode = 0;          // 切回静态锁位 (encoder_lock_position 接管)
        Encoder_Lock_Pos_X = Target_Pos_X;
        Encoder_Lock_Pos_Y = Target_Pos_Y;
        move_finish_flag = 1;
    }
}
// ==========================================
// 函数名称：encoder_update_active_position
// 函数功能：将编码器里程计积分结果同步到 Active_Pos
//           🔴 纯编码器模式核心 — Active_Pos 的唯一数据来源
//           Active_Pos = Segment_Start + Encoder_Pos
//           每次 move_to_position() 重置 Segment_Start 和 Encoder_Pos
//           编码器漂移无外部校正，全程开环积分
// 调用周期：每 20ms (位置环之前)
// ==========================================
void encoder_update_active_position(void) {
    Active_Pos_X = Segment_Start_X + Encoder_Pos_X;
    Active_Pos_Y = Segment_Start_Y + Encoder_Pos_Y;
}

// ==========================================
// 函数名称：move_to_position
// 函数功能：启动向目标坐标的平移运动
//           重置里程计段起点，设置目标，进入位置环
// ==========================================
void move_to_position(float x, float y) {
    Segment_Start_X = Active_Pos_X;
    Segment_Start_Y = Active_Pos_Y;
    Encoder_Pos_X = 0.0f;                // 编码器位置清零
    Encoder_Pos_Y = 0.0f;
    Target_Pos_X = x;
    Target_Pos_Y = y;
    Encoder_Lock_Pos_X = x;              // 编码器锁位目标同步
    Encoder_Lock_Pos_Y = y;

    // 🔴 独立轴到位状态机复位 (每新路点重新开始)
    axis_x_lock_mode = 0;
    axis_y_lock_mode = 0;
    axis_x_arrived = 0;
    axis_y_arrived = 0;
    vision_absorb_started_this_segment = 0;  // 本段可吸收一次
    axis_x_arrive_count = 0;
    axis_y_arrive_count = 0;

    move_finish_flag = 0;                // 清零平移完成标志 → 新段开始
    position_ring_mode = 1;              // 进入动态移动模式
}

// ==========================================
// 函数名称：rotate_to_angle
// 函数功能：启动原地旋转到目标角度
//           清零 rotate_finish_flag 表示新旋转开始
// ==========================================
void rotate_to_angle(float angle) {
    Rotation_Angle = angle;
    rotate_finish_flag = 0;              // 清零段间切换信号 → 新旋转开始
    angle_ring_mode = 1;                 // 进入角度环 (旋转模式)

    // 🔴 复位旋转锁位PID积分 (避免上一段残留积分造成位置跳变)
    Lock_Pos_X_Rotate_Pid.ErrorInt = 0.0f;
    Lock_Pos_Y_Rotate_Pid.ErrorInt = 0.0f;
}

// ==========================================
// 函数名称：car_pose_init
// 函数功能：初始化小车全局位姿 (位置 + 偏航角)
//           纯编码器模式: 设置段起点=当前位置, 清零相对位移
//           Active_Pos 将完全由编码器里程计推导 (无视觉校正)
// 调用时机：发车前调用一次 (按键或上位机触发)
// ==========================================
void car_pose_init(float init_x_meter, float init_y_meter, float init_yaw_deg) {
    // ---- 全局位置初始化 ----
    Segment_Start_X = init_x_meter;
    Segment_Start_Y = init_y_meter;
    Active_Pos_X = init_x_meter;
    Active_Pos_Y = init_y_meter;
    Encoder_Pos_X = 0.0f;
    Encoder_Pos_Y = 0.0f;

    // ---- 目标位置同步 (初始无目标, 等于当前位置) ----
    Target_Pos_X = init_x_meter;
    Target_Pos_Y = init_y_meter;
    Encoder_Lock_Pos_X = init_x_meter;
    Encoder_Lock_Pos_Y = init_y_meter;

    // ---- 航向角初始化 ----
    // IMU_Yaw_360 在 imu_update() 中由 IMU_Yaw_Total 包装到 [0,360) 得到
    // 必须同时初始化累加器 IMU_Yaw_Total, 否则下一个 5ms 会被覆盖
    IMU_Yaw_Total = init_yaw_deg;        // 无界累加器初始化
    IMU_Yaw_360  = init_yaw_deg;         // 包装航向角 [0, 360)
    Lock_Yaw_Angle = init_yaw_deg;

    // ---- 状态复位 ----
    position_ring_mode = 0;
    angle_ring_mode = 0;
    move_finish_flag = 1;
    rotate_finish_flag = 1;
    Target_V_X = 0.0f;
    Target_V_Y = 0.0f;
}
// ==========================================
// 函数名称：waypoint_clear
// 函数功能：清空路点列表 (手动测试用)
// ==========================================
void waypoint_clear(void) {
    Global_Nav_Path.count = 0;
    Nav_Curr_Waypoint = 0;
}

// ==========================================
// 函数名称：waypoint_add
// 函数功能：手动添加一个路点 (测试用)
//           target_yaw = -1 表示跳过旋转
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
// 函数名称：move_state_machine
// 函数功能：导航路点执行状态机 (平移→旋转→下一路点)
//           无视觉定位, 纯编码器里程计驱动
//           case 0: 空闲等待
//           case 1: 取路点并启动移动
//           case 2: 等待平移完成
//           case 3: 启动旋转 (target_yaw >= 0 时)
//           case 4: 等待旋转完成 → 下一路点
// 调用周期：每 20ms (system_1ms_interrupt_scheduler 末尾)
// ==========================================
void execute_global_path(void)
{
    if (Global_Nav_Path.count > 0)
    {
        Nav_Curr_Waypoint = 0;
        action_state = 1;
    }
}

// ==========================================
// 函数名称：car_control_main_task
// 函数功能：任务流程状态机 (主循环中调用, 非中断上下文)
//           🔴🔴🔴 重构 2026-06-10:
//           IDLE → PREPARE_START → EXEC_START_MOVE → WAIT_MAP
//           → PLAN_SCOUT → EXEC_SCOUT → PLAN_PUSH → EXEC_PUSH
//           → RETURN_HOME → EXEC_RETURN_HOME → FINISHED
//           起步段 (PREPARE_START→EXEC_START_MOVE) 仅编码器闭环, 到点后再请求地图
//           返航段 (RETURN_HOME→EXEC_RETURN_HOME) 无视障碍自由返航
// 调用周期：主循环 while(1) 每次循环调用
// ==========================================
void car_control_main_task(void)
{
    // ---- Run=0 时复位到 IDLE (保留 debug 现场) ----
    if (!Run)
    {
        if (car_flow_state != CAR_FLOW_IDLE)
        {
            car_flow_state = CAR_FLOW_IDLE;
            // 🔴 保留所有 debug 信息 (car_error_code / scout_item_count /
            //      scout_current_idx / scout_active / scout_wait_scan)
            //      — 诊断面板需要查看错误现场
            //      发车 KEY4 后由 PREPARE_START 统一清零
        }
        return;
    }

    // ---- Run=1 时按状态机推进 ----
    switch (car_flow_state)
    {
        // ========================================
        // 🔴 IDLE → PREPARE_START (不再直接请求地图)
        // ========================================
        case CAR_FLOW_IDLE:
            car_flow_state = CAR_FLOW_PREPARE_START;
            car_error_code = CAR_ERROR_NONE;
            break;

        // ========================================
        // 🔴 阶段0: 初始化位姿 + 规划起步段
        // ========================================
        case CAR_FLOW_PREPARE_START:
        {
            // ---- 清空 debug/侦察信息 (fresh start) ----
            car_error_code = CAR_ERROR_NONE;
            scout_active = 0;
            scout_wait_scan = 0;
            scout_current_idx = 0;
            scout_item_count = 0;
            scout_scan_timeout = 0;
            scout_uart4_voted_raw = 0xFF;
            vision_snapshot_count = 0;
            vision_snapshot_cooldown = 0;

            // ---- 初始化位姿 ----
            car_pose_init(Car_Start_X, Car_Start_Y, Car_Start_Yaw);

            // ---- 规划起步段: 编码器执行, 到位后再请求地图 ----
            waypoint_clear();
            waypoint_add(0.5f, 1.3f, 270.0f);
            execute_global_path();

            car_flow_state = CAR_FLOW_EXEC_START_MOVE;
            break;
        }

        // ========================================
        // 🔴 阶段0b: 执行起步段 (不做视觉快照)
        // ========================================
        case CAR_FLOW_EXEC_START_MOVE:
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count && action_state == 0)
            {
                // 起步段完成 → 请求地图
                car_flow_state = CAR_FLOW_WAIT_MAP;
                vision_uart_request_map();          // 发送 '%' 给摄像头
            }
            break;

        // ========================================
        // 🔴 阶段1: 等待地图
        // ========================================
        case CAR_FLOW_WAIT_MAP:
            // 检查地图是否接收完成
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
            // map_request_poll_task() 在主循环中并行轮询重试
            break;

        // ========================================
        // 🔴 阶段2: 规划侦察路径
        // ========================================
        case CAR_FLOW_PLAN_SCOUT:
        {
            if (plan_scout_path(grid_map, scout_items, &scout_item_count))
            {
                car_flow_state = CAR_FLOW_EXEC_SCOUT;
                // 初始化侦察执行状态
                scout_active = 1;
                scout_current_idx = 0;
                scout_wait_scan = 0;
                execute_global_path();          // 启动侦察路点执行
            }
            else
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_PLAN_FAILED;
                Run = 0;
            }
            break;
        }

        // ========================================
        // 🔴 阶段3: 执行侦察 (移动+旋转+UART4识别)
        // move_state_machine + scout_scan_poll 在 PIT 中断中驱动
        // 主循环仅检测侦察是否全部完成
        // ========================================
        case CAR_FLOW_EXEC_SCOUT:
            if (scout_current_idx >= scout_item_count
                && Nav_Curr_Waypoint >= Global_Nav_Path.count
                && action_state == 0)
            {
                // 侦察完成 → 根据是否有图案走不同分支
                beep_count = 1;               // 🔴 侦察完成提示
                scout_active = 0;
                scout_wait_scan = 0;

                car_flow_state = CAR_FLOW_PLAN_PUSH;
            }
            break;

        // ========================================
        // 🔴 阶段4: 根据侦察结果规划推箱子路径
        // ========================================
        case CAR_FLOW_PLAN_PUSH:
        {
            if (push_box_plan_from_scout(grid_map, scout_items, scout_item_count))
            {
                car_flow_state = CAR_FLOW_EXEC_PUSH;
                execute_global_path();          // 启动推箱子路点执行
            }
            else
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_PLAN_FAILED;
                Run = 0;
            }
            break;
        }

        // ========================================
        // 🔴 阶段5: 执行推箱子
        // ========================================
        case CAR_FLOW_EXEC_PUSH:
            // 检测所有路点是否执行完毕
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count
                && action_state == 0)
            {
                // 🔴 推箱子完成 → 返航 (不再直接 FINISHED)
                car_flow_state = CAR_FLOW_RETURN_HOME;
            }
            break;

        // ========================================
        // 🔴 阶段6: 规划返航 (无视障碍自由返航)
        // ========================================
        case CAR_FLOW_RETURN_HOME:
            waypoint_clear();
            waypoint_add(Car_Start_X, Car_Start_Y, Car_Start_Yaw);     // 直线返回起点
            execute_global_path();
            car_flow_state = CAR_FLOW_EXEC_RETURN_HOME;
            break;

        // ========================================
        // 🔴 阶段7: 执行返航
        // ========================================
        case CAR_FLOW_EXEC_RETURN_HOME:
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count && action_state == 0)
            {
                car_flow_state = CAR_FLOW_FINISHED;
                Run = 0;
            }
            break;

        case CAR_FLOW_FINISHED:
        case CAR_FLOW_ERROR:
            // 停留在此状态, 等待 Run=0 后回到 IDLE (函数开头处理)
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
        action_state = 0;   // 未运行 → 强制空闲
        return;
    }

    // 🔴 侦察等待状态: 不推进 action_state, 由 scout_scan_poll 接管
    if (scout_wait_scan) return;

    switch (action_state)
    {
        case 0: // IDLE — 等待启动
            break;

        case 1: // START_MOVE — 取路点并发起平移
            if (Nav_Curr_Waypoint < Global_Nav_Path.count) {
                Waypoint_t *wp = &Global_Nav_Path.points[Nav_Curr_Waypoint];
                move_to_position(wp->target_x, wp->target_y);

                // 🔴 侦察模式: 到达旋转路点时预清除 UART4 数据
                if (scout_active && wp->target_yaw >= 0.0f) {
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                }
                action_state = 2; // 进入移动等待
            } else {
                action_state = 0; // 路点耗尽 → 空闲
            }
            break;

        case 2: // WAIT_MOVE — 等平移完成
            if (move_finish_flag)
            {
                // 检查是否需要旋转
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                if (yaw >= 0.0f && fabsf(angle_diff(yaw, IMU_Yaw_360)) > ANGLE_TOLERANCE)
                {
                    action_state = 3; // 进入旋转
                }
                else
                {
                    // 🔴 侦察模式: 旋转被跳过时仍需等待 UART4 识别
                    if (scout_active && yaw >= 0.0f) {
                        scout_uart4_vote_reset();       // 🔴 清空投票容器
                        uart4_received_number = 0xFF;
                        scout_scan_timeout = 0;
                        scout_wait_scan = 1;
                        // 不推进 action_state — scout_scan_poll 在识别后推进
                    } else {
                        // === 路点完全完成 (平移完成 + 无需旋转) ===

                        // 🔴 四邻域有特殊元素 ($ . *) → 无效路点, 不投票, 不消费标志
                        if (car_near_special_element()) {
                            Nav_Curr_Waypoint++;
                            action_state = 1;
                        } else if (vision_rotation_just_done) {
                            // 🔴 上一个路点是旋转 → 强制视觉重定位 (跳过冷却)
                            vision_rotation_just_done = 0;
                            vision_vote_is_forced = 1;   // 标记: 失败需回传标志
                            if (car_flow_state != CAR_FLOW_EXEC_START_MOVE
                                && Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                                vision_vote_start();
                                action_state = 5;
                            } else {
                                vision_vote_is_forced = 0; // 条件不满足, 不回传
                                Nav_Curr_Waypoint++;
                                action_state = 1;
                            }
                        } else if (vision_snapshot_cooldown > 0) {
                            vision_snapshot_cooldown--;
                            Nav_Curr_Waypoint++;
                            action_state = 1; // 下一路点
                        } else if (car_flow_state != CAR_FLOW_EXEC_START_MOVE
                                   && Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                            // 🔴 启动视觉投票, 不立即推进路点
                            vision_vote_start();
                            action_state = 5; // 进入视觉投票等待
                        } else {
                            Nav_Curr_Waypoint++;
                            action_state = 1; // 下一路点 (无视觉)
                        }
                    }
                }
            }
            break;

        case 3: // START_ROTATE — 发起旋转
            {
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                rotate_to_angle(yaw);

                // 🔴 侦察模式: 旋转开始时清除 UART4 旧数据 (车头正对目标后接收新数据)
                if (scout_active) {
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                }
                action_state = 4;
            }
            break;

        case 4: // WAIT_ROTATE — 等旋转完成
            if (rotate_finish_flag)
            {
                // 🔴 侦察模式: 旋转完成后等待 UART4 识别
                if (scout_active) {
                    scout_uart4_vote_reset();       // 🔴 清空投票容器 (只统计正对目标后的数据)
                    uart4_received_number = 0xFF;
                    scout_scan_timeout = 0;
                    scout_wait_scan = 1;
                    // 不推进 action_state — scout_scan_poll 在识别后推进
                } else {
                    // === 路点完全完成 (平移+旋转) ===
                    // 🔴 旋转路点面对侦察目标, 一律不投票
                    //    仅标记: 下一个有效路点强制视觉重定位
                    vision_rotation_just_done = 1;
                    Nav_Curr_Waypoint++;
                    action_state = 1;
                }
            }
            break;

        case 5: // WAIT_VISION_VOTE — 等待视觉投票确认
            if (vision_vote_task()) {
                Nav_Curr_Waypoint++;
                action_state = 1; // 投票结束 → 下一路点 (误差已存为 pending)
            }
            break;

        default:
            action_state = 0;
            break;
    }
}

// ==========================================
// 函数名称：system_1ms_interrupt_scheduler
// 函数功能：1ms 中断调度器 (放在 PIT 定时中断中)
//           5ms 时隙：IMU、编码器、里程计积分、角速度内环、电机控制
//           20ms 时隙：Active_Pos更新→位置外环→轮速分解→航向锁定
//           通过时隙分配实现多任务分频调度
// ==========================================
void system_1ms_interrupt_scheduler(void)
{
    // ==========================================
    // 5ms 任务：高频实时闭环
    // ==========================================
    if (System_Run_Ms % 5 == 0)
    {
        imu_update();                          // IMU 姿态更新 (200Hz)
        encoder_get();                         // 编码器数据采集

        // Run=0 → 停机
        if (!Run)
        {
            Target_W = 0.0f;
            V_Fl_Move = 0.0f; V_Fr_Move = 0.0f; V_Rl_Move = 0.0f; V_Rr_Move = 0.0f;
            for (uint8 i = 0; i < 4; i++) { Target_Encoder[i] = 0.0f; }
            motor_control();
            return;
        }

        // 角速度内环：Mode 1(旋转角度环调试) 走 Rotation_Pid 路径
        if (Motor_Test_Mode == 1) {
            Target_W = gyro_control(Rotation_Pid.Out) * (3.14159265f / 180.0f);
        } else if (angle_ring_mode == 0) {
            Target_W = gyro_control(Angle_Pid.Out) * (3.14159265f / 180.0f);
        } else {
            Target_W = gyro_control(Rotation_Pid.Out) * (3.14159265f / 180.0f);
        }

        w_speed_to_encoder(Target_W);          // 角速度 → 四轮编码器目标
        motor_control();                       // 电机控制输出
    }

    // ==========================================
    // 20ms 任务：低频外环控制
    // ==========================================
    if (System_Run_Ms % 20 == 2)
    {
		if (!Run)
        {
            return; // Run=0 → 跳过位置控制，保留 Target_V_X/Y
        }

        // 🔴 旋转角度环调试模式 (Motor_Test_Mode==1): 完整级联, 纯旋转测试, 跳过位置环
        if (Motor_Test_Mode == 1) {
            encoder_to_speed();                    // 编码器 → 速度 + 位移积分 (供示波器观察)
            encoder_update_active_position();      // 编码器里程计 → Active_Pos 同步
            // 平移置零: 纯角度测试, 不产生平移分量
            Target_V_X = 0.0f;
            Target_V_Y = 0.0f;
            xy_speed_to_encoder(Target_V_X, Target_V_Y);
            // 旋转PID (与 self_rotation_pid_update 相同逻辑, 但不自动切回锁定模式)
            {
                float yaw_error = angle_diff(Angle_Test_Target, IMU_Yaw_360);
                if (fabsf(yaw_error) < ROTATE_FINISH_ERR) {
                    Rotation_Pid.Out = 0.0f;
                } else {
                    Rotation_Pid.Target = 0.0f;
                    Rotation_Pid.Actual = -yaw_error;
                    position_pid_update(&Rotation_Pid);
                    // 根号限幅: 对齐 move_position 运动学衰减曲线
                    float max_dec_w = 800.0f;
                    float limit_w = sqrtf(2.0f * max_dec_w * fabsf(yaw_error));
                    if (fabsf(Rotation_Pid.Out) > limit_w) {
                        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? limit_w : -limit_w;
                    }
                    // 死区强穿透: 避开底层 2~15°/s 极限环嗡鸣
                    float min_w = 15.0f;
                    if (fabsf(Rotation_Pid.Out) < min_w) {
                        Rotation_Pid.Out = (Rotation_Pid.Out > 0.0f) ? min_w : -min_w;
                    }
                }
            }
            return;  // 跳过位置环 + move_state_machine
        }

        encoder_to_speed();                    // 编码器 → 速度 + 位移积分

        // 🔴 编码器里程计 → Active_Pos 同步 (必须在位置控制之前)
        encoder_update_active_position();

        // 🔴 视觉误差软吸收 (20ms驱动, 在位置环之前注入)
        if (vision_absorb_active) {
            vision_absorb_task();
        }

        // ---- 位置环 (二选一: 动态 > 静态) ----
        if (position_ring_mode == 1) {
            move_position();                     // 动态移动 (梯形速度曲线)
        } else {
            encoder_lock_position();             // 编码器静态锁位
        }
           
        xy_speed_to_encoder(Target_V_X, Target_V_Y); // 车身速度 → 轮速分解

        if(angle_ring_mode == 0) lock_yaw_pid_update();     // 航向锁定
        else                     self_rotation_pid_update(Rotation_Angle); // 自旋控制

        // 🔴 路点状态机 (放在最后, 本周期控制已完成, 可检测 flag 并启动下一段)
        move_state_machine();

        // 🔴 侦察扫描轮询 (move_state_machine 之后, 消费 UART4 识别结果)
        scout_scan_poll();
    }
}
