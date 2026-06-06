#include "zf_common_headfile.h"
#include "filter.h"
#include "encoder.h"

// ==========================================
// 编码器模块
// 四个电机编码器的硬件初始化与数据采集
// 编码器→轮子映射关系：
//   Filtered_Encoder[0] → 左后轮 (ENCODER_2)
//   Filtered_Encoder[1] → 右后轮 (ENCODER_1)
//   Filtered_Encoder[2] → 右前轮 (ENCODER_4)
//   Filtered_Encoder[3] → 左前轮 (ENCODER_3)
// ==========================================

// ---- 编码器原始数据 ----
int16 Encoder_Data[4];           // 每 5ms 读取的脉冲增量
float Filtered_Encoder[4];       // 滑动窗口平滑后的脉冲值 (等价于 20ms 总和)

// ---- 四个轮子的滑动窗口滤波器 ----
EncoderWindowFilter_t Wheel_Filters[4];

// ==========================================
// 函数名称：my_encoder_init
// 函数功能：初始化四个编码器的硬件与软件滤波器
//           正交解码模式 (A/B 相)
//           必须同步初始化软件滤波器，否则 sum 初始值是野值
// ==========================================
void my_encoder_init(void)
{
    // ---- 编码器硬件初始化 (正交解码) ----
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B);
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B);
    encoder_quad_init(ENCODER_3, ENCODER_3_A, ENCODER_3_B);
    encoder_quad_init(ENCODER_4, ENCODER_4_A, ENCODER_4_B);

    // ---- 软件滤波器初始化 (清零所有 sum 和 buffer) ----
    for (int i = 0; i < 4; i++) {
        EncoderWindow_Init(&Wheel_Filters[i]);
    }
}

// ==========================================
// 函数名称：encoder_get
// 函数功能：读取编码器脉冲增量并丢入滑动时间窗滤波
//           注意：此函数必须放在 5ms 定时任务中调用
//           滤波器输出 = 过去 20ms 的平滑脉冲总和
//           极性说明：右前轮 (Encoder_Data[2]) 取反，因机械安装方向相反
// ==========================================
void encoder_get(void)
{
    // ---- 读取编码器计数并清零 (每次 5ms) ----
    Encoder_Data[1] = encoder_get_count(ENCODER_1);    // 右后轮
    encoder_clear_count(ENCODER_1);

    Encoder_Data[0] = encoder_get_count(ENCODER_2);    // 左后轮
    encoder_clear_count(ENCODER_2);

    Encoder_Data[3] = encoder_get_count(ENCODER_3);    // 左前轮
    encoder_clear_count(ENCODER_3);

    Encoder_Data[2] = -encoder_get_count(ENCODER_4);   // 右前轮 (取反修正极性)
    encoder_clear_count(ENCODER_4);

    // ---- 滑动窗口滤波 (每 5ms 更新一次) ----
    for (int i = 0; i < 4; i++) {
        Filtered_Encoder[i] = EncoderWindow_Update(&Wheel_Filters[i], Encoder_Data[i]);
    }
}
