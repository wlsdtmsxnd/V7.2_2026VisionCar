#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "zf_common_headfile.h"
#include "filter.h"         // EncoderWindowFilter_t

// ==========================================
// 编码器硬件引脚定义 (四个电机)
// ==========================================

// ---- 编码器1：右后轮 (QTIMER1_ENCODER1) ----
#define ENCODER_1                   (QTIMER1_ENCODER1)
#define ENCODER_1_A                 (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_B                 (QTIMER1_ENCODER1_CH2_C1)

// ---- 编码器2：左后轮 (QTIMER1_ENCODER2) ----
#define ENCODER_2                   (QTIMER1_ENCODER2)
#define ENCODER_2_A                 (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_B                 (QTIMER1_ENCODER2_CH2_C24)

// ---- 编码器3：左前轮 (QTIMER2_ENCODER1) ----
#define ENCODER_3                   (QTIMER2_ENCODER1)
#define ENCODER_3_A                 (QTIMER2_ENCODER1_CH1_C3)
#define ENCODER_3_B                 (QTIMER2_ENCODER1_CH2_C4)

// ---- 编码器4：右前轮 (QTIMER2_ENCODER2) ----
#define ENCODER_4                   (QTIMER2_ENCODER2)
#define ENCODER_4_A                 (QTIMER2_ENCODER2_CH1_C5)
#define ENCODER_4_B                 (QTIMER2_ENCODER2_CH2_C25)

// ==========================================
// 编码器全局变量 (外部可读)
// ==========================================
extern EncoderWindowFilter_t Wheel_Filters[4]; // 滑动时间窗滤波器
extern int16 Encoder_Data[4];                   // 原始脉冲增量 (每 5ms)
extern float Filtered_Encoder[4];               // 平滑脉冲值 (等价 20ms 总和)
extern float Target_Encoder[4];                 // 目标脉冲值 (来自电机控制)

// ==========================================
// 编码器 API 接口
// ==========================================

// 初始化编码器硬件与软件滤波器
void my_encoder_init(void);

// 5ms 周期调用：读取脉冲 + 滑动窗口滤波
void encoder_get(void);

#endif
