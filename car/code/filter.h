#ifndef __FILTER_H__
#define __FILTER_H__

#include "zf_common_headfile.h"

// 滤波窗口大小：4次 * 5ms = 20ms 的物理测速窗口
#define FILTER_WINDOW_SIZE  4 

// 编码器滑动窗口滤波器结构体
typedef struct {
    int16 buffer[FILTER_WINDOW_SIZE]; // 历史数据环形缓冲区 (存放每次 5ms 读取的脉冲增量)
    uint8 index;                      // 缓冲区当前写入索引
    int32 sum;                        // ★ 缓冲区数据总和 (即过去 20ms 的总脉冲数)
} EncoderWindowFilter_t;

// 外部调用的 API 接口
void  EncoderWindow_Init(EncoderWindowFilter_t *filter);
float EncoderWindow_Update(EncoderWindowFilter_t *filter, int16 new_data);

#endif