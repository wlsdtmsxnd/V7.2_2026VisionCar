#include "zf_common_headfile.h"
#include "filter.h"

// =======================================================================
// 函数功能：初始化编码器滑动窗口滤波器
// 入口参数：filter: 指向要初始化的滤波器结构体指针
// 返回参数：无
// =======================================================================
void EncoderWindow_Init(EncoderWindowFilter_t *filter)
{
    // 防呆设计
    if (filter == NULL) return; 

    filter->index = 0;
    filter->sum = 0;
    
    // 清空缓冲区数据
    for (uint8_t i = 0; i < FILTER_WINDOW_SIZE; i++)
    {
        filter->buffer[i] = 0;
    }
}

// =======================================================================
// 函数功能：更新滑动窗口并返回【总和】(方案一核心魔法)
// 入口参数：filter: 指向对应滤波器的指针
//           new_data: 每 5ms 读取到的最新脉冲增量
// 返回参数：过去 20ms 的平滑总脉冲数
// =======================================================================
float EncoderWindow_Update(EncoderWindowFilter_t *filter, int16 new_data)
{
    if (filter == NULL) return 0.0f;

    // 1. 从总和中减去最旧的数据
    filter->sum -= filter->buffer[filter->index];
    
    // 2. 将新数据存入缓冲区对应的位置
    filter->buffer[filter->index] = new_data;
    
    // 3. 将新数据加入总和
    filter->sum += new_data;
    
    // 4. 更新环形队列索引
    filter->index++;
    if (filter->index >= FILTER_WINDOW_SIZE)
    {
        filter->index = 0;
    }
    
    // ★ 5. 核心修改：绝对不要除以 FILTER_WINDOW_SIZE！
    // 直接返回总和，这就等价于获取了稳定平滑的 20ms 脉冲测速值
    return (float)(filter->sum);
}