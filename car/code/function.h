#ifndef _FUNCTION_H_
#define _FUNCTION_H_

#include "zf_common_headfile.h"

/**
 * @brief 快速平方根倒数算法 (Fast Inverse Square Root)
 * @param x 输入的浮点数 (必须大于0)
 * @return 1/sqrt(x) 的近似值
 * @note 专为 IMU 姿态解算四元数归一化优化，速度远超标准库的 1.0f/sqrt(x)
 */
float invSqrt(float x);

#endif 