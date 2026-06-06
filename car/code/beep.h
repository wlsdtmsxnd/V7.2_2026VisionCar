#ifndef __BEEP_H__
#define __BEEP_H__

#include "zf_common_headfile.h"

// ==========================================
// 蜂鸣器引脚定义 (与官方例程一致)
// ==========================================
#define BEEP_PIN    B11    // 蜂鸣器连接至 B11

// ==========================================
// 蜂鸣器触发标志 (中断安全)
// 外部模块 (如 art_uart) 写入此标志触发蜂鸣
// ==========================================
extern volatile uint8 beep_trigger;

// 多声蜂鸣: 外部写入 N (1~255), beep_run 自动播放 N 声
// beep_trigger 优先级高于 beep_count, 单声触发会打断多声序列
extern volatile uint8 beep_count;

// ==========================================
// 蜂鸣器 API 接口
// ==========================================

// GPIO 初始化 (开机调用一次)
void beep_init(void);

// 主循环驱动 (非阻塞，while(1) 中调用)
void beep_run(void);

#endif
