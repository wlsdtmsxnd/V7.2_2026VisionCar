#include "zf_common_headfile.h"
#include "beep.h"

// ==========================================
// 蜂鸣器控制模块
// 使用 100ms 固定时长脉冲
// beep_trigger 由中断/主循环置 1，主循环消费
// ==========================================

volatile uint8 beep_trigger = 0;  // 蜂鸣器单声触发 (中断安全, 优先级最高)
volatile uint8 beep_count = 0;     // 多声蜂鸣计数 (外部写 N, 主循环消费, 0=空闲)

static uint32 beep_start = 0;      // 当前响声开始时间
static uint8  beep_state = 0;      // 蜂鸣器状态: 0=停止 1=响

static uint8  beep_seq_remaining = 0; // 多声序列剩余声数
static uint8  beep_gap_active = 0;    // 间隙标志: 0=不在间隙 1=间隙中
static uint32 beep_gap_start = 0;     // 间隙开始时间

#define BEEP_TIME     50             // 每声持续 50ms
#define BEEP_GAP_MS   150            // 每声之间间隔 150ms

extern uint32 System_Run_Ms;

// ==========================================
// 函数名称：beep_init
// 函数功能：初始化蜂鸣器 GPIO (引脚 B11)
//           初始化低电平 (不响)
// ==========================================
void beep_init(void)
{
    gpio_init(BEEP_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL); // GPIO 推挽输出
    gpio_set_level(BEEP_PIN, GPIO_LOW);                 // 默认低电平
}

// ==========================================
// 函数名称：beep_run
// 函数功能：蜂鸣器主循环驱动
//           检测 beep_trigger → 置高 100ms → 自动置低
//           非阻塞式，由时间差驱动
// ==========================================
void beep_run(void)
{
    // ==========================================
    // 第1优先级: beep_trigger 单声触发
    // 打断任何正在进行的多声序列
    // ==========================================
    if (beep_trigger)
    {
        beep_trigger = 0;
        beep_seq_remaining = 0;   // 打断多声序列
        beep_gap_active = 0;
        beep_state = 1;
        beep_start = System_Run_Ms;
        gpio_set_level(BEEP_PIN, GPIO_HIGH);
    }

    // ==========================================
    // 第2优先级: beep_count 多声序列加载
    // 仅在空闲时 (无序列运行、不在响) 加载新序列
    // ==========================================
    if (beep_count > 0 && beep_seq_remaining == 0 && beep_state == 0 && !beep_gap_active)
    {
        beep_seq_remaining = beep_count;
        beep_count = 0;
    }

    // ==========================================
    // 多声序列驱动: 启动下一声
    // ==========================================
    if (beep_seq_remaining > 0 && beep_state == 0 && !beep_gap_active)
    {
        beep_seq_remaining--;
        beep_state = 1;
        beep_start = System_Run_Ms;
        gpio_set_level(BEEP_PIN, GPIO_HIGH);
    }

    // ==========================================
    // 响声计时到期 → 停止响声, 进入间隙
    // ==========================================
    if (beep_state && (System_Run_Ms - beep_start >= BEEP_TIME))
    {
        beep_state = 0;
        gpio_set_level(BEEP_PIN, GPIO_LOW);

        // 如果多声序列还有剩余 → 进入间隙等待
        if (beep_seq_remaining > 0)
        {
            beep_gap_active = 1;
            beep_gap_start = System_Run_Ms;
        }
    }

    // ==========================================
    // 间隙计时到期 → 退出间隙 (下一轮循环自动启动下一声)
    // ==========================================
    if (beep_gap_active && (System_Run_Ms - beep_gap_start >= BEEP_GAP_MS))
    {
        beep_gap_active = 0;
    }
}
