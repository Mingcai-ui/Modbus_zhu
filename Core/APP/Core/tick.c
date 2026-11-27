/*
 * tick.c —— 1ms 节拍分发器
 *
 * 调用链：SysTick_Handler（stm32f1xx_it.c）→ tick_handle() → 各模块注册的回调。
 * 中断文件里只多了一行 tick_handle()，看不出工程里有 Modbus 这回事。
 *
 * 【为什么在中断里遍历函数指针是安全的】
 *   本工程的 1ms 回调（目前只有 frame_tick）都是"遍历几个字段、做几次
 *   比较赋值"级别的极短操作，耗时在微秒量级，远小于 1ms 节拍，不会拖垮
 *   实时性。★ 若将来有耗时回调（如软件延时、阻塞发送），必须自己减频
 *   （每 N 次 tick 执行一次），不要直接塞进这里。
 */
#include "tick.h"

/* 回调表容量。当前只用了 1 个（frame_tick），
 * 留到 8 是为传感器采样、超时计时等后续模块预留；满了会静默丢弃，
 * 调试时如果发现某个回调不执行，先怀疑是不是超了这里。 */
#define TICK_CB_MAX 8

static tick_cb_t s_tick_callbacks[TICK_CB_MAX];
static uint8_t s_tick_callback_count = 0;

/* 注册一个 1ms 回调。
 * 只需在初始化阶段（main 的 while(1) 之前）调用一次，运行中增删不安全。
 * 传 NULL 会被挡掉，避免运行时判空遗漏导致 HardFault。 */
void tick_register(tick_cb_t cb)
{
    if (cb != NULL && s_tick_callback_count < TICK_CB_MAX)
    {
        s_tick_callbacks[s_tick_callback_count++] = cb;
    }
}

/* 由 SysTick_Handler 每 1ms 调用一次，按注册顺序依次执行。 */
void tick_handle(void)
{
    uint8_t i;
    for (i = 0; i < s_tick_callback_count; i++)
    {
        if (s_tick_callbacks[i] != NULL)
        {
            s_tick_callbacks[i]();  //执行函数指针指向的函数    未加括号数组存函数地址,加括号后
        }
    }
}
