#ifndef __TICK_H__
#define __TICK_H__

#include <stdint.h>
#include <stddef.h>   /* NULL */

/*
 * tick.h —— 1ms 节拍分发器（预留 RTOS 接口）
 *
 * 【解决什么问题】
 *   裸机工程里，好几个模块都需要"每 1ms 做一件极短的事"：
 *   帧层要累计静默时间判帧、主站要检查应答超时。
 *   若让 SysTick_Handler 直接调用这些模块，中断文件就得 include 每一个业务头文件
 *   —— 底层反向依赖上层，换模块就得改中断文件。
 *
 *   加上这一层后：SysTick_Handler 只认识 tick，业务模块也只认识 tick，
 *   谁需要节拍谁自己来登记。依赖关系从 "A 认识 B" 变成 "A 和 B 都只认识 tick"。
 *
 * 【本工程谁在用】
 *   frame_tick —— 每 1ms 累加各路串口的静默时间，够 5ms 就判为一个整帧。
 *
 * 【用法】
 *   1) 模块自己实现一个 void xxx_tick(void) 回调；
 *   2) 在 main 初始化阶段（while(1) 之前）调用 tick_register(xxx_tick)；
 *   3) 回调里只能做几行赋值比较，耗时操作必须自己降频（每 N 次执行一次）。
 *
 * 【约束】
 *   - 回调运行在 SysTick 中断上下文：不能阻塞、不能调用 HAL_Delay()、
 *     不能做长耗时运算，否则直接拖慢整个系统节拍；
 *   - 表容量为 TICK_CB_MAX（见 tick.c），满了静默丢弃；
 *   - 只在初始化阶段注册，运行中增删不安全。
 *
 * 【迁 RTOS】
 *   SysTick 那块换成 osTimer / 任务通知即可，注册方代码不用改。
 */
typedef void (*tick_cb_t)(void);    //定义一个无返回值的无传参的函数指针

void tick_register(tick_cb_t cb);
void tick_handle(void);   /* 由 SysTick_Handler 调用 */

#endif /* __TICK_H__ */
