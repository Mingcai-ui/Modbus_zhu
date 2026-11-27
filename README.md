# Modbus_zhu — Modbus RTU 多从机轮询主站

> STM32F103C8T6 上的 Modbus RTU **主站**：在 RS485 总线上按顺序轮询多台从机（0x03 读保持寄存器），
> 逐帧校验应答、超时重试、坏一台不拖累另一台，再把每台从机的寄存器值通过 USART1 发给 PC 观察。
>
> 裸机 HAL，`while(1)` 轮询 + 中断收字节，无 RTOS。**首个快照：两台从机（0x02、0x01）轮询链路上板跑通。**

---

## 1. 这个版本做什么

```
PC 串口助手（只收不发）
        ▲   USART1  115200 8N1   PA9(TX) / PA10(RX)
        │   每次 4 字节 = 一台从机 2 个寄存器的原始值（无地址、无 CRC）
┌───────┴───────────────────────────────────────────────────────┐
│  STM32F103C8T6  主站（裸机）                                  │
│                                                               │
│  while(1):                                                    │
│     frame_poll(RS485) ──有整帧──▶ mb_master_take_frame()      │
│     mb_master_poll()        判长度/地址/CRC/异常码/字节数        │
│                             超时 → 重试 → 用尽 → 结案并轮到下一台 │
└───────┬───────────────────────────────────────────────────────┘
        │   USART2  115200 8N1   PA2(TX) / PA3(RX)
        ▼
RS485 总线：从机 0x02、从机 0x01
```

主站只做一件事：**一台一台地问**。问完一台（无论成功、出错还是超时）才轮到下一台，同一时刻总线上只有一个事务。

## 2. 硬件与参数

| 项 | 配置 | 出处 |
|---|---|---|
| MCU | STM32F103C8T6，HSE 8MHz → PLL×9，SYSCLK 72MHz（APB1 36MHz / APB2 72MHz） | `main.c` `SystemClock_Config()` |
| USART1（PC 侧） | 115200 / 8N1，PA9=TX、PA10=RX，中断收 + 中断发 | `usart.c` |
| USART2（RS485 侧） | 115200 / 8N1，PA2=TX、PA3=RX，中断收 + 中断发 | `usart.c` |
| RS485 DE 脚 | PA1，`mb_port_init()` 上电置低（接收态）；发送时的 DE 切换当前被注释 | `Mb_port.c` |
| 判帧 | 5ms 静默（`FRAME_GAP_MS`），SysTick 1ms 节拍驱动 | `frame.c`、`stm32f1xx_it.c` `SysTick_Handler` |
| 从机表 | `0x02`：起址 0x0000、2 个寄存器、超时 150ms、重试 2 次；`0x01`：同参数 | `mb_master.c` `MB_CFG[]` |
| 结案后间隔 | 150ms（`MB_SLAVE_GAP_MS`，结案到下一台发请求的最小间隔） | `mb_master.h` |
| CRC16 | 多项式 0xA001，初值 0xFFFF，低字节在前 | `CRC16.c` |

**115200 下的时间尺度**：1 字节 = 10bit / 115200 ≈ 0.087ms；请求 8 字节 ≈ 0.7ms，应答 9 字节 ≈ 0.8ms。

## 3. 代码结构

```
Modbus_zhu/
├── Modbus_zhu.ioc              CubeMX 工程
├── STM32F103C8TX_FLASH.ld      链接脚本
├── Core/
│   ├── Src/  Inc/  Startup/    CubeMX 生成的外设初始化 + main.c（USER CODE 段内只有初始化和 while(1)）
│   └── APP/
│       ├── Core/tick.c         1ms 节拍分发器：SysTick → tick_handle() → 各模块注册的回调
│       ├── CRC/CRC16.c         Modbus CRC16
│       ├── Transport/frame.c   帧收发服务层：单字节中断接收、5ms 静默判帧、ORE 恢复
│       └── Modbus/
│           ├── Mb_port.c       端口抽象：两路串口的发送、DE 引脚
│           └── mb_master.c    主站轮询状态机：组请求、验应答、超时重试、轮转
├── Drivers/                    ST HAL + CMSIS（第三方）
└── tools/build.sh              命令行编译验证（输出到 build/makecheck/，不入库）
```

依赖方向：`main.c → mb_master → frame / Mb_port / CRC16 → HAL`。`frame.c` 不认识 Modbus，`mb_master.c` 不直接碰 HAL 句柄。

## 4. 一次事务的完整流程

```
 ┌──────────┐  HAL_GetTick() > next_send_ms   ┌──────────┐
 │   空闲    │ ───────────────────────────────▶ │  等应答   │
 │ mb_waiting=0│  组请求(地址,03,起址,个数,CRC)  │ mb_waiting=1│
 └──────────┘  发 8 字节, deadline=now+150     └──────────┘
     ▲                                          │        │
     │                                          │        └─ 超时且 retry_left>0 ─▶ 原地重发同一帧
     │                                          │                              (retry_left-1, 索引不动)
     │  结案 finish_transaction                 │
     │  waiting=0 → 索引+1 → 定 150ms 闹钟 ◀────┴─ 超时且重试用尽 → TIMEOUT, consec_fail+1
     └──────────────────────────────────────────── 应答合法 → memcpy 到 reg_values, ok_count+1
                                                    应答有错(见下表) → 记错
```

### 4.1 应答怎么判（`mb_master_buf_crc()`）

| 检查 | 结果 | 后续动作 |
|---|---|---|
| 长度 < 5 | `MB_ERR_LEN` | 结案，轮下一台 |
| 地址 ≠ 本台 | `MB_ERR_ADDR` | **不结案**，计入 `mb_addr_mismatch_count`，继续等到超时 |
| 整帧 CRC ≠ 0 | `MB_ERR_CRC` | 结案，轮下一台 |
| 功能码最高位 = 1 | `MB_ERR_EXCEPTION`（从机回异常码） | 结案；`consec_fail` 清 0（从机活着） |
| 字节数/长度与本台 `reg_count` 不符 | `MB_ERR_DATA_LEN` | 结案，轮下一台 |
| 全部通过 | `MB_ERR_NONE` | 拷数据、记账、结案，轮下一台 |

**重试只针对超时**：CRC 错、长度错、异常应答都不重试，直接结案。目的是不让一台坏从机占着总线。

### 4.2 结案时做了什么（`finish_transaction()`）

1. `mb_waiting = 0` 解锁总线；
2. 索引推进到下一台；
3. 给下一台定 `next_send_ms = now + 150`；
4. 向 PC 发 **4 字节**（下一台的 `reg_values`，见第 6 节“上传错位一拍”）。

## 5. PC 侧看到什么

PC 收到的**不是 Modbus 帧**，只是寄存器原始值按大端顺序排列：

| 字节 | 含义 |
|---|---|
| [0..1] | 寄存器 0（高字节在前） |
| [2..3] | 寄存器 1 |

每结案一次发一次，两台从机就是两条 4 字节。一次实测（2026-11-27，两台从机在线）：

```
[14:49:32.827] Δ +161.18ms| 02 1F 00 EC      寄存器 = 0x021F, 0x00EC
[14:49:33.014] Δ +186.74ms| 00 00 00 00      寄存器 = 0x0000, 0x0000
```

### 5.1 间隔怎么算

相邻两条之间的间隔 = 一台从机的整个事务时长：

```
间隔 ≈ MB_SLAVE_GAP_MS(150)
     + 请求 8 字节(0.7ms)
     + 从机响应延时（从机收到请求到开始回帧，因从机而异）
     + 应答 9 字节(0.8ms)
     + 判帧静默 FRAME_GAP_MS(5ms)
     ≈ 157ms + 从机响应延时
```

- 161.18ms → 响应延时约 4ms
- 186.74ms → 响应延时约 29ms

两台从机的差值（约 25ms）全部来自各自的响应延时，主站侧对两台的贡献完全相同。两台都在线时间隔不可能小于 157ms；一台从机掉线时，它那一轮是「150ms 间隔 + 150ms×3 次（首发 + 2 次重试）超时」，对应间隔约 600ms（推算值，未实测）。

## 6. 已知限制

1. **上传错位一拍**：`finish_transaction()` 先把索引推进到下一台，再发下一台的 `reg_values`，所以 PC 收到的是“下一台**上一轮**的值”，比刚问完的那台慢一个事务（`mb_master.c` `finish_transaction()`）。
2. **失联后仍上传旧值**：`reg_values` 只在应答合法时更新，超时/出错都不清；`status` / `last_err` 没有发往 PC（对应那行被注释）。从机拔掉后 PC 会一直收到它最后一次成功的数据，分不清新鲜还是陈旧。
3. **上行帧无地址、无 CRC**：PC 无法从数据本身分辨是哪台从机，只能靠出现顺序。
4. **DE 切换被注释**：`Modbus_UART_send()` 前后的 `rs485_set_de()` 两行被注释，发送期间 DE 不被拉高；`Mb_port.h` 的注释仍写“阻塞发送 / 9600”，与实现（`HAL_UART_Transmit_IT`、115200）不一致。
5. **`reg_values` 按字节开、按寄存器数拷**：`reg_values[MB_MAX_REG=8]` 是 8 字节，而拷贝长度是 `reg_count*2`，`reg_count > 4` 时会越界写进结构体后面的字段（当前两台都是 2，不触发）。
6. **只支持 0x03**，只做读；只支持固定 115200。
7. **仅主站**：上行链路（WiFi/4G）、离线缓存、RTOS 任务划分都不在本仓库内。

## 7. 构建

- **EIDE / CubeIDE**：用 VS Code + EIDE 打开 `Modbus_zhu.code-workspace`，或 CubeMX 打开 `Modbus_zhu.ioc` 重新生成后编译。
- **命令行**：`bash tools/build.sh`（使用 EIDE 自带的 arm-none-eabi-gcc，可用 `GCC=` 覆盖路径）。输出到 `build/makecheck/Modbus_zhu.elf`，不干扰 IDE 的 `build/Debug/`。

首次快照已用 `tools/build.sh` 验证通过（`-Wall -Wextra` 无告警）：

```
   text    data     bss     dec     hex filename
   7456      12    2364    9832    2668 Modbus_zhu.elf
```

`Drivers/` 下为 STMicroelectronics 与 Arm 的第三方代码，遵循其自带许可证（`Drivers/**/LICENSE.txt`）。

---

## 更新日志

每次推送按 **改了什么 / 加了什么 / 解决了什么** 三段记录。

### 2026-11-27 首次快照：多从机轮询主站链路跑通

**改了什么**

- 首次提交，无历史版本可比较。

**加了什么**

- 主站轮询状态机 `mb_master.c`：从机表 `MB_CFG[]`（0x02、0x01，各读 2 个寄存器），逐台轮转、独立超时 150ms、超时重试 2 次、结案后 150ms 间隔。
- 应答校验：长度、地址、CRC16、异常码、字节数五项；地址不符的无关帧/迟到帧不结案、只计数。
- 帧收发服务层 `frame.c`：单字节中断接收、5ms 静默判帧、ORE 错误恢复、发前清接收。
- 1ms 节拍分发器 `tick.c`；端口抽象 `Mb_port.c`；CRC16。
- 命令行编译验证脚本 `tools/build.sh`。
- README：项目定位、硬件参数、代码结构、事务流程、PC 侧数据格式与间隔推算、已知限制。

**解决了什么**

- 此前链路里没有主站，请求只能由 PC 侧发起；现在主站自动逐台轮询并把结果持续送到 PC。
- 单台从机不应答时，最多占用 150ms×3 后被结案跳过，不阻塞另一台的轮询。
- 总线上的无关帧 / 迟到帧（地址不符）不再被当成错误结案，避免误轮转到下一台。
- 仓库首页无说明、PC 侧收到的 4 字节裸数据与 Δ 间隔无从解释的问题。
