#ifndef __CRC16_H__
#define __CRC16_H__

#include "main.h"

/* Modbus RTU 用的 CRC16（多项式 0xA001，初值 0xFFFF，低字节先上线缆）。
 *
 * 两个用法：
 *   组帧：crc = modbus_crc16(frame, len); 先发 crc 低字节，再发高字节；
 *   校验：modbus_crc16(frame, len) == 0 表示整帧（含末尾两字节 CRC）自洽。
 *         这个性质来自"把 CRC 也一起算进去结果必为 0"，比手工逐字节比对省一步。
 *
 * buf 声明为 const：CRC 只读不改，这样传 const 指针进来不会丢限定符。 */
uint16_t modbus_crc16(const char *buf, uint8_t len);

#endif
