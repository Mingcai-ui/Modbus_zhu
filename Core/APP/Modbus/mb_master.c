#include "mb_master.h"
#include "main.h"
#include "CRC16.h"
#include "Mb_port.h"
#include "frame.h"
#include "stdio.h"
#include <stddef.h>
#include <string.h>

/* 0x03 读保持寄存器请求的定长：地址 + 功能码 + 起址(2) + 个数(2) + CRC(2) */
#define MB_REQUEST_LEN      8u
/* 合法应答的最短长度：地址 + 功能码 + 异常码 + CRC(2) */
#define MB_RESP_MIN_LEN     5u

/* ================= 从机表：加一台从机 = 加一行 =================*/
const MbSlaveCfg MB_CFG[MB_SLAVE_NUM] = {
    {0x02, 0x0000, 2, 150, 2},   //从机地址、起始地址、读取寄存器数量、超时等待时长、重试次数
    {0x01, 0x0000, 2, 150, 2},   
};

MbSlaveRun mb_run[MB_SLAVE_NUM];    //从机状态
static uint8_t mb_zhu[MB_REQUEST_LEN];      //只在build_read_request中写入

static uint32_t mb_addr_mismatch_count;     // 全局：无关帧/迟到帧计数，不进 mb_run
static uint8_t mb_cur;     //索引变量
static bool mb_waiting;      //空闲=0  等应答=1  总线是否空闲

static void build_read_request(const MbSlaveCfg *cfg)
{
    mb_zhu[0] = cfg->addr;
    mb_zhu[1] = 0x03;

    mb_zhu[2] = (uint8_t)(cfg->reg_start >> 8);         //写入起始地址 高位
    mb_zhu[3] = (uint8_t)(cfg->reg_start & 0xFF);       //写入起始地址 低位

    mb_zhu[4] = (uint8_t)(cfg->reg_count >> 8);         //写入读取寄存器个数    高位
    mb_zhu[5] = (uint8_t)(cfg->reg_count & 0xFF);       //写入读取寄存器个数    低位

    uint16_t crc = modbus_crc16((const char*)mb_zhu, MB_REQUEST_LEN - 2);   //计算CRC
    mb_zhu[6] = (uint8_t)(crc & 0xFF);    //写入CRC 低位   
    mb_zhu[7] = (uint8_t)(crc >> 8);      //写入CRC 高位
}

static void mb_master_UATS(MbSlaveRun *cfs)
{
    frame_reset(FRAME_CH_RS485);
    (void)Modbus_UART_send(MB_PORT_RS485, mb_zhu, MB_REQUEST_LEN);
    mb_waiting = 1;   
    mb_run[mb_cur].retry_left = MB_CFG[mb_cur].retry_max;     
    cfs->deadline_ms = HAL_GetTick() + MB_CFG[mb_cur].timeout_ms;
}
//收到一帧进行校验检测
static MbErr mb_master_buf_crc(const uint8_t *buf, uint16_t len)
{
    uint16_t buten = (uint16_t)MB_CFG[mb_cur].reg_count * 2;   //数据长度

    //校验长度，小于5（异常码大小），即为坏帧
    if(len < MB_RESP_MIN_LEN)         
        return MB_ERR_LEN;    
        
    if(buf[0] != MB_CFG[mb_cur].addr) 
        return MB_ERR_ADDR;     //迟到帧、错误帧、无关帧，直接返回

    //crc校验检测
    if(modbus_crc16((const char*)buf, (uint8_t)len) != 0)
        return MB_ERR_CRC;

    if(buf[1] & 0x80)   //返回异常码
        return MB_ERR_EXCEPTION;

    if(buf[2] != buten || len != (uint16_t)(3 + buten + 2))   //返回数据异常
        return MB_ERR_DATA_LEN; 
    return MB_ERR_NONE;
}
//结案函数
static void finish_transaction(void)
{
    mb_waiting = 0;                                  // 解锁
    mb_cur = (mb_cur + 1) % MB_SLAVE_NUM;            // 推索引
    mb_run[mb_cur].next_send_ms = HAL_GetTick() + MB_SLAVE_GAP_MS;  // 给"推进后的新那台"定闹钟
    Modbus_UART_send(MB_PORT_PC, mb_run[mb_cur].reg_values, (uint8_t)MB_CFG[mb_cur].reg_count * 2);
    // Modbus_UART_send(MB_PORT_PC, (uint8_t*)&mb_run[mb_cur].last_err, 1);
}
void mb_master_take_frame(const uint8_t *buf, uint16_t len)
{
    if (mb_waiting == 0) return;    //不在等应答，退出

    mb_run[mb_cur].last_err = mb_master_buf_crc(buf, len);

    if(mb_run[mb_cur].last_err == MB_ERR_ADDR) //地址码错误，错误帧、迟到帧
    {
        mb_addr_mismatch_count++;
        return;  
    }
    if(mb_run[mb_cur].last_err == MB_ERR_NONE)
    {
        memcpy(mb_run[mb_cur].reg_values, buf + 3, (uint16_t)MB_CFG[mb_cur].reg_count * 2);
        mb_run[mb_cur].ok_count++;
        mb_run[mb_cur].last_ok_ms = HAL_GetTick();
        mb_run[mb_cur].consec_fail = 0;
        mb_run[mb_cur].status = MB_ST_OK;
        mb_run[mb_cur].last_err = MB_ERR_NONE;
        finish_transaction();   //结案
        return;
    }
    if(mb_run[mb_cur].last_err == MB_ERR_LEN || mb_run[mb_cur].last_err == MB_ERR_CRC || mb_run[mb_cur].last_err == MB_ERR_DATA_LEN) 
    {
        mb_run[mb_cur].status = MB_ST_ERR;
        mb_run[mb_cur].err_count++;
        finish_transaction();     //结案
        return;
    }
    if(mb_run[mb_cur].last_err == MB_ERR_EXCEPTION)     //返回异常码
    {
        mb_run[mb_cur].consec_fail = 0;
        mb_run[mb_cur].err_count++;
        mb_run[mb_cur].status = MB_ST_ERR;
        finish_transaction();   //结案
        return;
    }
}
void mb_master_init(void)
{
    mb_cur = 0;
    mb_waiting = 0;
    memset(mb_run, 0, sizeof(mb_run));
    mb_run[mb_cur].next_send_ms = 10;
}
void mb_master_poll(void)
{
    if(mb_waiting)  //应答期间
    {
        if(HAL_GetTick() > mb_run[mb_cur].deadline_ms)  //判帧是否超时
        {
            if(mb_run[mb_cur].retry_left > 0)
            {
                mb_run[mb_cur].retry_left--;
                frame_reset(FRAME_CH_RS485);
                Modbus_UART_send(MB_PORT_RS485, mb_zhu, MB_REQUEST_LEN);  //原地重发同一帧，mb_cur 不动
                mb_run[mb_cur].deadline_ms = HAL_GetTick() + MB_CFG[mb_cur].timeout_ms;
            }
            else
            {
                mb_run[mb_cur].last_err = MB_ERR_TIMEOUT;   //超时错误
                mb_run[mb_cur].status = MB_ST_ERR;          //失败
                mb_run[mb_cur].consec_fail ++;              //连续失败次数增加
                mb_run[mb_cur].err_count ++;                //错误次数增加
                finish_transaction();       //结案，推进索引
            }
        }
        return;
    }
    if(HAL_GetTick() > mb_run[mb_cur].next_send_ms) 
    {
        build_read_request(&MB_CFG[mb_cur]);
        mb_run[mb_cur].retry_left = MB_CFG[mb_cur].retry_max;
        mb_master_UATS(&mb_run[mb_cur]);
    }

}

/* ================= 内部函数 ================= */
