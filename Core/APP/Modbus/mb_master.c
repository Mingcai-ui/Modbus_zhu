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
    {0x01, 0x0000, 2, 200, 2},   //从机地址、起始地址、 读取寄存器数量、超时等待时长、重试次数
    {0x02, 0x0000, 2, 200, 2},   //addr     reg_start   reg_count      timeout_ms    retry_max
};

MbSlaveRun mb_run[MB_SLAVE_NUM];            //从机状态结果数组
static uint8_t mb_zhu[MB_REQUEST_LEN];      //只在build_read_request中写入
static uint8_t s_error_frame[5];            //异常码组包缓冲区
static uint32_t mb_addr_mismatch_count;     // 全局：无关帧/迟到帧计数，不进 mb_run
static uint8_t mb_cur;     //索引变量
static bool mb_waiting;      //空闲=0  等应答=1  总线是否空闲

//组包函数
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

//异常码组包函数,非标准Modbus异常码
static void build_error_frame(uint8_t index)
{
    s_error_frame[0] = MB_CFG[index].addr;
    s_error_frame[1] = 0x80 | 0x03;
    s_error_frame[2] = (uint8_t)mb_run[index].last_err;

    uint16_t crc = modbus_crc16((const char *)s_error_frame, 3);

    s_error_frame[3] = (uint8_t)(crc & 0xFF);
    s_error_frame[4] = (uint8_t)(crc >> 8);
}

//发送函数,并修改状态机
static void mb_master_UATS(MbSlaveRun *cfs)
{
    frame_reset(FRAME_CH_RS485);    //清空发送缓存区
    mb_waiting = 1;     //将总线置为等待应答
    (void)Modbus_UART_send(MB_PORT_RS485, mb_zhu, MB_REQUEST_LEN);  //发送请求帧

    mb_run[mb_cur].retry_left = MB_CFG[mb_cur].retry_max;           //获取重试次数
    cfs->deadline_ms = HAL_GetTick() + MB_CFG[mb_cur].timeout_ms;   //设置超时时间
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
static void finish_transaction(bool send_data)
{
    if(send_data)
    {
        //发送接收到的数据给PC
        (void)Modbus_UART_send(MB_PORT_PC, mb_run[mb_cur].reg_values, (uint8_t)MB_CFG[mb_cur].reg_count * 2 + 5);
    }
    else
    {
        build_error_frame(mb_cur);
        (void)Modbus_UART_send(MB_PORT_PC, s_error_frame, 5);
    }
    mb_cur = (mb_cur + 1) % MB_SLAVE_NUM;            // 推索引
    mb_run[mb_cur].next_send_ms = HAL_GetTick() + MB_SLAVE_GAP_MS;  // 设置下一个事务发起时间

    mb_waiting = 0;                                  // 将总线设为空闲
}

//根据帧校验函数,修好状态机
void mb_master_take_frame(const uint8_t *buf, uint16_t len)
{
    if (mb_waiting == 0) return;    //不在等应答，退出

    mb_run[mb_cur].last_err = mb_master_buf_crc(buf, len);  //获取帧校验结果

    if(mb_run[mb_cur].last_err == MB_ERR_ADDR) //地址码错误，错误帧、迟到帧
    {
        mb_addr_mismatch_count++;   //失败错误加1
        return;  
    }
    if(mb_run[mb_cur].last_err == MB_ERR_NONE)      //帧校验无错误
    {
        memset(mb_run[mb_cur].reg_values,0,MB_MAX_REG); //清除缓冲区
        memcpy(mb_run[mb_cur].reg_values, buf, (uint16_t)MB_CFG[mb_cur].reg_count * 2 + 5); //将数据转存
        mb_run[mb_cur].ok_count++;              //成功次数加1
        mb_run[mb_cur].last_ok_ms = HAL_GetTick();  //记录成功时间
        mb_run[mb_cur].consec_fail = 0;             //清除连续失败次数
        mb_run[mb_cur].status = MB_ST_OK;           //修改status

        finish_transaction(true);   //结案
        return;
    }
    if(mb_run[mb_cur].last_err == MB_ERR_LEN || mb_run[mb_cur].last_err == MB_ERR_CRC || mb_run[mb_cur].last_err == MB_ERR_DATA_LEN) 
    {
        mb_run[mb_cur].status = MB_ST_ERR;
        mb_run[mb_cur].err_count++;
        finish_transaction(false);     //结案
        return;
    }
    if(mb_run[mb_cur].last_err == MB_ERR_EXCEPTION)     //返回异常码
    {
        memset(mb_run[mb_cur].reg_values,0,MB_MAX_REG); //清除缓冲区
        memcpy(mb_run[mb_cur].reg_values, buf, 5); //将异常码数据转存
        mb_run[mb_cur].consec_fail = 0;
        mb_run[mb_cur].err_count++;
        mb_run[mb_cur].status = MB_ST_ERR;
        finish_transaction(false);   //结案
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
    if(mb_waiting)  //mb_waiting = 1  为应答期间
    {
        if(HAL_GetTick() > mb_run[mb_cur].deadline_ms)  //判帧是否超时
        {
            if(mb_run[mb_cur].retry_left > 0)   //检查重试次数够不够
            {
                mb_run[mb_cur].retry_left--;    //重试次数减1
                frame_reset(FRAME_CH_RS485);    //清空发送缓冲区
                Modbus_UART_send(MB_PORT_RS485, mb_zhu, MB_REQUEST_LEN);  //原地重发同一帧，mb_cur 不动
                mb_run[mb_cur].deadline_ms = HAL_GetTick() + MB_CFG[mb_cur].timeout_ms;     //重新设置超时时间
            }
            else
            {
                mb_run[mb_cur].last_err = MB_ERR_TIMEOUT;   //超时错误
                mb_run[mb_cur].status = MB_ST_ERR;          //失败
                mb_run[mb_cur].consec_fail ++;              //连续失败次数增加
                mb_run[mb_cur].err_count ++;                //错误次数增加
                finish_transaction(false);       //结案，推进索引
            }
        }
        return;
    }
    //mb_waiting = 0,空闲能发下一个事务
    if(HAL_GetTick() > mb_run[mb_cur].next_send_ms)     //
    {
        build_read_request(&MB_CFG[mb_cur]);
        mb_master_UATS(&mb_run[mb_cur]);
    }

}

/* ================= 内部函数 ================= */
