#ifndef __MB_MASTER_H__
#define __MB_MASTER_H__

#include <stdbool.h>
#include <stdint.h>


#define MB_MAX_REG          9
#define MB_SLAVE_GAP_MS     150  //结案到下一次发送的最小间隔
#define MB_SLAVE_NUM        2   // 从机台数

/* 通信状态：用枚举而不是裸 0/1，IDE 会提示取值，少一个"它到底几是什么意思" */
typedef enum { 
        MB_ST_IDLE = 0,         /* 从没成功过 / 初始 */
        MB_ST_OK      ,         /* 上一轮答对了，在线 */
        MB_ST_ERR     ,         //失败
} MbStatus;

typedef struct {
    uint8_t  addr;        /* 从机地址 0x01 / 0x02 …… 发送时塞进帧第0字节 */
    uint16_t reg_start;   /* 起始寄存器地址（两级寻址里的"房号"起点） */
    uint8_t  reg_count;   /* 读几个寄存器；同时是 take_frame 里
                             byte_count == reg_count*2 那条对账的"配置事实源" */
    uint16_t timeout_ms;  /* 这台专属超时(你的 150ms)，独立超时=坏一台不拖累别人 */
    uint8_t  retry_max;   /* 重试用尽前允许重发几次(你的 2) */
} MbSlaveCfg;

extern const MbSlaveCfg MB_CFG[MB_SLAVE_NUM];

//失败原因枚举
typedef enum {
        MB_ERR_NONE = 0, 
        MB_ERR_ADDR,            //从机地址错误
        MB_ERR_LEN,             //数据长度错误
        MB_ERR_CRC,             //CRC错误
        MB_ERR_EXCEPTION,       //异常错误
        MB_ERR_DATA_LEN,        //数据长度错误
        MB_ERR_TIMEOUT          //超时错误
} MbErr;

typedef struct {
    MbStatus status;     // 在线/离线/降级

    MbErr last_err;      // 失败原因，与 status 分开记录

    uint32_t ok_count;      // 成功轮询次数
    uint32_t last_ok_ms;    // 最后一次成功时刻，判数据新鲜度

    uint32_t err_count;           // 累计错误次数(只统计，不触发任何降级)

    uint8_t  consec_fail;         /* 连续"失联"次数 —— 触发降级的就是它
        写: ① 超时(fail_transaction、且重试用尽)时 +1
            ② 收到【异常应答】时清 0(它证明从机活着) ← 理解债第1条的落点
        读: 攒到阈值→status=OFFLINE */

    uint8_t  retry_left;          /* 本次还剩几次重试(s_retry_count 的家)
        写: build_read_request 发请求前置成 retry_max；
            超时但 retry_left>0 → 不结案、-1、原地重发同一台(索引不动)
        读: fail_transaction 判"还能不能再试" ← 理解债第5条 retry 的落点 */
        
    uint32_t deadline_ms;    //超时时间
    uint32_t next_send_ms;        // 下一次该给它发请求的时刻
    uint32_t swallow_until_ms;    // 迟到帧屏蔽窗口截止时刻(s_swallow_until_ms 的家)
    uint8_t reg_values[MB_MAX_REG];  // ★"结构体里第一项是数组"那种：这台读回的
} MbSlaveRun;

/* 运行状态数组（可写），与 MB_CFG 同下标对齐 */
extern MbSlaveRun mb_run[MB_SLAVE_NUM];

/* ===========================================================================
 * 三、对外接口签名 —— 函数体留白，归你闭卷实现。
 *     每个函数头上是【你要做的步骤清单】，对照理解债那 5 条来写。
 * =========================================================================*/

/* 初始化：把 mb_run[] 清零、status=IDLE、MB_CFG 就位、mb_cur=0 */
void mb_master_init(void);
void mb_master_take_frame(const uint8_t *buf, uint16_t len);
void mb_master_poll(void);


#endif /* MB_MASTER_SKELETON_H */