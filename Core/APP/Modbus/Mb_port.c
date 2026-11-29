#include "Mb_port.h"
#include "main.h"
#include "usart.h"

/* 发送超时随帧长走：9600 下每字节 1.04ms，留一倍余量 */
#define MB_TX_TIMEOUT(len)   ((uint32_t)(len) * 2u + 10u)

/* DE 引脚从哪来，按优先级：
 *   1) CubeMX 已把该脚配成 GPIO_Output → main.h 里会生成 RS485_Pin / RS485_GPIO_Port，
 *      本文件自动采用，代码无需改；
 *   2) CubeMX 还没配（当前状态）→ 用下面的默认值兜底，并在 mb_port_init 里补配置。
 *
 * ★ 换接线时只改 #else 分支这两行 + 在 CubeMX 里配置同名引脚，别在别处再写一份。 */
#ifdef RS485_Pin
#define MB_DE_GPIO_PORT   RS485_GPIO_Port
#define MB_DE_PIN         RS485_Pin
#else
#define MB_DE_GPIO_PORT   GPIOA
#define MB_DE_PIN         GPIO_PIN_1
#endif

/* DE 电平语义（由 RS485 收发器决定，本板与从站板一致）：
 *   DE = 1 → 发送态；DE = 0 → 接收态。上电必须是接收态，否则会占住总线。 */
static void rs485_set_de(bool transmit_enable)
{
    HAL_GPIO_WritePin(MB_DE_GPIO_PORT, MB_DE_PIN,
                      transmit_enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void mb_port_init(void)
{
#ifndef RS485_Pin
    /* 兜底分支：CubeMX 还没配 DE 脚，这里临时把它配成推挽输出并拉低。
     * 等 ioc 里配好（GPIO_Output / 初始电平 Low）并重新生成后，
     * RS485_Pin 宏出现，本段自动失效，可以整段删掉。 */
    GPIO_InitTypeDef de_gpio_config = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    de_gpio_config.Pin   = MB_DE_PIN;
    de_gpio_config.Mode  = GPIO_MODE_OUTPUT_PP;
    de_gpio_config.Pull  = GPIO_NOPULL;
    de_gpio_config.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MB_DE_GPIO_PORT, &de_gpio_config);
#endif

    rs485_set_de(false);         /* 上电默认收态，避免占住总线 */
}

int Modbus_UART_send(mb_port_t port, const uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0) return -1;

    switch (port)
    {
    case MB_PORT_RS485:
        // rs485_set_de(true);      /* DE 有效：发送态 */
        (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)buf, len);
        // rs485_set_de(false);     /* 返回时 TC 已置位，末字节已移出，可安全切换 */
        return 0;

    case MB_PORT_PC:
        (void)HAL_UART_Transmit_IT(&huart1, (uint8_t *)buf, len);
        return 0;

    default:
        return -1;
    }
}
