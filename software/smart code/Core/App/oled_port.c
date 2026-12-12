/* PROJECT_COMMENT_SYNC
 * OLED GPIO bit-bang port / OLED GPIO 模拟接口.
 * Keep hardware setup in CubeMX/HAL and keep application timing visible here.
 * 硬件配置由 CubeMX/HAL 负责，应用层时序和数据流在本文件中保持清晰。
 */

#include "oled_port.h"

#include "main.h"

/* 按 level 设置指定 GPIO；零为低电平，非零为高电平。 */
static void oled_write(GPIO_TypeDef *port, uint16_t pin, uint8_t level)
{
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 将 OLED 控制线置为高电平；调用前需完成 GPIO 输出配置。 */
void OLED_Port_Init(void)
{
    OLED_Port_Reset(1U);
    OLED_Port_DC(1U);
    OLED_Port_SCL(1U);
    OLED_Port_SDA(1U);
}

/* 设置 OLED 复位引脚电平，低电平有效。 */
void OLED_Port_Reset(uint8_t level)
{
    oled_write(OLED_RES_GPIO_Port, OLED_RES_Pin, level);
}

/* 设置命令/数据选择线：低电平为命令，高电平为数据。 */
void OLED_Port_DC(uint8_t level)
{
    oled_write(OLED_DC_GPIO_Port, OLED_DC_Pin, level);
}

/* 设置软件串行时钟线电平。 */
void OLED_Port_SCL(uint8_t level)
{
    oled_write(OLED_SCL_GPIO_Port, OLED_SCL_Pin, level);
}

/* 设置软件串行数据线电平。 */
void OLED_Port_SDA(uint8_t level)
{
    oled_write(OLED_SDA_GPIO_Port, OLED_SDA_Pin, level);
}
