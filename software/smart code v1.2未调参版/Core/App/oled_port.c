/* 显示模块的软件串行引脚接口。 */

#include "oled_port.h"

#include "main.h"

/* 设置引脚电平，零为低，非零为高。 */
static void oled_write(GPIO_TypeDef *port, uint16_t pin, uint8_t level)
{
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 将控制线置高，调用前须配置输出模式。 */
void OLED_Port_Init(void)
{
    OLED_Port_Reset(1U);
    OLED_Port_DC(1U);
    OLED_Port_SCL(1U);
    OLED_Port_SDA(1U);
}

/* 设置低电平有效的复位线。 */
void OLED_Port_Reset(uint8_t level)
{
    oled_write(OLED_RES_GPIO_Port, OLED_RES_Pin, level);
}

/* 低电平选择命令，高电平选择数据。 */
void OLED_Port_DC(uint8_t level)
{
    oled_write(OLED_DC_GPIO_Port, OLED_DC_Pin, level);
}

/* 设置串行时钟电平。 */
void OLED_Port_SCL(uint8_t level)
{
    oled_write(OLED_SCL_GPIO_Port, OLED_SCL_Pin, level);
}

/* 设置串行数据电平。 */
void OLED_Port_SDA(uint8_t level)
{
    oled_write(OLED_SDA_GPIO_Port, OLED_SDA_Pin, level);
}
