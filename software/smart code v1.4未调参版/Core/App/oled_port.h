/* 显示引脚接口。 */

#ifndef APP_OLED_PORT_H
#define APP_OLED_PORT_H

#include <stdint.h>

void OLED_Port_Init(void);
void OLED_Port_Reset(uint8_t level);
void OLED_Port_DC(uint8_t level);
void OLED_Port_SCL(uint8_t level);
void OLED_Port_SDA(uint8_t level);

#define OLED_RST_Clr() OLED_Port_Reset(0U)
#define OLED_RST_Set() OLED_Port_Reset(1U)
#define OLED_RS_Clr() OLED_Port_DC(0U)
#define OLED_RS_Set() OLED_Port_DC(1U)
#define OLED_SCLK_Clr() OLED_Port_SCL(0U)
#define OLED_SCLK_Set() OLED_Port_SCL(1U)
#define OLED_SDIN_Clr() OLED_Port_SDA(0U)
#define OLED_SDIN_Set() OLED_Port_SDA(1U)

#endif
