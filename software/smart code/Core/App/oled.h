/* PROJECT_COMMENT_SYNC
 * OLED display interface / OLED 显示接口.
 * Keep hardware setup in CubeMX/HAL and keep application timing visible here.
 * 硬件配置由 CubeMX/HAL 负责，应用层时序和数据流在本文件中保持清晰。
 */

#ifndef APP_OLED_H
#define APP_OLED_H

#include <stdint.h>

#define OLED_CMD 0U
#define OLED_DATA 1U
#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U

extern uint8_t OLED_GRAM[OLED_WIDTH][8];

void OLED_Init(void);
void OLED_WR_Byte(uint8_t data, uint8_t command);
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Refresh_Gram(void);
void OLED_Refresh_Line(void);
void OLED_Clear(void);
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t value);
void OLED_DrawPoint_Shu(uint8_t x, uint8_t y, uint8_t value);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode);
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t number, uint8_t length, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *text);
void OLED_ShowString16(uint8_t x, uint8_t y, const uint8_t *text);
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t *text);
void OLED_ShowCHinese12(uint8_t x, uint8_t y, uint8_t *text);
void OLED_ShowFont16(uint8_t x, uint8_t y, uint8_t *text);
void OLED_ShowFont12(uint8_t x, uint8_t y, uint8_t *text);
void OLED_Show_CCD(void);
void OLED_Show_POT(void);
void OLED_Set_Pos(uint8_t x, uint8_t y);
void oled_showfloat(float value, uint8_t x, uint8_t y,
                    uint8_t integer_digits, uint8_t fraction_digits);
void OLED_DrawBMP(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1,
                  const uint8_t *bitmap);

#endif
