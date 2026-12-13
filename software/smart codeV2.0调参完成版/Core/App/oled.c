/* 显示绘图及屏幕刷新。 */

#include "oled.h"

#include "main.h"
#include "oled_port.h"
#include "oledfont.h"

#include <string.h>

uint8_t OLED_GRAM[OLED_WIDTH][8];

/* 计算无符号整数幂，调用者需避免溢出。 */
static uint32_t oled_pow(uint8_t base, uint8_t exponent)
{
    uint32_t result = 1U;

    while (exponent-- != 0U)
        result *= base;
    return result;
}

/* 将完整显存发送到屏幕。 */
/* 同步发送八页显存，不应在控制中断中调用。 */
void OLED_Refresh_Gram(void)
{
    uint8_t page;
    uint8_t column;

    for (page = 0U; page < 8U; page++)
    {
        OLED_WR_Byte((uint8_t)(0xB0U + page), OLED_CMD);
        OLED_WR_Byte(0x00U, OLED_CMD);
        OLED_WR_Byte(0x10U, OLED_CMD);
        for (column = 0U; column < OLED_WIDTH; column++)
            OLED_WR_Byte(OLED_GRAM[column][page], OLED_DATA);
    }
}

/* 只发送显存前两页。 */
void OLED_Refresh_Line(void)
{
    uint8_t page;
    uint8_t column;

    for (page = 0U; page < 2U; page++)
    {
        OLED_WR_Byte((uint8_t)(0xB0U + page), OLED_CMD);
        OLED_WR_Byte(0x00U, OLED_CMD);
        OLED_WR_Byte(0x10U, OLED_CMD);
        for (column = 0U; column < OLED_WIDTH; column++)
            OLED_WR_Byte(OLED_GRAM[column][page], OLED_DATA);
    }
}

/* 通过软件串行接口发送命令或数据字节。 */
/* 选择参数为零时发送命令，否则发送数据。 */
void OLED_WR_Byte(uint8_t data, uint8_t command)
{
    uint8_t bit;

    if (command != 0U)
        OLED_RS_Set();
    else
        OLED_RS_Clr();

    for (bit = 0U; bit < 8U; bit++)
    {
        OLED_SCLK_Clr();
        if ((data & 0x80U) != 0U)
            OLED_SDIN_Set();
        else
            OLED_SDIN_Clr();
        OLED_SCLK_Set();
        data <<= 1;
    }
    OLED_RS_Set();
}

/* 开启电荷泵及显示。 */
void OLED_Display_On(void)
{
    OLED_WR_Byte(0x8DU, OLED_CMD);
    OLED_WR_Byte(0x14U, OLED_CMD);
    OLED_WR_Byte(0xAFU, OLED_CMD);
}

/* 关闭电荷泵及显示。 */
void OLED_Display_Off(void)
{
    OLED_WR_Byte(0x8DU, OLED_CMD);
    OLED_WR_Byte(0x10U, OLED_CMD);
    OLED_WR_Byte(0xAEU, OLED_CMD);
}

/* 清空显存并立即刷新。 */
void OLED_Clear(void)
{
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    OLED_Refresh_Gram();
}

/* 设置或清除像素，忽略越界坐标；需另行刷新。 */
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t value)
{
    uint8_t page;
    uint8_t mask;

    if (x >= OLED_WIDTH || y >= OLED_HEIGHT)
        return;

    page = (uint8_t)(7U - y / 8U);
    mask = (uint8_t)(1U << (7U - y % 8U));
    if (value != 0U)
        OLED_GRAM[x][page] |= mask;
    else
        OLED_GRAM[x][page] &= (uint8_t)~mask;
}

/* 从给定坐标沿纵向绘制八个像素。 */
void OLED_DrawPoint_Shu(uint8_t x, uint8_t y, uint8_t value)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
        OLED_DrawPoint(x, (uint8_t)(y + i), value);
}

/* 绘制字符，字号为12或16；模式1为正常，0为反色。 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{
    uint8_t column;
    uint8_t bit;
    uint8_t y0 = y;
    uint8_t data;
    uint8_t index;

    if (chr < ' ' || chr > '~' || (size != 12U && size != 16U))
        chr = ' ';
    index = (uint8_t)(chr - ' ');

    for (column = 0U; column < size; column++)
    {
        if (size == 12U)
            data = oled_asc2_1206[index][column];
        else
            data = oled_asc2_1608[index][column];

        for (bit = 0U; bit < 8U; bit++)
        {
            OLED_DrawPoint(x, y, (data & 0x80U) != 0U ? mode : (uint8_t)!mode);
            data <<= 1;
            y++;
            if ((uint8_t)(y - y0) == size)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

/* 绘制无符号十进制整数，前导零显示为空格；需另行刷新。 */
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t number, uint8_t length, uint8_t size)
{
    uint8_t i;
    uint8_t digit;
    uint8_t showing = 0U;

    for (i = 0U; i < length; i++)
    {
        digit = (uint8_t)((number / oled_pow(10U, (uint8_t)(length - i - 1U))) % 10U);
        if (showing == 0U && i < (uint8_t)(length - 1U) && digit == 0U)
        {
            OLED_ShowChar((uint8_t)(x + size / 2U * i), y, ' ', size, 1U);
            continue;
        }
        showing = 1U;
        OLED_ShowChar((uint8_t)(x + size / 2U * i), y, (uint8_t)('0' + digit), size, 1U);
    }
}

/* 将字符写入显存，需显式刷新。 */
/* 以12像素字高绘制零结尾字符串，自动换行，超出底部时清屏。 */
void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *text)
{
    while (*text != 0U)
    {
        if (x > 122U)
        {
            x = 0U;
            y = (uint8_t)(y + 16U);
        }
        if (y > 58U)
        {
            x = 0U;
            y = 0U;
            OLED_Clear();
        }
        OLED_ShowChar(x, y, *text, 12U, 1U);
        x = (uint8_t)(x + 8U);
        text++;
    }
}

/* 以16像素字高绘制零结尾字符串，自动换行，超出底部时清屏。 */
void OLED_ShowString16(uint8_t x, uint8_t y, const uint8_t *text)
{
    while (*text != 0U)
    {
        if (x > 122U)
        {
            x = 0U;
            y = (uint8_t)(y + 16U);
        }
        if (y > 48U)
        {
            x = 0U;
            y = 0U;
            OLED_Clear();
        }
        OLED_ShowChar(x, y, *text, 16U, 1U);
        x = (uint8_t)(x + 8U);
        text++;
    }
}

/* 按双字节索引查找16点阵字模，找到后绘制。 */
void OLED_ShowFont16(uint8_t x, uint8_t y, uint8_t *text)
{
    uint16_t i;
    uint8_t row;
    uint8_t bit;
    uint8_t data;

    for (i = 0U; i < (uint16_t)(sizeof(cfont16) / sizeof(cfont16[0])); i++)
    {
        if (cfont16[i].Index[0] != text[0] || cfont16[i].Index[1] != text[1])
            continue;
        for (row = 0U; row < 32U; row++)
        {
            data = cfont16[i].Msk[row];
            for (bit = 0U; bit < 8U; bit++)
                OLED_DrawPoint((uint8_t)(x + (row % 2U) * 8U + bit), (uint8_t)(y + row / 2U),
                               (data & (0x80U >> bit)) != 0U);
        }
        break;
    }
}

/* 按双字节索引查找12点阵字模，找到后绘制。 */
void OLED_ShowFont12(uint8_t x, uint8_t y, uint8_t *text)
{
    uint16_t i;
    uint8_t row;
    uint8_t bit;
    uint8_t data;

    for (i = 0U; i < (uint16_t)(sizeof(cfont12) / sizeof(cfont12[0])); i++)
    {
        if (cfont12[i].Index_12[0] != text[0] || cfont12[i].Index_12[1] != text[1])
            continue;
        for (row = 0U; row < 24U; row++)
        {
            data = cfont12[i].Msk_12[row];
            for (bit = 0U; bit < 8U; bit++)
                OLED_DrawPoint((uint8_t)(x + (row % 2U) * 8U + bit), (uint8_t)(y + row / 2U),
                               (data & (0x80U >> bit)) != 0U);
        }
        break;
    }
}

/* 绘制双字节编码的16点阵文字并换行，编码必须匹配字库。 */
void OLED_ShowCHinese(uint8_t x, uint8_t y, uint8_t *text)
{
    while (*text != 0U)
    {
        OLED_ShowFont16(x, y, text);
        x = (uint8_t)(x + 16U);
        if (x > OLED_WIDTH - 16U)
        {
            x = 0U;
            y = (uint8_t)(y + 16U);
        }
        text += 2;
    }
}

/* 绘制双字节编码的12点阵文字并换行，编码必须匹配字库。 */
void OLED_ShowCHinese12(uint8_t x, uint8_t y, uint8_t *text)
{
    while (*text != 0U)
    {
        OLED_ShowFont12(x, y, text);
        x = (uint8_t)(x + 12U);
        if (x > OLED_WIDTH - 12U)
        {
            x = 0U;
            y = (uint8_t)(y + 12U);
        }
        text += 2;
    }
}

/* 设置列地址及页地址，纵向参数不是像素坐标。 */
void OLED_Set_Pos(uint8_t x, uint8_t y)
{
    OLED_WR_Byte((uint8_t)(0xB0U + y), OLED_CMD);
    OLED_WR_Byte((uint8_t)(((x & 0xF0U) >> 4U) | 0x10U), OLED_CMD);
    OLED_WR_Byte((uint8_t)(x & 0x0FU), OLED_CMD);
}

/* 按指定整数位及小数位绘制有符号数，缩放后四舍五入。 */
void oled_showfloat(float value, uint8_t x, uint8_t y, uint8_t integer_digits,
                    uint8_t fraction_digits)
{
    uint32_t scale = oled_pow(10U, fraction_digits);
    uint32_t number;

    if (value < 0.0f)
    {
        OLED_ShowString(x, y, (const uint8_t *)"-");
        value = -value;
        x = (uint8_t)(x + 8U);
    }
    number = (uint32_t)(value * (float)scale + 0.5f);
    OLED_ShowNumber(x, y, number / scale, integer_digits, 12U);
    OLED_ShowString((uint8_t)(x + integer_digits * 6U), y, (const uint8_t *)".");
    OLED_ShowNumber((uint8_t)(x + integer_digits * 6U + 6U), y, number % scale, fraction_digits,
                    12U);
}

/* 按当前遍历顺序复制位图，调用者须保证边界及数据长度有效。 */
void OLED_DrawBMP(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, const uint8_t *bitmap)
{
    uint8_t x;
    uint8_t y;
    uint16_t index = 0U;

    for (y = y0; y < y1; y++)
    {
        for (x = x0; x < x1; x++)
            OLED_GRAM[x][y / 8U] = bitmap[index++];
    }
}

/* 预留线阵传感器显示接口，当前为空实现。 */
void OLED_Show_CCD(void)
{
}

/* 预留电位器显示接口，当前为空实现。 */
void OLED_Show_POT(void)
{
}

/* 复位屏幕、配置控制器并清空显存。 */
/* 初始化显示并等待复位延时，应在启动阶段调用。 */
void OLED_Init(void)
{
    OLED_Port_Init();
    OLED_RST_Clr();
    HAL_Delay(OLED_RESET_DELAY_MS);
    OLED_RST_Set();

    OLED_WR_Byte(0xAEU, OLED_CMD);
    OLED_WR_Byte(0xD5U, OLED_CMD);
    OLED_WR_Byte(80U, OLED_CMD);
    OLED_WR_Byte(0xA8U, OLED_CMD);
    OLED_WR_Byte(0x3FU, OLED_CMD);
    OLED_WR_Byte(0xD3U, OLED_CMD);
    OLED_WR_Byte(0x00U, OLED_CMD);
    OLED_WR_Byte(0x40U, OLED_CMD);
    OLED_WR_Byte(0x8DU, OLED_CMD);
    OLED_WR_Byte(0x14U, OLED_CMD);
    OLED_WR_Byte(0x20U, OLED_CMD);
    OLED_WR_Byte(0x02U, OLED_CMD);
    OLED_WR_Byte(0xA1U, OLED_CMD);
    OLED_WR_Byte(0xC0U, OLED_CMD);
    OLED_WR_Byte(0xDAU, OLED_CMD);
    OLED_WR_Byte(0x12U, OLED_CMD);
    OLED_WR_Byte(0x81U, OLED_CMD);
    OLED_WR_Byte(0xEFU, OLED_CMD);
    OLED_WR_Byte(0xD9U, OLED_CMD);
    OLED_WR_Byte(0xF1U, OLED_CMD);
    OLED_WR_Byte(0xDBU, OLED_CMD);
    OLED_WR_Byte(0x30U, OLED_CMD);
    OLED_WR_Byte(0xA4U, OLED_CMD);
    OLED_WR_Byte(0xA6U, OLED_CMD);
    OLED_WR_Byte(0xAFU, OLED_CMD);
    OLED_Clear();
}
