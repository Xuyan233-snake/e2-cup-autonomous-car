/* PROJECT_COMMENT_SYNC
 * OLED drawing and page rendering / OLED 绘图与页面刷新.
 * Keep hardware setup in CubeMX/HAL and keep application timing visible here.
 * 硬件配置由 CubeMX/HAL 负责，应用层时序和数据流在本文件中保持清晰。
 */

#include "oled.h"

#include "main.h"
#include "oled_port.h"
#include "oledfont.h"

#include <string.h>

uint8_t OLED_GRAM[OLED_WIDTH][8];

/* 计算无符号整数幂，供数字拆位使用，调用者需保证结果不溢出。 */
static uint32_t oled_pow(uint8_t base, uint8_t exponent)
{
    uint32_t result = 1U;

    while (exponent-- != 0U)
        result *= base;
    return result;
}

/* OLED_REFRESH_COMMENT_SYNC
 * Transfer the complete framebuffer to the panel.
 * 将完整显存缓冲区发送到 OLED 面板。
 */
/* 将完整显存的八页数据同步发送到屏幕，不宜在控制中断中调用。 */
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

/* 仅发送显存的前两页数据到屏幕。 */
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

/* OLED_BYTE_COMMENT_SYNC
 * Send one command or data byte through the GPIO bit-bang port.
 * 通过 GPIO 模拟接口发送一个命令字节或数据字节。
 */
/* 通过 GPIO 串行发送一个字节；command 为零发送命令，否则发送数据。 */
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

/* 开启 OLED 电荷泵和显示输出。 */
void OLED_Display_On(void)
{
    OLED_WR_Byte(0x8DU, OLED_CMD);
    OLED_WR_Byte(0x14U, OLED_CMD);
    OLED_WR_Byte(0xAFU, OLED_CMD);
}

/* 关闭 OLED 电荷泵和显示输出。 */
void OLED_Display_Off(void)
{
    OLED_WR_Byte(0x8DU, OLED_CMD);
    OLED_WR_Byte(0x10U, OLED_CMD);
    OLED_WR_Byte(0xAEU, OLED_CMD);
}

/* 清空显存并立即刷新屏幕。 */
void OLED_Clear(void)
{
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    OLED_Refresh_Gram();
}

/* 修改显存中的单个像素，value 非零点亮、零熄灭；越界坐标忽略，需另行刷新。 */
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

/* 从 (x, y) 开始沿 y 方向连续绘制八个像素，只修改显存。 */
void OLED_DrawPoint_Shu(uint8_t x, uint8_t y, uint8_t value)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
        OLED_DrawPoint(x, (uint8_t)(y + i), value);
}

/* 将 ASCII 字符写入显存；size 应为 12 或 16，mode 为 1 正常显示、0 反色。 */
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

/* 按指定长度绘制无符号十进制整数，前导零显示为空格；size 为 12 或 16，需另行刷新。 */
void OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t number,
                     uint8_t length, uint8_t size)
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
        OLED_ShowChar((uint8_t)(x + size / 2U * i), y,
                      (uint8_t)('0' + digit), size, 1U);
    }
}

/* OLED_TEXT_COMMENT_SYNC
 * Render an ASCII string into the framebuffer; refresh is explicit.
 * 将 ASCII 字符串绘制到显存，实际刷屏由显式刷新函数完成。
 */
/* 以 12 像素字高绘制零结尾 ASCII 字符串；超出底部时清屏回到起点，通常需另行刷新。 */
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

/* 以 16 像素字高绘制零结尾 ASCII 字符串；超出底部时清屏回到起点，通常需另行刷新。 */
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

/* 按两个字节的字库索引查找并绘制一个 16 点阵字符；未找到时不绘制。 */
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
                OLED_DrawPoint((uint8_t)(x + (row % 2U) * 8U + bit),
                               (uint8_t)(y + row / 2U), (data & (0x80U >> bit)) != 0U);
        }
        break;
    }
}

/* 按两个字节的字库索引查找并绘制一个 12 点阵字符；未找到时不绘制。 */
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
                OLED_DrawPoint((uint8_t)(x + (row % 2U) * 8U + bit),
                               (uint8_t)(y + row / 2U), (data & (0x80U >> bit)) != 0U);
        }
        break;
    }
}

/* 按每字符两字节读取零结尾字符串，绘制 16 点阵汉字并自动换行；编码须与字库一致。 */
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

/* 按每字符两字节读取零结尾字符串，绘制 12 点阵汉字并自动换行；编码须与字库一致。 */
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

/* 直接设置屏幕写入位置；x 为列地址，y 为页地址而非像素纵坐标。 */
void OLED_Set_Pos(uint8_t x, uint8_t y)
{
    OLED_WR_Byte((uint8_t)(0xB0U + y), OLED_CMD);
    OLED_WR_Byte((uint8_t)(((x & 0xF0U) >> 4U) | 0x10U), OLED_CMD);
    OLED_WR_Byte((uint8_t)(x & 0x0FU), OLED_CMD);
}

/* 按指定整数位和小数位绘制浮点数，负数显示负号，缩放后四舍五入；需另行刷新。 */
void oled_showfloat(float value, uint8_t x, uint8_t y,
                    uint8_t integer_digits, uint8_t fraction_digits)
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
    OLED_ShowNumber((uint8_t)(x + integer_digits * 6U + 6U), y,
                    number % scale, fraction_digits, 12U);
}

/* 按现有循环顺序将位图字节写入显存；调用者需保证坐标和数据长度有效，需另行刷新。 */
void OLED_DrawBMP(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1,
                  const uint8_t *bitmap)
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

/* 预留 CCD 显示接口，当前为空实现。 */
void OLED_Show_CCD(void)
{
}

/* 预留电位器显示接口，当前为空实现。 */
void OLED_Show_POT(void)
{
}

/* OLED_INIT_COMMENT_SYNC
 * Reset the panel, configure its controller and clear the framebuffer.
 * 复位 OLED、配置控制器并清空显存。
 */
/* 复位并配置 OLED 控制器，最后清屏；含 100ms 延时，应在初始化阶段调用。 */
void OLED_Init(void)
{
    OLED_Port_Init();
    OLED_RST_Clr();
    HAL_Delay(100U);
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
