#include "app_ui.h"
#include "bsp_ili9341_lcd.h"
#include "bsp_rtc.h"
#include "bsp_tpad.h"
#include "bsp_xpt2046.h"
#include "app_font.h"

/* ==========================================================================
 * 直接写屏的双页面仪表盘（240 x 320，RGB565）
 *
 * 五个页面内容互不重复：
 *   PAGE 1「科技首页」    ：HUD 雷达环、芯片图标、信号波形屏保画面
 *   PAGE 2「时间 + 环境」：当前时间/日期 + DHT11 温湿度大数字
 *   PAGE 3「系统状态」    ：LED / BEEP / CMD / KEY + 板卡信息
 *   PAGE 4「操作指南」    ：串口命令表 + 按键/电容键操作说明
 *   PAGE 5「计步器」      ：MPU6050 步数大数字、目标进度、步频、加速度、状态
 *
 * 翻页由电容按键 TPAD1（PA1 / TIM5_CH2）或电阻触摸屏 XPT2046 轻触触发，
 * 触发一次翻一页；页面不会自动循环，不操作永远停在当前页。
 * 时钟来自 STM32 内部 RTC（LSE 32.768kHz，后备电池保持），显示北京时间。
 * ========================================================================== */

/* RGB565 配色 */
#define C_BG        0x0884U
#define C_HEAD_TOP  0x1107U
#define C_CARD      0x10E6U
#define C_BORDER    0x21ABU
#define C_ACCENT    0x3DFFU
#define C_TEXT      0xF7BFU
#define C_MUTED     0x8D17U
#define C_GREEN     0x262BU
#define C_AMBER     0xF4E1U
#define C_RED       0xEA28U
#define C_SLATE     0x320AU
#define C_WHITE     0xFFFFU

/* 首页科技配色（深空 HUD 风格，T_ 前缀避免与公共配色宏冲突） */
#define T_BG_TOP    0x0042U   /* #050B16 */
#define T_BG_MID    0x08C5U   /* #0A1A2C */
#define T_BG_BOT    0x0021U   /* #03070F */
#define T_GRID      0x08E5U   /* #0B1C2E */
#define T_GRID_HI   0x1189U   /* #16324C */
#define T_PANEL     0x08A4U   /* #081522 */
#define T_PANEL_HI  0x0906U   /* #0C2235 */
#define T_CYAN      0x269DU   /* #22D3EE */
#define T_CYAN_DIM  0x1371U   /* #156F8A */
#define T_WHITE     0xE79FU   /* #E6F1FF */
#define T_DIM       0x5C13U   /* #5C829C */
#define T_SLATE     0x224CU   /* #244A63 */
#define T_GREEN     0x3693U   /* #34D399 */

static const uint16_t s_led_colors[7] =
{
    0xEA28U, 0xFE62U, 0x262BU, 0x269DU, 0x3C1EU, 0xAADEU, 0xFFFFU
};

static const char *const s_week_names[7] =
{
    "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"
};

static const char *const s_page_labels[5] =
{
    "PAGE 1/5", "PAGE 2/5", "PAGE 3/5", "PAGE 4/5", "PAGE 5/5"
};

static UI_State_t s_prev;
static uint8_t    s_first = 1U;
static uint8_t    s_page  = 0U;       /* 0~4：科技首页/时间环境/系统状态/操作指南/计步器 */
static uint32_t   s_last_epoch = 0xFFFFFFFFUL;

/* ============================ 文字与格式化 ============================ */

static uint16_t UI_StrLen(const char *s)
{
    uint16_t n = 0U;
    while (s[n] != '\0')
    {
        n++;
    }
    return n;
}

static void UI_DrawText(int x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    uint16_t len = UI_StrLen(s);
    uint16_t i;
    uint8_t  row, ry, col, rx, ch, bits;
    uint16_t px;

    if (len == 0U)
    {
        return;
    }

    ILI9341_SetWindow((uint16_t)x, (uint16_t)y,
                      (uint16_t)(x + (int)len * 8 * (int)scale - 1),
                      (uint16_t)(y + 12 * (int)scale - 1));

    for (row = 0U; row < 12U; row++)
    {
        for (ry = 0U; ry < scale; ry++)
        {
            for (i = 0U; i < len; i++)
            {
                ch = (uint8_t)s[i];
                if ((ch < 0x20U) || (ch > 0x7EU))
                {
                    ch = (uint8_t)'?';
                }
                bits = s_font8x12[ch - 0x20U][row];
                for (col = 0U; col < 8U; col++)
                {
                    px = ((bits & (uint8_t)(0x80U >> col)) != 0U) ? fg : bg;
                    for (rx = 0U; rx < scale; rx++)
                    {
                        macFSMC_ILI9341_RAM = px;
                    }
                }
            }
        }
    }
}

static void UI_DrawTextCenter(int cx, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    int w = (int)UI_StrLen(s) * 8 * (int)scale;
    UI_DrawText(cx - (w / 2), y, s, fg, bg, scale);
}

static void UI_DrawTextRight(int x1, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    int w = (int)UI_StrLen(s) * 8 * (int)scale;
    UI_DrawText(x1 + 1 - w, y, s, fg, bg, scale);
}

static void UI_Digit2(char *p, uint8_t v)
{
    p[0] = (char)('0' + (v / 10U));
    p[1] = (char)('0' + (v % 10U));
}

static void UI_FmtTime(char *buf, const RTC_DateTime_t *d)
{
    UI_Digit2(&buf[0], d->hour);
    buf[2] = ':';
    UI_Digit2(&buf[3], d->min);
    buf[5] = ':';
    UI_Digit2(&buf[6], d->sec);
    buf[8] = '\0';
}

static void UI_FmtDate(char *buf, const RTC_DateTime_t *d)
{
    uint16_t y = d->year;
    const char *w = s_week_names[d->week % 7U];
    uint8_t i;

    buf[0] = (char)('0' + (y / 1000U) % 10U);
    buf[1] = (char)('0' + (y / 100U) % 10U);
    buf[2] = (char)('0' + (y / 10U) % 10U);
    buf[3] = (char)('0' + (y % 10U));
    buf[4] = '-';
    UI_Digit2(&buf[5], d->month);
    buf[7] = '-';
    UI_Digit2(&buf[8], d->day);
    buf[10] = ' ';
    for (i = 0U; i < 3U; i++)
    {
        buf[11U + i] = w[i];
    }
    buf[14] = '\0';
}

/* 温度/湿度格式化成 "25.4" 或 "100" */
static void UI_FmtValue(char *buf, uint8_t v_int, uint8_t v_dec)
{
    if (v_int >= 100U)
    {
        buf[0] = '1'; buf[1] = '0'; buf[2] = '0'; buf[3] = '\0';
    }
    else if (v_int >= 10U)
    {
        buf[0] = (char)('0' + (v_int / 10U));
        buf[1] = (char)('0' + (v_int % 10U));
        buf[2] = '.';
        buf[3] = (char)('0' + v_dec);
        buf[4] = '\0';
    }
    else
    {
        buf[0] = (char)('0' + v_int);
        buf[1] = '.';
        buf[2] = (char)('0' + v_dec);
        buf[3] = '\0';
    }
}

/* ============================ 公共元素 ============================ */

static void UI_FmtSteps(char *buf, uint32_t steps)
{
    uint8_t i;
    if (steps > 999999UL)
    {
        steps = 999999UL;
    }
    for (i = 6U; i > 0U; i--)
    {
        buf[i - 1U] = (char)('0' + (steps % 10U));
        steps /= 10U;
    }
    buf[6] = '\0';
}

static void UI_FmtCadence(char *buf, uint16_t cadence)
{
    if (cadence > 999U)
    {
        cadence = 999U;
    }
    buf[0] = (char)('0' + (cadence / 100U));
    buf[1] = (char)('0' + ((cadence / 10U) % 10U));
    buf[2] = (char)('0' + (cadence % 10U));
    buf[3] = '\0';
}

static void UI_FmtAccelMg(char *buf, uint16_t mg)
{
    uint16_t g;
    uint16_t frac;
    if (mg > 9990U)
    {
        mg = 9990U;
    }
    g = (uint16_t)(mg / 1000U);
    frac = (uint16_t)((mg % 1000U) / 10U);
    buf[0] = (char)('0' + g);
    buf[1] = '.';
    buf[2] = (char)('0' + (frac / 10U));
    buf[3] = (char)('0' + (frac % 10U));
    buf[4] = '\0';
}

static void UI_DrawCard(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    ILI9341_FillRect(x0, y0, x1, y1, C_CARD);
    ILI9341_FillRect(x0, y0, x1, y0, C_BORDER);
    ILI9341_FillRect(x0, y1, x1, y1, C_BORDER);
    ILI9341_FillRect(x0, y0, x0, y1, C_BORDER);
    ILI9341_FillRect(x1, y0, x1, y1, C_BORDER);
}

static void UI_DrawHeader(void)
{
    ILI9341_FillRect(0U, 0U, 239U, 25U, C_HEAD_TOP);
    ILI9341_FillRect(0U, 26U, 239U, 27U, C_ACCENT);
    UI_DrawText(8, 7, "STM32 MONITOR", C_TEXT, C_HEAD_TOP, 1U);
    UI_DrawTextRight(231, 7, s_page_labels[s_page % 5U],
                     C_ACCENT, C_HEAD_TOP, 1U);
}

static void UI_DrawTouchButton(void)
{
    ILI9341_FillRect(8U, 270U, 231U, 288U, C_CARD);
    ILI9341_FillRect(8U, 270U, 231U, 270U, C_ACCENT);
    ILI9341_FillRect(8U, 288U, 231U, 288U, C_ACCENT);
    ILI9341_FillRect(8U, 270U, 8U, 288U, C_ACCENT);
    ILI9341_FillRect(231U, 270U, 231U, 288U, C_ACCENT);
    UI_DrawTextCenter(120, 274,
                      (s_page == 4U) ? "TPAD/TOUCH: BACK TO PAGE 1" : "TPAD/TOUCH: NEXT PAGE",
                      C_ACCENT, C_CARD, 1U);
}

/* ============================ 首页绘图辅助 ============================ */

static void UI_DrawVGradient(uint16_t y0, uint16_t y1, uint16_t c0, uint16_t c1)
{
    uint32_t r0 = (c0 >> 11) & 0x1FU;
    uint32_t g0 = (c0 >> 5) & 0x3FU;
    uint32_t b0 = c0 & 0x1FU;
    uint32_t r1 = (c1 >> 11) & 0x1FU;
    uint32_t g1 = (c1 >> 5) & 0x3FU;
    uint32_t b1 = c1 & 0x1FU;
    uint32_t n  = (y1 > y0) ? (uint32_t)(y1 - y0) : 1U;
    uint32_t t, y, color;

    for (y = (uint32_t)y0; y <= (uint32_t)y1; y++)
    {
        t = y - (uint32_t)y0;
        color = (((r0 * (n - t) + r1 * t) / n) << 11) |
                (((g0 * (n - t) + g1 * t) / n) << 5) |
                ((b0 * (n - t) + b1 * t) / n);
        ILI9341_FillRect(0U, (uint16_t)y, 239U, (uint16_t)y, (uint16_t)color);
    }
}

/* 画空心圆环（外半径 r_out，内半径 r_in） */
static void UI_DrawRing(int cx, int cy, int r_out, int r_in, uint16_t color)
{
    int dy, dxo, dxi;
    int32_t out2 = (int32_t)r_out * r_out;
    int32_t in2  = (int32_t)r_in * r_in;

    for (dy = -r_out; dy <= r_out; dy++)
    {
        dxo = 0;
        while (((int32_t)(dxo + 1) * (dxo + 1) + (int32_t)dy * dy) <= out2)
        {
            dxo++;
        }
        if ((r_in > 0) && (dy >= -r_in) && (dy <= r_in))
        {
            dxi = 0;
            while (((int32_t)(dxi + 1) * (dxi + 1) + (int32_t)dy * dy) <= in2)
            {
                dxi++;
            }
            if ((cx - dxo) <= (cx - dxi - 1))
            {
                ILI9341_FillRect((uint16_t)(cx - dxo), (uint16_t)(cy + dy),
                                 (uint16_t)(cx - dxi - 1), (uint16_t)(cy + dy), color);
            }
            if ((cx + dxi + 1) <= (cx + dxo))
            {
                ILI9341_FillRect((uint16_t)(cx + dxi + 1), (uint16_t)(cy + dy),
                                 (uint16_t)(cx + dxo), (uint16_t)(cy + dy), color);
            }
        }
        else
        {
            ILI9341_FillRect((uint16_t)(cx - dxo), (uint16_t)(cy + dy),
                             (uint16_t)(cx + dxo), (uint16_t)(cy + dy), color);
        }
    }
}

/* 画矩形边框（厚度 t） */
static void UI_DrawFrame(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t t, uint16_t color)
{
    ILI9341_FillRect(x0, y0, x1, (uint16_t)(y0 + t - 1U), color);
    ILI9341_FillRect(x0, (uint16_t)(y1 - t + 1U), x1, y1, color);
    ILI9341_FillRect(x0, (uint16_t)(y0 + t), (uint16_t)(x0 + t - 1U), (uint16_t)(y1 - t), color);
    ILI9341_FillRect((uint16_t)(x1 - t + 1U), (uint16_t)(y0 + t), x1, (uint16_t)(y1 - t), color);
}

static void UI_DrawLine(int x0, int y0, int x1, int y1, uint16_t color, uint8_t width)
{
    int dx, dy, sx, sy, err, e2;

    dx = x1 - x0;
    sx = (dx >= 0) ? 1 : -1;
    if (dx < 0) { dx = -dx; }

    dy = y1 - y0;
    sy = (dy >= 0) ? 1 : -1;
    if (dy < 0) { dy = -dy; }

    err = dx - dy;
    for (;;)
    {
        ILI9341_FillRect((uint16_t)x0, (uint16_t)y0,
                         (uint16_t)(x0 + (int)width - 1),
                         (uint16_t)(y0 + (int)width - 1), color);
        if ((x0 == x1) && (y0 == y1))
        {
            break;
        }
        e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx)  { err += dx; y0 += sy; }
    }
}

/* ============================ PAGE 1 科技感首页（HUD 屏保） ============================ */

static void UI_DrawHomeStatic(void)
{
    static const uint16_t wave[][2] =
    {
        { 20U, 262U }, { 40U, 262U }, { 46U, 254U }, { 52U, 270U },
        { 58U, 250U }, { 64U, 262U }, { 94U, 262U }, { 100U, 256U },
        { 106U, 268U }, { 112U, 252U }, { 118U, 262U }, { 146U, 262U },
        { 152U, 255U }, { 158U, 269U }, { 164U, 251U }, { 170U, 262U },
        { 198U, 262U }, { 204U, 256U }, { 210U, 268U }, { 216U, 262U }
    };
    static const uint16_t pins_y[3] = { 88U, 104U, 120U };
    static const uint16_t pins_x[3] = { 104U, 120U, 136U };
    uint16_t x, y;
    uint8_t i;
    int len;

    /* 深空渐变背景 */
    UI_DrawVGradient(26U, 140U, T_BG_TOP, T_BG_MID);
    UI_DrawVGradient(141U, 230U, T_BG_MID, T_BG_MID);
    UI_DrawVGradient(231U, 319U, T_BG_MID, T_BG_BOT);

    /* 淡淡的方格网 */
    for (x = 16U; x < 240U; x = (uint16_t)(x + 24U))
    {
        ILI9341_FillRect(x, 26U, x, 319U, T_GRID);
    }
    for (y = 38U; y < 320U; y = (uint16_t)(y + 24U))
    {
        ILI9341_FillRect(0U, y, 239U, y, T_GRID);
    }

    /* HUD 四角折线框 */
    ILI9341_FillRect(10U, 31U, 28U, 32U, T_CYAN_DIM);
    ILI9341_FillRect(10U, 31U, 11U, 49U, T_CYAN_DIM);
    ILI9341_FillRect(212U, 31U, 230U, 32U, T_CYAN_DIM);
    ILI9341_FillRect(229U, 31U, 230U, 49U, T_CYAN_DIM);
    ILI9341_FillRect(10U, 175U, 28U, 176U, T_CYAN_DIM);
    ILI9341_FillRect(10U, 158U, 11U, 176U, T_CYAN_DIM);
    ILI9341_FillRect(212U, 175U, 230U, 176U, T_CYAN_DIM);
    ILI9341_FillRect(229U, 158U, 230U, 176U, T_CYAN_DIM);

    /* 顶部状态文字 */
    UI_DrawText(20, 39, "SYS 01", T_CYAN, T_BG_TOP, 1U);
    UI_DrawTextRight(220, 39, "LINK OK", T_DIM, T_BG_TOP, 1U);
    ILI9341_FillRect(157U, 43U, 160U, 46U, T_GREEN);

    /* 底部状态文字 */
    UI_DrawText(24, 157, "FSMC", T_DIM, T_BG_MID, 1U);
    UI_DrawTextRight(216, 157, "RTC OK", T_DIM, T_BG_MID, 1U);
    ILI9341_FillRect(166U, 161U, 169U, 164U, T_CYAN);

    /* 两侧刻度尺 */
    for (y = 66U; y <= 142U; y = (uint16_t)(y + 6U))
    {
        len = (((y - 66U) % 18U) == 0U) ? 6 : 3;
        ILI9341_FillRect(18U, y, (uint16_t)(18 + len), y, T_GRID_HI);
        ILI9341_FillRect((uint16_t)(221 - len), y, 221U, y, T_GRID_HI);
    }
    ILI9341_FillRect(18U, 66U, 18U, 142U, T_GRID_HI);
    ILI9341_FillRect(221U, 66U, 221U, 142U, T_GRID_HI);

    /* 三圈雷达环 */
    UI_DrawRing(120, 104, 68, 66, T_CYAN_DIM);
    UI_DrawRing(120, 104, 58, 57, T_SLATE);
    UI_DrawRing(120, 104, 48, 46, T_CYAN);

    /* 环上刻度线 */
    UI_DrawLine(120, 36, 120, 45, T_CYAN, 2U);
    UI_DrawLine(120, 172, 120, 163, T_CYAN, 2U);
    UI_DrawLine(52, 104, 61, 104, T_CYAN, 2U);
    UI_DrawLine(188, 104, 179, 104, T_CYAN, 2U);
    UI_DrawLine(168, 152, 162, 146, T_CYAN_DIM, 1U);
    UI_DrawLine(72, 152, 78, 146, T_CYAN_DIM, 1U);
    UI_DrawLine(72, 56, 78, 62, T_CYAN_DIM, 1U);
    UI_DrawLine(168, 56, 162, 62, T_CYAN_DIM, 1U);

    /* 四个方向的亮点 */
    ILI9341_FillRect(119U, 36U, 121U, 38U, T_CYAN);
    ILI9341_FillRect(119U, 172U, 121U, 174U, T_CYAN);
    ILI9341_FillRect(51U, 104U, 53U, 106U, T_CYAN);
    ILI9341_FillRect(187U, 104U, 189U, 106U, T_CYAN);

    /* 芯片引脚 */
    for (i = 0U; i < 3U; i++)
    {
        UI_DrawLine(84, (int)pins_y[i], 94, (int)pins_y[i], T_CYAN_DIM, 2U);
        UI_DrawLine(146, (int)pins_y[i], 156, (int)pins_y[i], T_CYAN_DIM, 2U);
        UI_DrawLine((int)pins_x[i], 68, (int)pins_x[i], 78, T_CYAN_DIM, 2U);
        UI_DrawLine((int)pins_x[i], 130, (int)pins_x[i], 140, T_CYAN_DIM, 2U);
    }

    /* 芯片本体与 32 核心字样 */
    UI_DrawFrame(94U, 78U, 146U, 130U, 2U, T_CYAN);
    ILI9341_FillRect(98U, 82U, 142U, 126U, T_PANEL);
    UI_DrawFrame(102U, 86U, 138U, 122U, 1U, T_SLATE);
    UI_DrawTextCenter(120, 96, "32", T_CYAN, T_PANEL, 2U);

    /* 主标题 */
    UI_DrawTextCenter(120, 182, "CORE ONLINE", T_WHITE, T_BG_MID, 2U);

    /* 标题下划线装饰 */
    ILI9341_FillRect(64U, 209U, 114U, 209U, T_CYAN_DIM);
    ILI9341_FillRect(126U, 209U, 176U, 209U, T_CYAN_DIM);
    ILI9341_FillRect(118U, 207U, 122U, 211U, T_CYAN);

    /* 副标题 */
    UI_DrawTextCenter(120, 216, "STM32F103 // FREERTOS", T_DIM, T_BG_MID, 1U);

    /* 信号波形面板 */
    ILI9341_FillRect(12U, 232U, 227U, 276U, T_SLATE);
    ILI9341_FillRect(13U, 233U, 226U, 275U, T_PANEL);
    UI_DrawText(20, 237, "SIGNAL", T_DIM, T_PANEL, 1U);
    UI_DrawTextRight(221, 237, "LIVE", T_GREEN, T_PANEL, 1U);
    ILI9341_FillRect(181U, 241U, 184U, 244U, T_GREEN);
    for (i = 1U; i < (uint8_t)(sizeof(wave) / sizeof(wave[0])); i++)
    {
        UI_DrawLine((int)wave[i - 1U][0], (int)wave[i - 1U][1],
                    (int)wave[i][0], (int)wave[i][1], T_CYAN, 2U);
    }

    /* 底部翻页按钮 */
    ILI9341_FillRect(22U, 282U, 217U, 306U, T_PANEL_HI);
    UI_DrawFrame(22U, 282U, 217U, 306U, 1U, T_CYAN_DIM);
    ILI9341_FillRect(21U, 281U, 31U, 282U, T_CYAN);
    ILI9341_FillRect(21U, 281U, 22U, 291U, T_CYAN);
    ILI9341_FillRect(208U, 281U, 218U, 282U, T_CYAN);
    ILI9341_FillRect(217U, 281U, 218U, 291U, T_CYAN);
    ILI9341_FillRect(21U, 306U, 31U, 307U, T_CYAN);
    ILI9341_FillRect(21U, 298U, 22U, 307U, T_CYAN);
    ILI9341_FillRect(208U, 306U, 218U, 307U, T_CYAN);
    ILI9341_FillRect(217U, 298U, 218U, 307U, T_CYAN);
    UI_DrawTextCenter(120, 288, "TPAD/TOUCH // NEXT PAGE", T_CYAN, T_PANEL_HI, 1U);
}

/* ============================ PAGE 2 静态布局 ============================ */

static void UI_DrawPage1Static(void)
{
    /* ---- 当前时间卡片 ---- */
    UI_DrawCard(8U, 32U, 231U, 122U);
    ILI9341_FillRect(9U, 33U, 11U, 121U, C_ACCENT);
    UI_DrawText(16, 37, "LOCAL TIME (UTC+8)", C_ACCENT, C_CARD, 1U);

    /* ---- DHT11 温湿度卡片 ---- */
    UI_DrawCard(8U, 128U, 231U, 243U);
    ILI9341_FillRect(9U, 129U, 11U, 242U, C_ACCENT);
    UI_DrawText(16, 133, "DHT11 ENVIRONMENT", C_ACCENT, C_CARD, 1U);
    ILI9341_FillRect(16U, 149U, 223U, 149U, C_BORDER);

    UI_DrawTextCenter(64, 153, "TEMPERATURE", C_MUTED, C_CARD, 1U);
    UI_DrawTextCenter(176, 153, "HUMIDITY", C_MUTED, C_CARD, 1U);
    UI_DrawTextCenter(64, 208, "C", C_MUTED, C_CARD, 1U);
    UI_DrawTextCenter(176, 208, "%RH", C_MUTED, C_CARD, 1U);

    /* ---- 电容按键翻页按钮 ---- */
    UI_DrawTouchButton();
}

/* ============================ PAGE 2 静态布局 ============================ */

static void UI_DrawPage2Static(void)
{
    uint8_t i;

    /* ---- 系统状态卡片 ---- */
    UI_DrawCard(8U, 32U, 231U, 156U);
    ILI9341_FillRect(9U, 33U, 11U, 155U, C_ACCENT);
    UI_DrawText(16, 37, "SYSTEM STATUS", C_ACCENT, C_CARD, 1U);
    ILI9341_FillRect(16U, 52U, 223U, 52U, C_BORDER);

    UI_DrawText(16, 57, "LED", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 84, "BEEP", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 111, "CMD", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 138, "KEY", C_MUTED, C_CARD, 1U);

    ILI9341_FillRect(16U, 75U, 223U, 75U, C_BORDER);
    ILI9341_FillRect(16U, 102U, 223U, 102U, C_BORDER);
    ILI9341_FillRect(16U, 129U, 223U, 129U, C_BORDER);

    /* ---- 板卡信息卡片 ---- */
    UI_DrawCard(8U, 162U, 231U, 256U);
    ILI9341_FillRect(9U, 163U, 11U, 255U, C_ACCENT);
    UI_DrawText(16, 167, "BOARD INFO", C_ACCENT, C_CARD, 1U);
    ILI9341_FillRect(16U, 182U, 223U, 182U, C_BORDER);

    UI_DrawText(16, 188, "MCU:  STM32F103VET6", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 204, "LCD:  ILI9341 240x320", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 220, "TOUCH: XPT2046", C_MUTED, C_CARD, 1U);
    UI_DrawText(16, 236, "RTOS: FreeRTOS V11", C_MUTED, C_CARD, 1U);

    UI_DrawTouchButton();

    /* 七色灯色块（静态底图，动态高亮由 UI_RedrawLED 负责） */
    for (i = 0U; i < 7U; i++)
    {
        uint16_t x = (uint16_t)(108U + i * 17U);
        ILI9341_FillRect(x, 56U, (uint16_t)(x + 13U), 69U, C_SLATE);
    }
}

/* ============================ PAGE 3 静态布局 ============================ */

static void UI_DrawPage3Static(void)
{
    static const char *const keys[5] =
    {
        "1", "2", "3", "4", "0"
    };
    static const char *const cmds[5] =
    {
        "LED ON  (7 COLORS)", "LED OFF", "SOS BEEP ON", "BEEP OFF", "ALL OFF"
    };
    static const char *const guides[4] =
    {
        "K1 SHORT : SOS ON/OFF",
        "K1 LONG1S: LCD BACKLIGHT",
        "K2 SHORT : LED 7-COLOR",
        "TPAD/TOUCH: SWITCH PAGE"
    };
    uint8_t i;

    /* ---- 串口命令卡片 ---- */
    UI_DrawCard(8U, 32U, 231U, 162U);
    ILI9341_FillRect(9U, 33U, 11U, 161U, C_ACCENT);
    UI_DrawText(16, 37, "UART COMMANDS", C_ACCENT, C_CARD, 1U);
    UI_DrawTextRight(223, 37, "115200 8N1", C_MUTED, C_CARD, 1U);
    ILI9341_FillRect(16U, 53U, 223U, 53U, C_BORDER);

    for (i = 0U; i < 5U; i++)
    {
        uint16_t y = (uint16_t)(60U + i * 20U);
        if (i > 0U)
        {
            ILI9341_FillRect(16U, (uint16_t)(y - 6U), 223U, (uint16_t)(y - 6U), C_BORDER);
        }
        UI_DrawText(24, (int)y, keys[i], C_ACCENT, C_CARD, 1U);
        UI_DrawText(64, (int)y, cmds[i], C_TEXT, C_CARD, 1U);
    }

    /* ---- 按键操作指南卡片 ---- */
    UI_DrawCard(8U, 168U, 231U, 256U);
    ILI9341_FillRect(9U, 169U, 11U, 255U, C_ACCENT);
    UI_DrawText(16, 173, "KEY GUIDE", C_ACCENT, C_CARD, 1U);
    ILI9341_FillRect(16U, 187U, 223U, 187U, C_BORDER);

    for (i = 0U; i < 4U; i++)
    {
        UI_DrawText(16, 192 + (int)i * 16, guides[i], C_TEXT, C_CARD, 1U);
    }

    UI_DrawTouchButton();
}

/* ============================ PAGE 5 计步器静态布局 ============================ */

static void UI_DrawPage4Static(void)
{
    /* ---- 步数主卡片 ---- */
    UI_DrawCard(8U, 32U, 231U, 168U);
    ILI9341_FillRect(9U, 33U, 11U, 167U, C_ACCENT);
    UI_DrawText(16, 37, "PEDOMETER", C_ACCENT, C_CARD, 1U);
    UI_DrawTextRight(223, 37, "MPU6050", C_MUTED, C_CARD, 1U);
    ILI9341_FillRect(16U, 52U, 223U, 52U, C_BORDER);
    UI_DrawTextCenter(120, 102, "STEPS", C_ACCENT, C_CARD, 2U);

    /* ---- 步频 + 加速度卡片 ---- */
    UI_DrawCard(8U, 174U, 231U, 224U);
    ILI9341_FillRect(9U, 175U, 11U, 223U, C_ACCENT);
    ILI9341_FillRect(120U, 180U, 120U, 218U, C_BORDER);
    UI_DrawTextCenter(66, 180, "CADENCE/SPM", C_MUTED, C_CARD, 1U);
    UI_DrawTextCenter(174, 180, "ACCEL (g)", C_MUTED, C_CARD, 1U);

    /* ---- 传感器状态卡片 ---- */
    UI_DrawCard(8U, 230U, 231U, 258U);
    ILI9341_FillRect(9U, 231U, 11U, 257U, C_ACCENT);

    UI_DrawTouchButton();
}

/* ============================ 动态区域 ============================ */

static void UI_RedrawTimeCard(const RTC_DateTime_t *dt)
{
    char tbuf[10];
    char dbuf[16];

    UI_FmtTime(tbuf, dt);
    UI_FmtDate(dbuf, dt);

    ILI9341_FillRect(16U, 54U, 223U, 93U, C_CARD);
    UI_DrawTextCenter(120, 56, tbuf, C_TEXT, C_CARD, 3U);

    ILI9341_FillRect(16U, 96U, 223U, 113U, C_CARD);
    UI_DrawTextCenter(120, 98, dbuf, C_MUTED, C_CARD, 1U);
}

static void UI_RedrawDHT(const UI_State_t *st)
{
    char        tbuf[8];
    char        hbuf[8];
    const char *state_txt;
    const char *line_txt;
    uint16_t    state_col;
    uint16_t    line_col;

    if (st->dht_has != 0U)
    {
        UI_FmtValue(tbuf, st->temp_int, st->temp_dec);
        UI_FmtValue(hbuf, st->humi_int, st->humi_dec);
    }
    else
    {
        tbuf[0] = '-'; tbuf[1] = '-'; tbuf[2] = '.'; tbuf[3] = '-'; tbuf[4] = '\0';
        hbuf[0] = '-'; hbuf[1] = '-'; hbuf[2] = '.'; hbuf[3] = '-'; hbuf[4] = '\0';
    }

    if (st->dht_has == 0U)
    {
        state_txt = "WAIT";
        state_col = C_AMBER;
        line_txt  = "WAITING FOR DHT11 ...";
        line_col  = C_AMBER;
    }
    else if (st->dht_ok != 0U)
    {
        state_txt = "OK";
        state_col = C_GREEN;
        line_txt  = "SENSOR OK - 1s UPDATE";
        line_col  = C_GREEN;
    }
    else
    {
        state_txt = "ERR";
        state_col = C_RED;
        line_txt  = "READ FAIL - LAST VALUE";
        line_col  = C_RED;
    }

    /* 温湿度大数字 */
    ILI9341_FillRect(12U, 166U, 116U, 205U, C_CARD);
    ILI9341_FillRect(124U, 166U, 228U, 205U, C_CARD);
    UI_DrawTextCenter(64, 168, tbuf, C_TEXT, C_CARD, 3U);
    UI_DrawTextCenter(176, 168, hbuf, C_TEXT, C_CARD, 3U);

    /* 右上角状态标签 + 圆点 */
    ILI9341_FillRect(164U, 133U, 209U, 144U, C_CARD);
    ILI9341_FillRect(213U, 133U, 225U, 144U, C_CARD);
    UI_DrawTextRight(209, 133, state_txt, state_col, C_CARD, 1U);
    ILI9341_FillRect(215U, 135U, 222U, 142U, state_col);

    /* 底部状态说明 */
    ILI9341_FillRect(16U, 223U, 223U, 238U, C_CARD);
    UI_DrawTextCenter(120, 225, line_txt, line_col, C_CARD, 1U);
}

static void UI_RedrawLED(const UI_State_t *st)
{
    uint8_t  i;
    uint8_t  active;
    uint16_t x;
    uint16_t col;

    /* 开关状态文字 */
    ILI9341_FillRect(60U, 57U, 100U, 68U, C_CARD);
    UI_DrawText(60, 57, (st->led_on != 0U) ? "ON" : "OFF",
                (st->led_on != 0U) ? C_TEXT : C_MUTED, C_CARD, 1U);

    /* 七色色块：开灯时显示七色并高亮当前颜色，关灯时全部置灰 */
    ILI9341_FillRect(104U, 54U, 225U, 71U, C_CARD);
    active = (uint8_t)(st->led_idx % 7U);

    for (i = 0U; i < 7U; i++)
    {
        x = (uint16_t)(108U + i * 17U);
        col = (st->led_on != 0U) ? s_led_colors[i] : C_SLATE;
        ILI9341_FillRect(x, 56U, (uint16_t)(x + 13U), 69U, col);

        if ((st->led_on != 0U) && (i == active))
        {
            ILI9341_FillRect((uint16_t)(x - 1U), 55U, (uint16_t)(x + 14U), 55U, C_WHITE);
            ILI9341_FillRect((uint16_t)(x - 1U), 70U, (uint16_t)(x + 14U), 70U, C_WHITE);
            ILI9341_FillRect((uint16_t)(x - 1U), 55U, (uint16_t)(x - 1U), 70U, C_WHITE);
            ILI9341_FillRect((uint16_t)(x + 14U), 55U, (uint16_t)(x + 14U), 70U, C_WHITE);
        }
    }
}

static void UI_RedrawBeep(const UI_State_t *st)
{
    ILI9341_FillRect(60U, 84U, 223U, 95U, C_CARD);
    UI_DrawText(60, 84, (st->beep_on != 0U) ? "SOS PLAYING" : "IDLE",
                (st->beep_on != 0U) ? C_AMBER : C_MUTED, C_CARD, 1U);
}

static void UI_RedrawCmd(const UI_State_t *st)
{
    const char *txt;
    uint16_t    col;

    switch (st->last_cmd)
    {
        case '1': txt = "1 - LED ON";   col = C_ACCENT; break;
        case '2': txt = "2 - LED OFF";  col = C_ACCENT; break;
        case '3': txt = "3 - SOS ON";   col = C_ACCENT; break;
        case '4': txt = "4 - BEEP OFF"; col = C_ACCENT; break;
        case '0': txt = "0 - ALL OFF";  col = C_ACCENT; break;
        default:  txt = "NONE";         col = C_MUTED;  break;
    }

    ILI9341_FillRect(60U, 111U, 223U, 122U, C_CARD);
    UI_DrawText(60, 111, txt, col, C_CARD, 1U);
}

static void UI_RedrawKey(const UI_State_t *st)
{
    const char *txt;
    uint16_t    col;

    switch (st->key_last)
    {
        case 1:  txt = "KEY1 - SOS"; col = C_TEXT;  break;
        case 2:  txt = "KEY2 - LED"; col = C_TEXT;  break;
        case 3:  txt = "KEY1 - LCD"; col = C_TEXT;  break;
        default: txt = "NONE";       col = C_MUTED; break;
    }

    ILI9341_FillRect(60U, 138U, 223U, 149U, C_CARD);
    UI_DrawText(60, 138, txt, col, C_CARD, 1U);
}

static void UI_RedrawPedometerSteps(const UI_State_t *st)
{
    char     sbuf[8];
    char     pbuf[6];
    uint32_t pct;
    uint32_t w;

    UI_FmtSteps(sbuf, st->steps);
    pct = (st->steps * 100UL) / 10000UL;
    if (pct > 100UL)
    {
        pct = 100UL;
    }
    pbuf[0] = (char)('0' + (pct / 100UL));
    pbuf[1] = (char)('0' + ((pct / 10UL) % 10UL));
    pbuf[2] = (char)('0' + (pct % 10UL));
    pbuf[3] = '%';
    pbuf[4] = '\0';

    /* 六位步数大数字 */
    ILI9341_FillRect(16U, 56U, 223U, 99U, C_CARD);
    if (st->mpu_ok != 0U)
    {
        UI_DrawTextCenter(120, 60, sbuf, C_TEXT, C_CARD, 3U);
    }
    else
    {
        UI_DrawTextCenter(120, 60, "------", C_MUTED, C_CARD, 3U);
    }

    /* 目标进度文字与进度条 */
    ILI9341_FillRect(16U, 133U, 223U, 163U, C_CARD);
    UI_DrawText(16, 136, "GOAL 10000", C_MUTED, C_CARD, 1U);
    UI_DrawTextRight(223, 136, pbuf, C_ACCENT, C_CARD, 1U);

    ILI9341_FillRect(16U, 152U, 223U, 162U, C_SLATE);
    w = (st->steps * 204UL) / 10000UL;
    if (w > 204UL)
    {
        w = 204UL;
    }
    if ((w > 0UL) && (st->mpu_ok != 0U))
    {
        ILI9341_FillRect(18U, 154U, (uint16_t)(18UL + w - 1UL), 160U, C_ACCENT);
    }
}

static void UI_RedrawPedometerInfo(const UI_State_t *st)
{
    char        cbuf[4];
    char        abuf[6];
    const char *act_txt;
    uint16_t    act_col;
    const char *stat_txt;
    uint16_t    stat_col;

    if (st->mpu_ok != 0U)
    {
        UI_FmtCadence(cbuf, st->cadence);
        UI_FmtAccelMg(abuf, st->accel_mg);
        stat_txt = "MPU6050 ONLINE";
        stat_col = C_GREEN;
    }
    else
    {
        cbuf[0] = '-'; cbuf[1] = '-'; cbuf[2] = '-'; cbuf[3] = '\0';
        abuf[0] = '-'; abuf[1] = '.'; abuf[2] = '-'; abuf[3] = '-'; abuf[4] = '\0';
        stat_txt = "MPU6050 OFFLINE";
        stat_col = C_RED;
    }

    if (st->mpu_ok == 0U)
    {
        act_txt = "--";
        act_col = C_MUTED;
    }
    else if (st->activity == 2U)
    {
        act_txt = "RUNNING";
        act_col = C_AMBER;
    }
    else if (st->activity == 1U)
    {
        act_txt = "WALKING";
        act_col = C_ACCENT;
    }
    else
    {
        act_txt = "IDLE";
        act_col = C_MUTED;
    }

    /* 步频、合加速度数值 */
    ILI9341_FillRect(16U, 194U, 118U, 221U, C_CARD);
    UI_DrawTextCenter(66, 196, cbuf, C_TEXT, C_CARD, 2U);

    ILI9341_FillRect(122U, 194U, 223U, 221U, C_CARD);
    UI_DrawTextCenter(174, 196, abuf, C_TEXT, C_CARD, 2U);

    /* 传感器状态 + 运动状态 */
    ILI9341_FillRect(16U, 235U, 223U, 252U, C_CARD);
    ILI9341_FillRect(18U, 240U, 25U, 247U, stat_col);
    UI_DrawText(30, 238, stat_txt, stat_col, C_CARD, 1U);
    UI_DrawTextRight(223, 238, act_txt, act_col, C_CARD, 1U);
}

static void UI_RedrawPedometer(const UI_State_t *st)
{
    UI_RedrawPedometerSteps(st);
    UI_RedrawPedometerInfo(st);
}

static void UI_DrawPageStatic(void)
{
    if (s_page == 0U)
    {
        UI_DrawHomeStatic();
    }
    else if (s_page == 1U)
    {
        UI_DrawPage1Static();
    }
    else if (s_page == 2U)
    {
        UI_DrawPage2Static();
    }
    else if (s_page == 3U)
    {
        UI_DrawPage3Static();
    }
    else
    {
        UI_DrawPage4Static();
    }
}

/* ============================ 刷新入口 ============================ */

static void UI_Refresh(void)
{
    UI_State_t      cur;
    RTC_DateTime_t  dt;
    uint32_t        epoch;
    uint8_t         dht_chg;
    uint8_t         led_chg;
    uint8_t         beep_chg;
    uint8_t         cmd_chg;
    uint8_t         key_chg;
    uint8_t         clock_chg;
    uint8_t         ped_step_chg;
    uint8_t         ped_info_chg;

    taskENTER_CRITICAL();
    cur.temp_int  = g_ui.temp_int;
    cur.temp_dec  = g_ui.temp_dec;
    cur.humi_int  = g_ui.humi_int;
    cur.humi_dec  = g_ui.humi_dec;
    cur.dht_ok    = g_ui.dht_ok;
    cur.dht_has   = g_ui.dht_has;
    cur.led_on    = g_ui.led_on;
    cur.led_idx   = g_ui.led_idx;
    cur.beep_on   = g_ui.beep_on;
    cur.last_cmd  = g_ui.last_cmd;
    cur.key_last  = g_ui.key_last;
    cur.screen_on = g_ui.screen_on;
    cur.mpu_ok    = g_ui.mpu_ok;
    cur.activity  = g_ui.activity;
    cur.cadence   = g_ui.cadence;
    cur.accel_mg  = g_ui.accel_mg;
    cur.steps     = g_ui.steps;
    taskEXIT_CRITICAL();

    RTC_GetDateTime(&dt, &epoch);
    clock_chg = (uint8_t)(epoch != s_last_epoch);

    if (s_first != 0U)
    {
        ILI9341_FillScreen(C_BG);
        UI_DrawHeader();
        UI_DrawPageStatic();

        if (s_page == 1U)
        {
            UI_RedrawTimeCard(&dt);
            UI_RedrawDHT(&cur);
        }
        else if (s_page == 2U)
        {
            UI_RedrawLED(&cur);
            UI_RedrawBeep(&cur);
            UI_RedrawCmd(&cur);
            UI_RedrawKey(&cur);
        }
        else if (s_page == 4U)
        {
            UI_RedrawPedometer(&cur);
        }
        s_first = 0U;
    }
    else if (s_page == 1U)
    {
        if (clock_chg != 0U)
        {
            UI_RedrawTimeCard(&dt);
        }

        dht_chg = (uint8_t)((cur.temp_int != s_prev.temp_int) ||
                            (cur.temp_dec != s_prev.temp_dec) ||
                            (cur.humi_int != s_prev.humi_int) ||
                            (cur.humi_dec != s_prev.humi_dec) ||
                            (cur.dht_ok   != s_prev.dht_ok)   ||
                            (cur.dht_has  != s_prev.dht_has));
        if (dht_chg != 0U)
        {
            UI_RedrawDHT(&cur);
        }
    }
    else if (s_page == 2U)
    {
        led_chg  = (uint8_t)((cur.led_on != s_prev.led_on) || (cur.led_idx != s_prev.led_idx));
        beep_chg = (uint8_t)(cur.beep_on != s_prev.beep_on);
        cmd_chg  = (uint8_t)(cur.last_cmd != s_prev.last_cmd);
        key_chg  = (uint8_t)(cur.key_last != s_prev.key_last);

        if (led_chg  != 0U) { UI_RedrawLED(&cur);  }
        if (beep_chg != 0U) { UI_RedrawBeep(&cur); }
        if (cmd_chg  != 0U) { UI_RedrawCmd(&cur);  }
        if (key_chg  != 0U) { UI_RedrawKey(&cur);  }
    }
    else if (s_page == 4U)
    {
        ped_step_chg = (uint8_t)((cur.steps != s_prev.steps) ||
                                 (cur.mpu_ok != s_prev.mpu_ok));
        ped_info_chg = (uint8_t)((cur.steps != s_prev.steps) ||
                                 (cur.cadence != s_prev.cadence) ||
                                 (cur.accel_mg != s_prev.accel_mg) ||
                                 (cur.mpu_ok != s_prev.mpu_ok) ||
                                 (cur.activity != s_prev.activity));
        if (ped_step_chg != 0U) { UI_RedrawPedometerSteps(&cur); }
        if (ped_info_chg != 0U) { UI_RedrawPedometerInfo(&cur);  }
    }
    /* PAGE 1 首页和 PAGE 4 说明页为静态画面，不需要定时刷新 */

    s_last_epoch = epoch;
    s_prev = cur;
}

void UI_ForceRefresh(void)
{
    s_first = 1U;
}

/* ============================ 界面任务 ============================ */

void GUI_Task(void *pvParameters)
{
    uint8_t  screen_on = 1U;
    uint16_t tick = 0U;

    (void)pvParameters;

    ILI9341_Init();        /* LCD: GPIO/FSMC/面板初始化 + 颜色自检 */
    RTC_Time_Init();       /* RTC: LSE 32.768kHz + 后备电池 + 北京时间 */
    TPAD_Init();           /* 电容按键 TPAD1: PA1 / TIM5_CH2 输入捕获 */
    XPT2046_Init();        /* 电阻触摸屏 XPT2046: PENIRQ 中断脚检测轻触 */

    UI_ForceRefresh();
    UI_Refresh();          /* 首次完整绘制 PAGE 1（科技首页） */

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
        tick++;

        /* ---- 远程命令翻页（手机 MQTT 下发 page1~page5 / next） ---- */
        {
            uint8_t req = g_ui.page_req;
            if (req != 0xFFU)
            {
                g_ui.page_req = 0xFFU;
                if (req == 0xFEU)
                {
                    s_page++;
                    if (s_page >= 5U)
                    {
                        s_page = 0U;
                    }
                    s_first = 1U;
                }
                else if (req < 5U)
                {
                    s_page = req;
                    s_first = 1U;
                }
                if ((g_ui.screen_on != 0U) && (s_first != 0U))
                {
                    UI_Refresh();
                }
            }
        }

        /* ---- 翻页：电容按键 TPAD1 或触摸屏 XPT2046 轻触，一次只翻一页 ---- */
        {
            uint8_t flip_req = 0U;

            if (XPT2046_Scan() != 0U)          /* 每 20ms 检测一次触摸屏 */
            {
                flip_req = 1U;
            }
            if ((tick % 3U) == 0U)             /* 每 60ms 检测一次电容按键 */
            {
                if (TPAD_Scan() != 0U)
                {
                    flip_req = 1U;
                }
            }
            if ((flip_req != 0U) && (g_ui.screen_on != 0U))
            {
                s_page++;
                if (s_page >= 5U)
                {
                    s_page = 0U;
                }
                s_first = 1U;
                UI_Refresh();
            }
        }

        /* ---- 背光开关（KEY1 长按 1s 控制） ---- */
        if (g_ui.screen_on != screen_on)
        {
            screen_on = g_ui.screen_on;
            ILI9341_BackLed_Control(screen_on);
            if (screen_on != 0U)
            {
                UI_ForceRefresh();
                UI_Refresh();
            }
        }

        /* ---- 每 100ms 刷新一次当前页动态内容 ---- */
        if ((tick % 5U) == 0U)
        {
            if (screen_on != 0U)
            {
                UI_Refresh();
            }
        }
    }
}
