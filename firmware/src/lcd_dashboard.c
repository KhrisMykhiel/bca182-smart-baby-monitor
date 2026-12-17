#include "lcd_dashboard.h"
#include "alert_manager.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* --- Exact RT-Spark Onboard ST7789V3 Hardware Config (from working lab6) --- */
#define LCD_W               240U
#define LCD_H               240U

#define LCD_BL_PORT         GPIOF
#define LCD_BL_PIN          GPIO_PIN_9      /* Backlight: active HIGH */
#define LCD_RST_PORT        GPIOD
#define LCD_RST_PIN         GPIO_PIN_3      /* Hardware reset: active LOW pulse */

/* FSMC Bank 3 (NE3 = PG10, base 0x68000000), 8-bit 8080 bus, A18 (PD13) -> DCX */
#define LCD_REG             (*(volatile uint8_t *)0x6803FFFEU)  /* A18 = 0: CMD  */
#define LCD_RAM             (*(volatile uint8_t *)0x68040000U)  /* A18 = 1: DATA */

/* Synced to CRY_SCORE_TRIGGER in updated src/audio_cry.c */
#define CRY_UI_TRIGGER      32U

/* RGB565 Palette */
#define COL_BG              0x0841U         /* Deep midnight navy */
#define COL_CARD            0x18E3U         /* Dark slate card */
#define COL_BORDER          0x31A6U         /* Subtle card outline */
#define COL_TEXT            0xFFFFU         /* Crisp white */
#define COL_MUTED           0x9CD3U         /* Soft gray label */
#define COL_OK              0x0D68U         /* Emerald green */
#define COL_NIGHT           0x1953U         /* Indigo night header */
#define COL_WARN            0xFD20U         /* Amber warning */
#define COL_CRIT            0xE8E4U         /* Alarm red */
#define COL_CYAN            0x3E7FU         /* Accent cyan */
#define COL_BAR_BG          0x2945U         /* Gauge track */

typedef struct {
    char ch;
    uint8_t col[5];
} Glyph5x7_t;

static const Glyph5x7_t kFont5x7[] = {
    { ' ', {0x00, 0x00, 0x00, 0x00, 0x00} },
    { '!', {0x00, 0x00, 0x5F, 0x00, 0x00} },
    { '%', {0x23, 0x13, 0x08, 0x64, 0x62} },
    { '(', {0x00, 0x1C, 0x22, 0x41, 0x00} },
    { ')', {0x00, 0x41, 0x22, 0x1C, 0x00} },
    { '+', {0x08, 0x08, 0x3E, 0x08, 0x08} },
    { '-', {0x08, 0x08, 0x08, 0x08, 0x08} },
    { '.', {0x00, 0x60, 0x60, 0x00, 0x00} },
    { '/', {0x20, 0x10, 0x08, 0x04, 0x02} },
    { '0', {0x3E, 0x51, 0x49, 0x45, 0x3E} },
    { '1', {0x00, 0x42, 0x7F, 0x40, 0x00} },
    { '2', {0x42, 0x61, 0x51, 0x49, 0x46} },
    { '3', {0x21, 0x41, 0x45, 0x4B, 0x31} },
    { '4', {0x18, 0x14, 0x12, 0x7F, 0x10} },
    { '5', {0x27, 0x45, 0x45, 0x45, 0x39} },
    { '6', {0x3C, 0x4A, 0x49, 0x49, 0x30} },
    { '7', {0x01, 0x71, 0x09, 0x05, 0x03} },
    { '8', {0x36, 0x49, 0x49, 0x49, 0x36} },
    { '9', {0x06, 0x49, 0x49, 0x29, 0x1E} },
    { ':', {0x00, 0x36, 0x36, 0x00, 0x00} },
    { 'A', {0x7E, 0x11, 0x11, 0x11, 0x7E} },
    { 'B', {0x7F, 0x49, 0x49, 0x49, 0x36} },
    { 'C', {0x3E, 0x41, 0x41, 0x41, 0x22} },
    { 'D', {0x7F, 0x41, 0x41, 0x22, 0x1C} },
    { 'E', {0x7F, 0x49, 0x49, 0x49, 0x41} },
    { 'F', {0x7F, 0x09, 0x09, 0x09, 0x01} },
    { 'G', {0x3E, 0x41, 0x49, 0x49, 0x7A} },
    { 'H', {0x7F, 0x08, 0x08, 0x08, 0x7F} },
    { 'I', {0x00, 0x41, 0x7F, 0x41, 0x00} },
    { 'J', {0x20, 0x40, 0x41, 0x3F, 0x01} },
    { 'K', {0x7F, 0x08, 0x14, 0x22, 0x41} },
    { 'L', {0x7F, 0x40, 0x40, 0x40, 0x40} },
    { 'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F} },
    { 'N', {0x7F, 0x04, 0x08, 0x10, 0x7F} },
    { 'O', {0x3E, 0x41, 0x41, 0x41, 0x3E} },
    { 'P', {0x7F, 0x09, 0x09, 0x09, 0x06} },
    { 'Q', {0x3E, 0x41, 0x51, 0x21, 0x5E} },
    { 'R', {0x7F, 0x09, 0x19, 0x29, 0x46} },
    { 'S', {0x46, 0x49, 0x49, 0x49, 0x31} },
    { 'T', {0x01, 0x01, 0x7F, 0x01, 0x01} },
    { 'U', {0x3F, 0x40, 0x40, 0x40, 0x3F} },
    { 'V', {0x1F, 0x20, 0x40, 0x20, 0x1F} },
    { 'W', {0x3F, 0x40, 0x38, 0x40, 0x3F} },
    { 'X', {0x63, 0x14, 0x08, 0x14, 0x63} },
    { 'Y', {0x07, 0x08, 0x70, 0x08, 0x07} },
    { 'Z', {0x61, 0x51, 0x49, 0x45, 0x43} },
    { '_', {0x40, 0x40, 0x40, 0x40, 0x40} }
};

/* --- Hardware FSMC Bank 3 (8-bit 8080) Low-Level Routines --- */

static inline void lcd_write_cmd(uint8_t cmd) {
    LCD_REG = cmd;
}

static inline void lcd_write_u8(uint8_t val) {
    LCD_RAM = val;
}

static inline uint8_t lcd_read_u8(void) {
    return LCD_RAM;
}

static void lcd_write_data(const uint8_t *data, uint16_t len) {
    for (uint16_t i = 0U; i < len; i++) {
        LCD_RAM = data[i];
    }
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    lcd_write_cmd(0x2AU);
    LCD_RAM = (uint8_t)(x0 >> 8);
    LCD_RAM = (uint8_t)(x0 & 0xFFU);
    LCD_RAM = (uint8_t)(x1 >> 8);
    LCD_RAM = (uint8_t)(x1 & 0xFFU);

    lcd_write_cmd(0x2BU);
    LCD_RAM = (uint8_t)(y0 >> 8);
    LCD_RAM = (uint8_t)(y0 & 0xFFU);
    LCD_RAM = (uint8_t)(y1 >> 8);
    LCD_RAM = (uint8_t)(y1 & 0xFFU);

    lcd_write_cmd(0x2CU);
}

static void lcd_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    if (x >= LCD_W || y >= LCD_H || w == 0U || h == 0U) return;
    if ((uint32_t)x + w > LCD_W) w = (uint16_t)(LCD_W - x);
    if ((uint32_t)y + h > LCD_H) h = (uint16_t)(LCD_H - y);

    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFFU);
    uint32_t total = (uint32_t)w * (uint32_t)h;

    lcd_set_window(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U));
    for (uint32_t i = 0U; i < total; i++) {
        LCD_RAM = hi;
        LCD_RAM = lo;
    }
}

static void lcd_draw_rect_outline(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    lcd_fill_rect(x, y, w, 1U, color);
    lcd_fill_rect(x, (uint16_t)(y + h - 1U), w, 1U, color);
    lcd_fill_rect(x, y, 1U, h, color);
    lcd_fill_rect((uint16_t)(x + w - 1U), y, 1U, h, color);
}

static const uint8_t *lookup_glyph(char c) {
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 32);
    }
    size_t count = sizeof(kFont5x7) / sizeof(kFont5x7[0]);
    for (size_t i = 0U; i < count; i++) {
        if (kFont5x7[i].ch == c) {
            return kFont5x7[i].col;
        }
    }
    return kFont5x7[0].col;
}

static void lcd_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (scale == 0U) scale = 1U;
    uint16_t cw = (uint16_t)(6U * scale);
    uint16_t ch = (uint16_t)(8U * scale);
    if ((uint32_t)x + cw > LCD_W || (uint32_t)y + ch > LCD_H) return;

    const uint8_t *glyph = lookup_glyph(c);
    uint8_t fg_hi = (uint8_t)(fg >> 8), fg_lo = (uint8_t)(fg & 0xFFU);
    uint8_t bg_hi = (uint8_t)(bg >> 8), bg_lo = (uint8_t)(bg & 0xFFU);

    lcd_set_window(x, y, (uint16_t)(x + cw - 1U), (uint16_t)(y + ch - 1U));
    for (uint16_t row = 0U; row < ch; row++) {
        uint8_t src_row = (uint8_t)(row / scale);
        for (uint16_t col = 0U; col < cw; col++) {
            uint8_t src_col = (uint8_t)(col / scale);
            bool on = (src_col < 5U && src_row < 7U) && (((glyph[src_col] >> src_row) & 0x01U) != 0U);
            if (on) {
                LCD_RAM = fg_hi;
                LCD_RAM = fg_lo;
            } else {
                LCD_RAM = bg_hi;
                LCD_RAM = bg_lo;
            }
        }
    }
}

static void lcd_draw_text(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (!str) return;
    uint16_t step = (uint16_t)(6U * ((scale == 0U) ? 1U : scale));
    while (*str) {
        if ((uint32_t)x + step > LCD_W) break;
        lcd_draw_char(x, y, *str++, fg, bg, scale);
        x = (uint16_t)(x + step);
    }
}

static void lcd_hardware_init(void) {
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_FSMC_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* Backlight PF9: keep OFF until init + first clear finish */
    HAL_GPIO_WritePin(LCD_BL_PORT, LCD_BL_PIN, GPIO_PIN_RESET);
    gpio.Pin   = LCD_BL_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LCD_BL_PORT, &gpio);

    /* Hardware reset PD3 */
    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_SET);
    gpio.Pin   = LCD_RST_PIN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LCD_RST_PORT, &gpio);

    /* FSMC 8-bit 8080 alternate-function pins (AF12_FSMC) */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF12_FSMC;

    /* PD0(D2), PD1(D3), PD4(NOE), PD5(NWE), PD13(A18/DCX), PD14(D0), PD15(D1) */
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 |
               GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* PE7(D4), PE8(D5), PE9(D6), PE10(D7) */
    gpio.Pin = GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* PG10(FSMC_NE3 / CS) */
    gpio.Pin = GPIO_PIN_10;
    HAL_GPIO_Init(GPIOG, &gpio);

    /* Hardware reset pulse matching lab6 */
    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(100));
    HAL_GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* FSMC Bank 3: BTCR[4]=BCR3, BTCR[5]=BTR3 (read), BWTR[4]=BWTR3 (write) */
    /* 8-bit SRAM, Mode A, Extended Mode enabled, exact lab6 timings */
    FSMC_Bank1->BTCR[4]  = 0U;
    FSMC_Bank1->BTCR[5]  = (15U << 0) | (60U << 8);   /* Read:  ADDSET=15, DATAST=60 */
    FSMC_Bank1E->BWTR[4] = (9U << 0)  | (8U << 8);    /* Write: ADDSET=9,  DATAST=8  */
    FSMC_Bank1->BTCR[4]  = (1U << 0)                  /* MBKEN  */
                         | (1U << 12)                 /* WREN   */
                         | (1U << 14);                /* EXTMOD */
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Read ST7789V3 ID for serial verification */
    lcd_write_cmd(0x04U);
    (void)lcd_read_u8();    /* Dummy read */
    uint8_t id1 = lcd_read_u8();
    uint8_t id2 = lcd_read_u8();
    uint8_t id3 = lcd_read_u8();
    printf("[LCD] FSMC ST7789V3 ID=%02X %02X %02X | BCR3=0x%08lX AHB3ENR=0x%08lX\r\n",
           id1, id2, id3,
           (unsigned long)FSMC_Bank1->BTCR[4],
           (unsigned long)RCC->AHB3ENR);
    fflush(stdout);

    /* Exact working ST7789V3 init sequence from lab6 */
    lcd_write_cmd(0x36U); lcd_write_u8(0x00U);   /* MADCTL */
    lcd_write_cmd(0x3AU); lcd_write_u8(0x65U);   /* COLMOD: RGB565 */

    lcd_write_cmd(0xB2U);                        /* Porch setting */
    {
        const uint8_t porch[5] = {0x0CU, 0x0CU, 0x00U, 0x33U, 0x33U};
        lcd_write_data(porch, 5U);
    }
    lcd_write_cmd(0xB7U); lcd_write_u8(0x35U);   /* Gate control */
    lcd_write_cmd(0xBBU); lcd_write_u8(0x37U);   /* VCOM setting */
    lcd_write_cmd(0xC0U); lcd_write_u8(0x2CU);   /* LCM control */
    lcd_write_cmd(0xC2U); lcd_write_u8(0x01U);   /* VDV/VRH enable */
    lcd_write_cmd(0xC3U); lcd_write_u8(0x12U);   /* VRH set */
    lcd_write_cmd(0xC4U); lcd_write_u8(0x20U);   /* VDV set */
    lcd_write_cmd(0xC6U); lcd_write_u8(0x0FU);   /* Frame rate control */
    lcd_write_cmd(0xD0U);                        /* Power control 1 */
    {
        const uint8_t pwr[2] = {0xA4U, 0xA1U};
        lcd_write_data(pwr, 2U);
    }
    lcd_write_cmd(0xE0U);                        /* Positive gamma */
    {
        const uint8_t gamma_p[14] = {
            0xD0U, 0x04U, 0x0DU, 0x11U, 0x13U, 0x2BU, 0x3FU,
            0x54U, 0x4CU, 0x18U, 0x0DU, 0x0BU, 0x1FU, 0x23U
        };
        lcd_write_data(gamma_p, 14U);
    }
    lcd_write_cmd(0xE1U);                        /* Negative gamma */
    {
        const uint8_t gamma_n[14] = {
            0xD0U, 0x04U, 0x0CU, 0x11U, 0x13U, 0x2CU, 0x3FU,
            0x44U, 0x51U, 0x2FU, 0x1FU, 0x1FU, 0x20U, 0x23U
        };
        lcd_write_data(gamma_n, 14U);
    }

    lcd_write_cmd(0x21U);                        /* Display inversion ON */
    lcd_write_cmd(0x11U);                        /* Sleep out */
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_write_cmd(0x29U);                        /* Display ON */
    vTaskDelay(pdMS_TO_TICKS(20));

    /* Clear screen before turning backlight on */
    lcd_fill_rect(0U, 0U, LCD_W, LCD_H, COL_BG);
    HAL_GPIO_WritePin(LCD_BL_PORT, LCD_BL_PIN, GPIO_PIN_SET);
}

/* --- Dashboard UI Layout & Partial Refresh --- */

static void draw_static_layout(void) {
    lcd_fill_rect(0U, 46U, LCD_W, (uint16_t)(LCD_H - 46U), COL_BG);

    lcd_fill_rect(6U,   54U, 111U, 56U, COL_CARD);
    lcd_fill_rect(123U, 54U, 111U, 56U, COL_CARD);
    lcd_fill_rect(6U,   116U, 111U, 56U, COL_CARD);
    lcd_fill_rect(123U, 116U, 111U, 56U, COL_CARD);

    lcd_draw_rect_outline(6U,   54U, 111U, 56U, COL_BORDER);
    lcd_draw_rect_outline(123U, 54U, 111U, 56U, COL_BORDER);
    lcd_draw_rect_outline(6U,   116U, 111U, 56U, COL_BORDER);
    lcd_draw_rect_outline(123U, 116U, 111U, 56U, COL_BORDER);

    lcd_draw_text(14U,  60U, "TEMP",     COL_MUTED, COL_CARD, 1U);
    lcd_draw_text(131U, 60U, "HUMIDITY", COL_MUTED, COL_CARD, 1U);
    lcd_draw_text(14U,  122U, "LIGHT",   COL_MUTED, COL_CARD, 1U);
    lcd_draw_text(131U, 122U, "POSTURE", COL_MUTED, COL_CARD, 1U);

    lcd_fill_rect(6U, 178U, 228U, 56U, COL_CARD);
    lcd_draw_rect_outline(6U, 178U, 228U, 56U, COL_BORDER);
    lcd_draw_text(14U, 185U, "CRY SCORE:", COL_MUTED, COL_CARD, 1U);
}

static void render_banner(const AlertSnapshot_t *s, bool flash_phase, bool force) {
    static int prev_level = -1;
    static bool prev_dark = false;
    static bool prev_flash = false;
    static char prev_summary[20] = "";

    bool bg_changed = force ||
                      ((int)s->level != prev_level) ||
                      (s->is_night_dark != prev_dark) ||
                      ((s->level == ALERT_LVL_CRITICAL) && (flash_phase != prev_flash));

    if (!bg_changed && (strncmp(prev_summary, s->summary, 19U) == 0)) {
        return;
    }

    uint16_t bg = s->is_night_dark ? COL_NIGHT : COL_OK;
    uint16_t fg = COL_TEXT;
    const char *title = "NURSERY MONITOR";

    if (s->level == ALERT_LVL_CRITICAL) {
        bg = flash_phase ? COL_CRIT : COL_TEXT;
        fg = flash_phase ? COL_TEXT : COL_CRIT;
        title = "CRITICAL ALERT!";
    } else if (s->level == ALERT_LVL_WARNING) {
        bg = COL_WARN;
        fg = 0x0000U;
        title = "WARNING ALERT";
    }

    if (bg_changed) {
        lcd_fill_rect(0U, 0U, LCD_W, 46U, bg);
        lcd_draw_text(8U, 6U, title, fg, bg, 1U);
    }

    char line[20];
    snprintf(line, sizeof(line), "%-19.19s", s->summary);
    lcd_draw_text(8U, 22U, line, fg, bg, 2U);

    prev_level = (int)s->level;
    prev_dark  = s->is_night_dark;
    prev_flash = flash_phase;
    snprintf(prev_summary, sizeof(prev_summary), "%.19s", s->summary);
}

static void render_vitals(const AlertSnapshot_t *s, bool heartbeat_on) {
    char raw[16];
    char buf[20];

    uint16_t t_col = COL_TEXT;
    if (s->flags & (ALERT_FLAG_TEMP_HI | ALERT_FLAG_TEMP_LO)) t_col = COL_CRIT;
    if (s->env_ok) {
        int16_t t_abs = (s->temp_c_x10 < 0) ? (int16_t)(-s->temp_c_x10) : s->temp_c_x10;
        snprintf(raw, sizeof(raw), "%s%d.%dC",
                 (s->temp_c_x10 < 0) ? "-" : "",
                 (int)(t_abs / 10), (int)(t_abs % 10));
        snprintf(buf, sizeof(buf), "%-8.8s", raw);
    } else {
        snprintf(buf, sizeof(buf), "--.-C   ");
    }
    lcd_draw_text(14U, 78U, buf, t_col, COL_CARD, 2U);

    uint16_t h_col = (s->flags & ALERT_FLAG_HUMID_HI) ? COL_WARN : COL_CYAN;
    if (s->env_ok) {
        snprintf(raw, sizeof(raw), "%u%%", (unsigned int)s->humidity_pct);
        snprintf(buf, sizeof(buf), "%-7.7s", raw);
    } else {
        snprintf(buf, sizeof(buf), "--%%    ");
    }
    lcd_draw_text(131U, 78U, buf, h_col, COL_CARD, 2U);

    if (s->light_ok) {
        snprintf(raw, sizeof(raw), "%uLX", (unsigned int)s->lux);
        snprintf(buf, sizeof(buf), "%-7.7s", raw);
    } else {
        snprintf(buf, sizeof(buf), "--LX   ");
    }
    lcd_draw_text(14U, 140U, buf, COL_TEXT, COL_CARD, 2U);
    lcd_draw_text(80U, 122U, s->is_night_dark ? "DARK" : "DAY ",
                  s->is_night_dark ? COL_CYAN : COL_WARN, COL_CARD, 1U);

    const char *posture = "FLAT  ";
    uint16_t p_col = COL_OK;
    if (s->flags & ALERT_FLAG_ROLLOVER) {
        posture = "PRONE!";
        p_col = COL_CRIT;
    } else if (s->flags & ALERT_FLAG_TILT) {
        posture = "TILT  ";
        p_col = COL_WARN;
    } else if (s->flags & ALERT_FLAG_IMPACT) {
        posture = "JOLT! ";
        p_col = COL_WARN;
    }
    lcd_draw_text(131U, 140U, posture, p_col, COL_CARD, 2U);
    snprintf(buf, sizeof(buf), "AZ:%-5d", (int)s->acc_z_mg);
    lcd_draw_text(178U, 122U, buf, COL_MUTED, COL_CARD, 1U);

    uint8_t score = (s->cry_score > 100U) ? 100U : s->cry_score;
    uint16_t bar_col = (score >= CRY_UI_TRIGGER) ? COL_CRIT : (score >= 16U) ? COL_WARN : COL_OK;

    snprintf(buf, sizeof(buf), "%3u/100 %s",
             (unsigned int)score, s->cry_detected ? "[CRY!]" : "      ");
    lcd_draw_text(78U, 185U, buf, bar_col, COL_CARD, 1U);

    lcd_fill_rect(222U, 185U, 6U, 6U, heartbeat_on ? COL_OK : COL_CARD);

    uint16_t bar_x = 14U;
    uint16_t bar_y = 202U;
    uint16_t bar_w = 212U;
    uint16_t bar_h = 20U;
    uint16_t fill_w = (uint16_t)(((uint32_t)bar_w * score) / 100U);

    if (fill_w > 0U) {
        lcd_fill_rect(bar_x, bar_y, fill_w, bar_h, bar_col);
    }
    if (fill_w < bar_w) {
        lcd_fill_rect((uint16_t)(bar_x + fill_w), bar_y,
                      (uint16_t)(bar_w - fill_w), bar_h, COL_BAR_BG);
    }

    uint16_t trig_x = (uint16_t)(bar_x + ((bar_w * CRY_UI_TRIGGER) / 100U));
    lcd_fill_rect(trig_x, (uint16_t)(bar_y - 2U), 2U, (uint16_t)(bar_h + 4U), COL_TEXT);
}

static void LcdDashboardTask(void *argument) {
    (void)argument;
    AlertSnapshot_t snap = {0};
    bool tick_toggle = false;
    bool first = true;

    vTaskDelay(pdMS_TO_TICKS(500));
    lcd_hardware_init();
    draw_static_layout();

    printf("[LCD] Dashboard drawn | Stack Margin: %lu words\r\n",
           (unsigned long)uxTaskGetStackHighWaterMark(NULL));
    fflush(stdout);

    for (;;) {
        AlertMgr_GetSnapshot(&snap);
        tick_toggle = !tick_toggle;

        render_banner(&snap, tick_toggle, first);
        render_vitals(&snap, tick_toggle);
        first = false;

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void LcdDash_Init(void) {
    BaseType_t ok = xTaskCreate(LcdDashboardTask, "LcdDash", 768, NULL, tskIDLE_PRIORITY + 1, NULL);
    printf("[LCD] xTaskCreate=%ld\r\n", (long)ok);
}