#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/i2c.h>
#include <libopencm3/stm32/rtc.h>
#include <libopencm3/stm32/pwr.h>
#include "FreeRTOS.h"
#include "task.h"
#include "miniprintf.h"
#include "oled.h"
#include "font6x8.h"

#define SSD1306_ADDR 0x3C   // Địa chỉ I2C của OLED

// ================== I2C Helper ==================
static void i2c_reset(uint32_t i2c) {
    switch (i2c) {
        case I2C1:
            rcc_periph_reset_pulse(RST_I2C1);
            break;
#if defined(I2C2_BASE)
        case I2C2:
            rcc_periph_reset_pulse(RST_I2C2);
            break;
#endif
    }
}

static void i2c_write(uint8_t addr, uint8_t control, uint8_t data) {
    while (I2C_SR2(I2C1) & I2C_SR2_BUSY);

    i2c_send_start(I2C1);
    while (!(I2C_SR1(I2C1) & I2C_SR1_SB));

    i2c_send_7bit_address(I2C1, addr, I2C_WRITE);
    while (!(I2C_SR1(I2C1) & I2C_SR1_ADDR));
    (void)I2C_SR2(I2C1);

    i2c_send_data(I2C1, control);
    while (!(I2C_SR1(I2C1) & I2C_SR1_BTF));

    i2c_send_data(I2C1, data);
    while (!(I2C_SR1(I2C1) & I2C_SR1_BTF));

    i2c_send_stop(I2C1);
}

// ================== OLED API ==================
void oled_command(uint8_t cmd) {
    i2c_write(SSD1306_ADDR, 0x00, cmd);
}

void oled_data(uint8_t data) {
    i2c_write(SSD1306_ADDR, 0x40, data);
}

void oled_set_cursor(uint8_t x, uint8_t y) {
    oled_command(0xB0 | y);
    oled_command(0x00 | (x & 0x0F));
    oled_command(0x10 | (x >> 4));
}

void oled_clear(void) {
    for (uint8_t page = 0; page < 8; page++) {
        oled_set_cursor(0, page);
        for (uint8_t col = 0; col < 128; col++) {
            oled_data(0x00);
        }
    }
}

// font6x8 từ file font6x8.c
extern const uint8_t font6x8[][6];

// Vẽ text ASCII
void oled_draw_text(uint8_t x, uint8_t y, const char *str) {
    oled_set_cursor(x, y);  // thêm dòng này để chắc chắn vị trí con trỏ đúng
    while (*str) {
        uint8_t c = *str;
        if (c < 32 || c > 127) c = '?';
        for (uint8_t i = 0; i < 6; i++) {
            oled_data(font6x8[c - 32][i]);
        }
        str++;
    }
}

static void oled_init(void) {
    static const uint8_t init_cmds[] = {
        0xAE,       // display off
        0x20, 0x00, // memory mode
        0xB0,
        0xC8,
        0x00,
        0x10,
        0x40,
        0x81, 0x7F,
        0xA1,
        0xA6,
        0xA8, 0x3F,
        0xA4,
        0xD3, 0x00,
        0xD5, 0x80,
        0xD9, 0xF1,
        0xDA, 0x12,
        0xDB, 0x40,
        0x8D, 0x14,
        0xAF,
        0xFF
    };

    for (unsigned i=0; init_cmds[i]!=0xFF; i++) {
        oled_command(init_cmds[i]);
    }
}

// ================== RTC ==================
static void rtc_init(void) {
    /* Cho phép truy cập backup domain */
    rcc_periph_clock_enable(RCC_PWR);
    pwr_disable_backup_domain_write_protect();

    /* Bật LSI (~40 kHz) */
    rcc_osc_on(RCC_LSI);
    rcc_wait_for_osc_ready(RCC_LSI);

    /* Chọn LSI làm nguồn RTC */
    rcc_set_rtc_clock_source(RCC_LSI);

    /* Bật xung RTC */
    rcc_enable_rtc_clock();

    /* Đợi đồng bộ */
    RTC_CRL &= ~RTC_CRL_RSF;
    while (!(RTC_CRL & RTC_CRL_RSF));

    /* Vào config mode */
    RTC_CRL |= RTC_CRL_CNF;

    /* Prescaler: 40000Hz / 40000 = 1Hz (xấp xỉ) */
    RTC_PRLH = 0;
    RTC_PRLL = 39999;

    /* Reset counter */
    RTC_CNTH = 0;
    RTC_CNTL = 0;

    /* Thoát config mode */
    RTC_CRL &= ~RTC_CRL_CNF;

    /* Chờ ghi xong */
    while (!(RTC_CRL & RTC_CRL_RTOFF));
}

static void rtc_get_time(uint32_t *h, uint32_t *m, uint32_t *s) {
    uint32_t t = rtc_get_counter_val();
    *h = (t / 3600) % 24;
    *m = (t / 60) % 60;
    *s = t % 60;
}

// ================== FreeRTOS Task ==================
static void clock_task(void *arg __attribute((unused))) {
    rtc_init();
    oled_init();
    oled_clear();

    for (;;) {
        uint32_t h, m, s;
        rtc_get_time(&h, &m, &s);

        char buf[16];
        snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu", h, m, s);

        oled_clear();
        oled_draw_text(0, 0, buf);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// ================== main ==================
int main(void) {
    rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);

    rcc_periph_clock_enable(RCC_GPIOB);
    rcc_periph_clock_enable(RCC_I2C1);

    // PB6 = SCL, PB7 = SDA
    gpio_set_mode(GPIOB,
        GPIO_MODE_OUTPUT_50_MHZ,
        GPIO_CNF_OUTPUT_ALTFN_OPENDRAIN,
        GPIO6 | GPIO7);

    i2c_peripheral_disable(I2C1);
    i2c_reset(I2C1);
    i2c_set_clock_frequency(I2C1, 36);
    i2c_set_standard_mode(I2C1);
    i2c_set_ccr(I2C1, 180);
    i2c_peripheral_enable(I2C1);

    xTaskCreate(clock_task, "clock", 600, NULL, 1, NULL);
    vTaskStartScheduler();

    for (;;);
}
