/*
 * ZigRouter — APP DE TESTE (v0.5) para o slot ota_1 do XIAO ESP32-C6.
 *
 * Ainda nao e um router Zigbee: so prova que o C6 troca de app por comando e
 * que o Cardputer grava o slot do router. O ZigRouter de verdade
 * (esp-zigbee-sdk) chega na v0.6 neste mesmo slot.
 *
 * Cabo (UART1 em D6/D7, 460800 8N1), linhas com "*XX" como o ZigProbe:
 *   OK,ZIGROUTER teste <ver>      1x/s (o Cardputer acha o C6 por esta linha)
 * Comandos: PING, APP, APP PROBE (volta para a sonda), DL (bootloader da ROM)
 * LED: aceso 1,5 s / apagado 0,5 s.
 */
#ifdef ZIGROUTER_STUB
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "soc/soc.h"
#include "soc/lp_aon_reg.h"
#include "driver/usb_serial_jtag.h"

#define FW_VER    "0.5.0"
#define LINK_UART UART_NUM_1
#define LINK_TX   16
#define LINK_RX   17
#define LED_PIN   15
#define LED_ON    0

static void outf(const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 5, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(line) - 5) n = sizeof(line) - 5;
    uint8_t ck = 0;
    for (int i = 0; i < n; i++) ck ^= (uint8_t)line[i];
    n += snprintf(line + n, 5, "*%02X\n", ck);
    uart_write_bytes(LINK_UART, line, n);
    if (usb_serial_jtag_is_connected()) { fwrite(line, 1, n, stdout); fflush(stdout); }
}

static void led_task(void *arg)
{
    for (;;) {
        gpio_set_level(LED_PIN, LED_ON);
        vTaskDelay(pdMS_TO_TICKS(1500));
        gpio_set_level(LED_PIN, !LED_ON);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void handle(char *line)
{
    char *star = strrchr(line, '*');
    if (star && strlen(star) == 3) *star = 0;
    for (char *c = line; *c; c++) *c = toupper((unsigned char)*c);
    if (!strcmp(line, "PING")) {
        outf("OK,PONG ZIGROUTER teste " FW_VER);
    } else if (!strcmp(line, "APP")) {
        const esp_partition_t *r = esp_ota_get_running_partition();
        outf("OK,APP router teste %s", r ? r->label : "?");
    } else if (!strcmp(line, "APP PROBE") || !strcmp(line, "APP SONDA")) {
        const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
        esp_err_t e = p ? esp_ota_set_boot_partition(p) : ESP_ERR_NOT_FOUND;
        if (e != ESP_OK) { outf("ERR,APP %s", esp_err_to_name(e)); return; }
        outf("OK,APP sonda, reiniciando");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (!strcmp(line, "DL")) {
        outf("OK,DL");
        vTaskDelay(pdMS_TO_TICKS(150));
        REG_SET_BIT(LP_AON_SYS_CFG_REG, LP_AON_FORCE_DOWNLOAD_BOOT);
        esp_restart();
    } else if (line[0] && strcmp(line, "KA")) {
        outf("ERR,router teste: so PING, APP, APP PROBE, DL");
    }
}

void app_main(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    uart_config_t uc = {
        .baud_rate = 460800,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(LINK_UART, 1024, 2048, 0, NULL, 0);
    uart_param_config(LINK_UART, &uc);
    uart_set_pin(LINK_UART, LINK_TX, LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    xTaskCreate(led_task, "led", 2048, NULL, 5, NULL);

    char line[48];
    int pos = 0;
    int64_t last = 0;
    for (;;) {
        uint8_t c;
        if (uart_read_bytes(LINK_UART, &c, 1, pdMS_TO_TICKS(20)) == 1) {
            if (c == '\n' || c == '\r') {
                line[pos] = 0;
                if (pos) handle(line);
                pos = 0;
            } else if (pos < (int)sizeof(line) - 1) {
                line[pos++] = c;
            }
        }
        int64_t now = esp_timer_get_time();
        if (now - last >= 1000000) {
            last = now;
            outf("OK,ZIGROUTER teste " FW_VER);
        }
    }
}
#endif /* ZIGROUTER_STUB */
