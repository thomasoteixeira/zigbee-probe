/*
 * TH ZigRouter — router Zigbee para o Seeed XIAO ESP32-C6 (v0.6, basico).
 *
 * Roda no slot ota_1 (0x1A0000) da mesma tabela da sonda: `APP ROUTER` na
 * sonda vem para ca e `APP PROBE` aqui volta para a sonda. A rede (chaves,
 * endereco) fica na particao zb_storage, que a sonda nao toca: trocar de app
 * e voltar nao exige parear de novo.
 *
 * Pilha: esp-zigbee-sdk 1.6 (ZBOSS), papel ROUTER, TX +20 dBm.
 * Entrada na rede: network steering (procura primeiro no canal 25, depois em
 * todos) — e so dar "Permit join" no Z2M. A network key chega cifrada pela
 * Trust Center link key padrao e fica so na zb_storage: o firmware nunca
 * imprime chave nenhuma.
 *
 * Zigbee (endpoint 1, Range Extender): Basic (fabricante "TH", modelo
 * "ZigRouter-C6", versao no swBuildId), Identify (LED pisca) e Temperature
 * Measurement com a temperatura do chip (reporta sozinho).
 *
 * Cabo (UART1 em D6=TX/D7=RX, 460800 8N1) e USB, linhas com "*XX":
 *   Z,ver,estado,ch,pan,short,txdbm,ant,viz,routers,filhos,melhor_lqi,temp_dC,uptime_s,nlme,saidas
 *       a cada 1 s; estado = init|busca|rede
 *   V,short,ieee,tipo,rel,lqi,rssi,custo,idade
 *       tabela de vizinhos a cada 10 s (e com o comando NBR); tipo C/R/E,
 *       rel P(pai) F(filho) I(irmao) N(nenhum) A(ex-filho)
 *   OK,... / ERR,...
 * Comandos: PING, APP, APP PROBE|APP SONDA, DL, ANT INT|EXT (fica gravado),
 *           NBR, LED 0|1, RESET ZB (sai da rede e procura de novo), KA.
 *
 * Botao BOOT (GPIO9) segurado 5 s: sai da rede e procura de novo.
 *
 * LED (amarelo, GPIO15, aceso em LOW):
 *   3 piscadas rapidas            ligou
 *   pisca 2x por segundo          procurando rede (de "Permit join" no Z2M)
 *   1 piscada curta a cada 3 s    na rede, roteando
 *   pisca rapido (10 Hz)          Identify pedido pelo Z2M / botao segurado
 */
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/temperature_sensor.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "soc/soc.h"
#include "soc/lp_aon_reg.h"
#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"

#define FW_VER      "0.6.0"
#define LINK_UART   UART_NUM_1
#define LINK_TX     16      /* XIAO D6 */
#define LINK_RX     17      /* XIAO D7 */
#define LINK_BAUD   460800
#define RF_SW_EN    3       /* LOW liga o switch de RF */
#define RF_ANT_SEL  14      /* LOW = ceramica, HIGH = U.FL */
#define LED_PIN     15
#define LED_ON      0
#define BOOT_BTN    9
#define EP          1
#define TX_DBM      20
#define HOME_CH     25      /* Araruama: procura aqui primeiro */
#define MAX_NBR     48

static const char *TAG = "zigrouter";

/* --------------------------------------------------------------- estado */
static volatile int  s_state;          /* 0 init, 1 busca, 2 rede */
static volatile bool s_identify;
static volatile bool s_btn_held;
static volatile bool s_led_en = true;
static volatile uint32_t s_nlme, s_leaves;
static volatile int16_t s_temp_dc = 0x7fff;   /* decimos de grau */
static uint8_t s_ant_ext = 1;                 /* antena externa por padrao (U.FL) */
static temperature_sensor_handle_t s_tsens;

/* ---------------------------------------------------------------- saida */
static void outf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf(const char *fmt, ...)
{
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 5, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(line) - 5) n = sizeof(line) - 5;
    uint8_t ck = 0;
    for (int i = 0; i < n; i++) ck ^= (uint8_t)line[i];
    static const char hx[] = "0123456789ABCDEF";
    line[n++] = '*';
    line[n++] = hx[ck >> 4];
    line[n++] = hx[ck & 15];
    line[n++] = '\n';
    uart_write_bytes(LINK_UART, line, n);
    if (usb_serial_jtag_is_connected()) { fwrite(line, 1, n, stdout); fflush(stdout); }
}

/* -------------------------------------------------------------- antena */
static void set_antenna(bool ext)
{
    s_ant_ext = ext;
    gpio_set_level(RF_ANT_SEL, ext ? 1 : 0);
}

static void ant_load(void)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "ant", &v) == ESP_OK) s_ant_ext = v ? 1 : 0;
        nvs_close(h);
    }
}

static void ant_save(void)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "ant", s_ant_ext);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ------------------------------------------------------------- Zigbee */
static void steer_cb(uint8_t mode)
{
    if (esp_zb_bdb_start_top_level_commissioning(mode) != ESP_OK)
        ESP_LOGW(TAG, "commissioning %u falhou", mode);
}

static void apply_tx_power(void)
{
    esp_zb_set_tx_power(TX_DBM);
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sig)
{
    uint32_t *p = sig->p_app_signal;
    esp_err_t st = sig->esp_err_status;
    esp_zb_app_signal_type_t type = *p;
    switch (type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        s_state = 0;
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        apply_tx_power();
        if (st != ESP_OK) {
            outf("ERR,ZB inicio %s", esp_err_to_name(st));
            esp_zb_scheduler_alarm((esp_zb_callback_t)steer_cb, ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        } else if (esp_zb_bdb_is_factory_new()) {
            s_state = 1;
            outf("OK,ZB procurando rede (de Permit join no Z2M)");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else {
            s_state = 2;
            outf("OK,ZB voltou para a rede ch %u pan %04x short %04x", esp_zb_get_current_channel(),
                 esp_zb_get_pan_id(), esp_zb_get_short_address());
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (st == ESP_OK) {
            s_state = 2;
            apply_tx_power();
            outf("OK,ZB entrou na rede ch %u pan %04x short %04x", esp_zb_get_current_channel(),
                 esp_zb_get_pan_id(), esp_zb_get_short_address());
        } else {
            s_state = 1;
            /* sem rede aberta: tenta de novo em 10 s */
            esp_zb_scheduler_alarm((esp_zb_callback_t)steer_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 10000);
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        s_leaves++;
        s_state = 1;
        outf("OK,ZB saiu da rede, procurando de novo");
        esp_zb_scheduler_alarm((esp_zb_callback_t)steer_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 3000);
        break;
    case ESP_ZB_NLME_STATUS_INDICATION:
        s_nlme++;   /* falhas de rota/link vistas pela NWK */
        break;
    default:
        break;
    }
}

static void identify_cb(uint8_t on)
{
    s_identify = on;
}

static esp_err_t action_cb(esp_zb_core_action_callback_id_t id, const void *msg)
{
    return ESP_OK;
}

static void zb_task(void *arg)
{
    esp_zb_cfg_t cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = { .max_children = 24 },
    };
    esp_zb_init(&cfg);

    /* Basic: strings ZCL comecam pelo tamanho */
    static char manuf[] = "\x02" "TH";
    static char model[] = "\x0c" "ZigRouter-C6";
    static char swb[] = "\x05" FW_VER;
    esp_zb_basic_cluster_cfg_t bcfg = {
        .zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = ESP_ZB_ZCL_BASIC_POWER_SOURCE_MAINS_SINGLE_PHASE,
    };
    esp_zb_attribute_list_t *basic = esp_zb_basic_cluster_create(&bcfg);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, manuf);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, model);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_SW_BUILD_ID, swb);

    esp_zb_identify_cluster_cfg_t icfg = { .identify_time = 0 };
    esp_zb_temperature_meas_cluster_cfg_t tcfg = {
        .measured_value = (int16_t)0x8000,   /* desconhecido ate a 1a leitura */
        .min_value = -1000,
        .max_value = 12500,
    };
    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();
    esp_zb_cluster_list_add_basic_cluster(cl, basic, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_identify_cluster(cl, esp_zb_identify_cluster_create(&icfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_temperature_meas_cluster(cl, esp_zb_temperature_meas_cluster_create(&tcfg),
                                                     ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_ep_list_t *eps = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ec = {
        .endpoint = EP,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_RANGE_EXTENDER_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_add_ep(eps, cl, ec);
    esp_zb_device_register(eps);
    esp_zb_core_action_handler_register(action_cb);
    esp_zb_identify_notify_handler_register(EP, identify_cb);

    /* temperatura do chip: reporta a cada 10 s..5 min ou se mudar 0,5 grau */
    esp_zb_zcl_reporting_info_t rep = {
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .ep = EP,
        .cluster_id = ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .u.send_info.min_interval = 10,
        .u.send_info.max_interval = 300,
        .u.send_info.def_min_interval = 10,
        .u.send_info.def_max_interval = 300,
        .u.send_info.delta.u16 = 50,
        .attr_id = ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
    };
    esp_zb_zcl_update_reporting_info(&rep);

    esp_zb_set_primary_network_channel_set(1UL << HOME_CH);
    esp_zb_set_secondary_network_channel_set(ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

/* -------------------------------------------------- telemetria local */
typedef struct {
    uint16_t sa;
    uint8_t ieee[8];
    uint8_t type, rel, lqi, cost, age;
    int8_t rssi;
} nbr_t;

static nbr_t s_nbr[MAX_NBR];

static int nbr_read(void)
{
    int n = 0;
    if (!esp_zb_lock_acquire(pdMS_TO_TICKS(500))) return -1;
    esp_zb_nwk_info_iterator_t it = ESP_ZB_NWK_INFO_ITERATOR_INIT;
    esp_zb_nwk_neighbor_info_t ni;
    while (n < MAX_NBR && esp_zb_nwk_get_next_neighbor(&it, &ni) == ESP_OK) {
        nbr_t *d = &s_nbr[n++];
        d->sa = ni.short_addr;
        memcpy(d->ieee, ni.ieee_addr, 8);
        d->type = ni.device_type;
        d->rel = ni.relationship;
        d->lqi = ni.lqi;
        d->rssi = ni.rssi;
        d->cost = ni.outgoing_cost;
        d->age = ni.age;
    }
    esp_zb_lock_release();
    return n;
}

static char type_ch(uint8_t t) { return t == 0 ? 'C' : t == 1 ? 'R' : t == 2 ? 'E' : '?'; }
static char rel_ch(uint8_t r) { return "PFINA"[r < 5 ? r : 3]; }

static void print_nbrs(int n)
{
    for (int i = 0; i < n; i++) {
        nbr_t *d = &s_nbr[i];
        outf("V,%04x,%02x%02x%02x%02x%02x%02x%02x%02x,%c,%c,%u,%d,%u,%u", d->sa,
             d->ieee[7], d->ieee[6], d->ieee[5], d->ieee[4], d->ieee[3], d->ieee[2], d->ieee[1], d->ieee[0],
             type_ch(d->type), rel_ch(d->rel), d->lqi, d->rssi, d->cost, d->age);
    }
}

static volatile bool s_want_nbr;

static void telem_task(void *arg)
{
    static const char *stn[] = {"init", "busca", "rede"};
    int64_t last_v = 0, last_t = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int64_t now = esp_timer_get_time();

        /* temperatura do chip a cada 10 s */
        if (s_tsens && now - last_t > 10000000) {
            last_t = now;
            float c;
            if (temperature_sensor_get_celsius(s_tsens, &c) == ESP_OK) {
                s_temp_dc = (int16_t)(c * 10);
                int16_t v = (int16_t)(c * 100);
                if (esp_zb_lock_acquire(pdMS_TO_TICKS(500))) {
                    esp_zb_zcl_set_attribute_val(EP, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
                        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, &v, false);
                    esp_zb_lock_release();
                }
            }
        }

        int n = nbr_read();
        int routers = 0, kids = 0, best = 0;
        for (int i = 0; i < n; i++) {
            if (s_nbr[i].type <= 1) { routers++; if (s_nbr[i].lqi > best) best = s_nbr[i].lqi; }
            if (s_nbr[i].rel == 1) kids++;
        }
        uint8_t ch = 0;
        uint16_t pan = 0xffff, sa = 0xffff;
        int8_t tx = 0;
        if (esp_zb_lock_acquire(pdMS_TO_TICKS(500))) {
            if (s_state == 2) {
                ch = esp_zb_get_current_channel();
                pan = esp_zb_get_pan_id();
                sa = esp_zb_get_short_address();
            }
            esp_zb_get_tx_power(&tx);
            esp_zb_lock_release();
        }
        outf("Z," FW_VER ",%s,%u,%04x,%04x,%d,%s,%d,%d,%d,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32,
             stn[s_state], ch, pan, sa, tx, s_ant_ext ? "EXT" : "INT", n < 0 ? 0 : n, routers, kids, best,
             s_temp_dc, (uint32_t)(now / 1000000), s_nlme, s_leaves);
        if (n > 0 && (s_want_nbr || now - last_v > 10000000)) {
            last_v = now;
            s_want_nbr = false;
            print_nbrs(n);
        }
    }
}

/* ----------------------------------------------------------------- LED */
static void led_set(bool on) { gpio_set_level(LED_PIN, on ? LED_ON : !LED_ON); }

static void led_task(void *arg)
{
    for (int k = 0; k < 3; k++) {
        led_set(true);  vTaskDelay(pdMS_TO_TICKS(80));
        led_set(false); vTaskDelay(pdMS_TO_TICKS(120));
    }
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10));
        int64_t ms = esp_timer_get_time() / 1000;
        bool on;
        if (!s_led_en) on = false;
        else if (s_identify || s_btn_held) on = (ms % 100) < 50;
        else if (s_state == 2) on = (ms % 3000) < 60;
        else on = (ms % 500) < 250;
        led_set(on);
    }
}

/* -------------------------------------------- gravacao e troca de app */
static void enter_download(void)
{
    outf("OK,DL");
    vTaskDelay(pdMS_TO_TICKS(150));
    uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(100));
    REG_SET_BIT(LP_AON_SYS_CFG_REG, LP_AON_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

static bool slot_has_app(esp_partition_subtype_t sub)
{
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, sub, NULL);
    esp_app_desc_t d;
    return p && esp_ota_get_partition_description(p, &d) == ESP_OK;
}

static void to_probe(void)
{
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
    if (!p) { outf("ERR,APP sem particao da sonda"); return; }
    esp_err_t e = esp_ota_set_boot_partition(p);
    if (e != ESP_OK) { outf("ERR,APP %s", esp_err_to_name(e)); return; }
    outf("OK,APP sonda, reiniciando");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static void zb_leave(void)
{
    outf("OK,RESET ZB (sai da rede e procura de novo)");
    vTaskDelay(pdMS_TO_TICKS(100));
    if (esp_zb_lock_acquire(pdMS_TO_TICKS(2000))) {
        esp_zb_factory_reset();      /* apaga zb_storage e reinicia */
        esp_zb_lock_release();
    }
}

/* ------------------------------------------------------------ comandos */
static void handle_cmd(char *line)
{
    char *star = strrchr(line, '*');
    if (star && strlen(star) == 3) {
        uint8_t ck = 0;
        for (char *c = line; c < star; c++) ck ^= (uint8_t)*c;
        if (ck != (uint8_t)strtoul(star + 1, NULL, 16)) { outf("ERR,ck"); return; }
        *star = 0;
    }
    if (!strcmp(line, "PING")) {
        outf("OK,PONG ZigRouter " FW_VER);
    } else if (!strcmp(line, "APP")) {
        outf("OK,APP router " FW_VER ", slot sonda: %s",
             slot_has_app(ESP_PARTITION_SUBTYPE_APP_OTA_0) ? "tem app" : "vazio");
    } else if (!strcmp(line, "APP PROBE") || !strcmp(line, "APP SONDA")) {
        to_probe();
    } else if (!strcmp(line, "APP ROUTER")) {
        outf("OK,APP router (ja esta)");
    } else if (!strcmp(line, "DL")) {
        enter_download();
    } else if (!strcmp(line, "ANT EXT") || !strcmp(line, "ANT INT")) {
        set_antenna(line[4] == 'E');
        ant_save();
        outf("OK,ANT %s", s_ant_ext ? "EXT" : "INT");
    } else if (!strcmp(line, "NBR")) {
        s_want_nbr = true;
    } else if (!strncmp(line, "LED ", 4)) {
        s_led_en = line[4] == '1';
        outf("OK,LED %d", s_led_en);
    } else if (!strcmp(line, "RESET ZB")) {
        zb_leave();
    } else if (!strcmp(line, "KA")) {
    } else if (line[0]) {
        outf("ERR,cmd");
    }
}

static void cmd_task(void *arg)
{
    char line[48];
    int pos = 0;
    uint8_t c;
    for (;;) {
        if (uart_read_bytes(LINK_UART, &c, 1, pdMS_TO_TICKS(20)) == 1) {
            if (c == '\n' || c == '\r') {
                line[pos] = 0;
                if (pos) handle_cmd(line);
                pos = 0;
            } else if (pos < (int)sizeof(line) - 1) {
                line[pos++] = c;
            }
        }
    }
}

/* botao BOOT segurado 5 s: sai da rede */
static void btn_task(void *arg)
{
    int64_t t0 = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        bool down = gpio_get_level(BOOT_BTN) == 0;
        int64_t now = esp_timer_get_time();
        if (!down) { t0 = 0; s_btn_held = false; continue; }
        if (!t0) t0 = now;
        s_btn_held = now - t0 > 1000000;
        if (now - t0 > 5000000) { zb_leave(); t0 = now; }
    }
}

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << RF_SW_EN) | (1ULL << RF_ANT_SEL) | (1ULL << LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_config_t bi = {
        .pin_bit_mask = 1ULL << BOOT_BTN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&bi);
    gpio_set_level(RF_SW_EN, 0);
    ant_load();
    set_antenna(s_ant_ext);
    led_set(false);

    uart_config_t uc = {
        .baud_rate = LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(LINK_UART, 1024, 4096, 0, NULL, 0);
    uart_param_config(LINK_UART, &uc);
    uart_set_pin(LINK_UART, LINK_TX, LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    temperature_sensor_config_t tc = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tc, &s_tsens) == ESP_OK) temperature_sensor_enable(s_tsens);
    else s_tsens = NULL;

    xTaskCreate(led_task, "led", 2048, NULL, 4, NULL);

    esp_zb_platform_config_t pc = {
        .radio_config = { .radio_mode = ZB_RADIO_MODE_NATIVE },
        .host_config = { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE },
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&pc));

    vTaskDelay(pdMS_TO_TICKS(1000));
    outf("OK,BOOT ZigRouter " FW_VER " ant %s", s_ant_ext ? "EXT" : "INT");
    xTaskCreate(zb_task, "zb", 6144, NULL, 5, NULL);
    xTaskCreate(telem_task, "telem", 4096, NULL, 3, NULL);
    xTaskCreate(cmd_task, "cmd", 3072, NULL, 4, NULL);
    xTaskCreate(btn_task, "btn", 2048, NULL, 3, NULL);
}
