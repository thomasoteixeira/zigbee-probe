/*
 * TH ZigProbe — sonda 802.15.4 passiva para o Seeed XIAO ESP32-C6
 *
 * Ouve um canal Zigbee em modo promiscuo, decodifica os cabecalhos MAC/NWK
 * (que nao sao criptografados) e envia uma linha de texto por pacote para o
 * Cardputer via UART. Nao entra na rede e nao precisa da chave de rede.
 *
 * Protocolo (linhas ASCII terminadas em \n, campos separados por virgula):
 *   H,ver,ch,frames,drops,acks_1s,frames_1s          heartbeat (1 Hz)
 *   D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee
 *                                                    quadro de dados Zigbee
 *   C,ch,rssi,lqi,pan,macsrc,macdst,cmd               comando MAC (ex.: 04 data request)
 *   B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan     beacon de router/coordenador
 *   E,ch,avg,max                                     energy detect (survey)
 *   S,begin|end                                      inicio/fim do survey
 *   OK,<texto> / ERR,<texto>                         respostas a comandos
 *
 * Comandos aceitos (Cardputer -> C6):
 *   CH <11-26>   troca o canal
 *   SURVEY       varre 11..26 medindo energia e volta ao canal atual
 *   BEACON       envia um Beacon Request (todos os routers ao alcance respondem)
 *   ANT INT|EXT  seleciona antena ceramica (padrao) ou U.FL externa
 *   ECHO 0|1     espelha a saida tambem no USB (debug no Mac)
 *   PING
 *
 * Transportes: UART (cabo no header/Grove do Cardputer) e ESP-NOW (broadcast,
 * canal Wi-Fi 1). O C6 liga com ESP-NOW ativo; no primeiro comando que chegar
 * pela UART ele desliga o Wi-Fi para dar o radio inteiro ao 802.15.4.
 * Pacote ESP-NOW: "ZF1" + tipo ('L' linhas do C6 | 'C' comando) [+ seq] + texto.
 */
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_ieee802154.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_coexist.h"
#include "driver/usb_serial_jtag.h"

#define FW_VER      "0.2.1"
#define LINK_UART   UART_NUM_1
#define LINK_TX     16      /* XIAO D6 */
#define LINK_RX     17      /* XIAO D7 */
#define LINK_BAUD   460800
#define RF_SW_EN    3       /* XIAO C6: LOW liga o switch de RF */
#define RF_ANT_SEL  14      /* XIAO C6: LOW = ceramica, HIGH = U.FL */
#define DEFAULT_CH  25

typedef struct {
    uint8_t len;
    uint8_t ch;
    int8_t  rssi;
    uint8_t lqi;
    uint8_t buf[127];
} rx_item_t;

static QueueHandle_t s_rxq;
static volatile uint8_t  s_ch = DEFAULT_CH;
static volatile uint32_t s_frames, s_drops, s_acks_win, s_frames_win;
static volatile bool     s_ed_done;
static volatile int8_t   s_ed_val;
static volatile bool     s_busy;     /* durante survey */
static bool s_echo;
static uint8_t s_mac_seq = 0x5a;

/* ---------------------------------------------------------- ESP-NOW */
#define ENOW_CH 1
static const uint8_t ENOW_MAGIC[3] = {'Z', 'F', '1'};
static const uint8_t ENOW_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static volatile bool s_enow_on;
static SemaphoreHandle_t s_enow_mx;
static uint8_t s_enow_buf[250];
static int s_enow_len;           /* bytes de texto depois do cabecalho de 4 */
static QueueHandle_t s_cmdq;     /* comandos que chegaram por ESP-NOW */
static int s_last_cmd_seq = -1;
static volatile uint32_t s_enow_tx, s_enow_txerr, s_enow_rx;
static const char *s_enow_state = "init";
static void enow_flush_locked(void)
{
    if (s_enow_len <= 0) return;
    if (esp_now_send(ENOW_BCAST, s_enow_buf, 4 + s_enow_len) == ESP_OK) s_enow_tx++;
    else s_enow_txerr++;
    s_enow_len = 0;
}
static void enow_push(const char *s, int n)
{
    if (!s_enow_on || n > 240) return;
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    if (4 + s_enow_len + n > (int)sizeof(s_enow_buf)) enow_flush_locked();
    memcpy(s_enow_buf + 4 + s_enow_len, s, n);
    s_enow_len += n;
    xSemaphoreGive(s_enow_mx);
}

/* ------------------------------------------------------------ saida */
static void out_line(const char *s, int n)
{
    uart_write_bytes(LINK_UART, s, n);
    enow_push(s, n);
    if (s_echo || usb_serial_jtag_is_connected()) { fwrite(s, 1, n, stdout); fflush(stdout); }
}

static void outf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf(const char *fmt, ...)
{
    char line[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 2, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(line) - 2) n = sizeof(line) - 2;
    line[n++] = '\n';
    out_line(line, n);
}

/* ------------------------------------------------- callbacks do radio */
void esp_ieee802154_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *info)
{
    rx_item_t it;
    uint8_t len = frame[0];
    if (len > 127) len = 127;
    it.len = len;
    it.ch = info->channel;
    it.rssi = info->rssi;
    it.lqi = info->lqi;
    memcpy(it.buf, frame + 1, len);
    BaseType_t hp = pdFALSE;
    if (xQueueSendFromISR(s_rxq, &it, &hp) != pdTRUE) s_drops++;
    esp_ieee802154_receive_handle_done(frame);
    if (hp) portYIELD_FROM_ISR();
}

void esp_ieee802154_energy_detect_done(int8_t power)
{
    s_ed_val = power;
    s_ed_done = true;
}

/* ------------------------------------------------------- utilitarios */
static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline uint64_t rd64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

static void radio_listen(uint8_t ch)
{
    esp_ieee802154_set_channel(ch);
    esp_ieee802154_receive();
}

/* ------------------------------------------------ decodificador MAC/NWK */
static void process_frame(const rx_item_t *it)
{
    const uint8_t *p = it->buf;
    int n = it->len - 2;            /* sem FCS */
    if (n < 3) return;
    s_frames++;
    s_frames_win++;

    uint16_t fcf = rd16(p);
    int ftype = fcf & 7;
    bool panc = fcf & (1 << 6);
    int dm = (fcf >> 10) & 3;
    int sm = (fcf >> 14) & 3;
    int i = 3;

    if (ftype == 2) { s_acks_win++; return; }   /* ACK: sem enderecos */

    int dpan = -1, span = -1;
    int dst = -1, src = -1;
    uint64_t dstx = 0, srcx = 0;

    if (dm) {
        if (i + 2 > n) return;
        dpan = rd16(p + i); i += 2;
        if (dm == 2) { if (i + 2 > n) return; dst = rd16(p + i); i += 2; }
        else if (dm == 3) { if (i + 8 > n) return; dstx = rd64(p + i); i += 8; }
    }
    if (sm) {
        if (!panc) { if (i + 2 > n) return; span = rd16(p + i); i += 2; }
        else span = dpan;
        if (sm == 2) { if (i + 2 > n) return; src = rd16(p + i); i += 2; }
        else if (sm == 3) { if (i + 8 > n) return; srcx = rd64(p + i); i += 8; }
    }
    int pan = span >= 0 ? span : dpan;
    (void)dstx;

    if (ftype == 0) {                           /* beacon */
        if (i + 4 > n) return;
        i += 2;                                 /* superframe spec */
        uint8_t gts = p[i++];
        int gts_cnt = gts & 7;
        if (gts_cnt) { i += 1 + 3 * gts_cnt; }
        if (i >= n) return;
        uint8_t pend = p[i++];
        i += 2 * (pend & 7) + 8 * ((pend >> 4) & 7);
        if (i + 3 > n) return;
        uint8_t proto = p[i];
        uint8_t b2 = p[i + 2];
        uint64_t ext = 0;
        if (proto == 0 && i + 11 <= n) ext = rd64(p + i + 3);
        outf("B,%u,%d,%u,%04x,%04x,%d,%d,%d,%016" PRIx64,
             it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff,
             (b2 >> 2) & 1, (b2 >> 3) & 0xf, (b2 >> 7) & 1, ext);
        return;
    }

    if (ftype == 3) {                           /* comando MAC */
        uint8_t cmd = (i < n) ? p[i] : 0xff;
        if (src < 0 && sm == 3) {
            outf("C,%u,%d,%u,%04x,x%016" PRIx64 ",%04x,%02x",
                 it->ch, it->rssi, it->lqi, pan & 0xffff, srcx, dst & 0xffff, cmd);
        } else {
            outf("C,%u,%d,%u,%04x,%04x,%04x,%02x",
                 it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff, dst & 0xffff, cmd);
        }
        return;
    }

    if (ftype != 1) return;                     /* so dados daqui pra baixo */

    /* --- cabecalho NWK Zigbee --- */
    int nwksrc = -1, nwkdst = -1, radius = -1, nft = -1;
    uint64_t ieee = 0;
    if (i + 8 <= n) {
        uint16_t nfcf = rd16(p + i);
        nft = nfcf & 3;
        int ver = (nfcf >> 2) & 0xf;
        bool msec = nfcf & (1 << 9);
        bool srcroute = nfcf & (1 << 10);
        bool dext = nfcf & (1 << 11);
        bool sext = nfcf & (1 << 12);
        bool mcast = nfcf & (1 << 8);
        if (ver == 2 || ver == 3) {
            nwkdst = rd16(p + i + 2);
            nwksrc = rd16(p + i + 4);
            radius = p[i + 6];
            int j = i + 8;
            if (dext) j += 8;
            if (sext) { if (j + 8 <= n) ieee = rd64(p + j); j += 8; }
            if (mcast) j += 1;
            if (srcroute && j + 2 <= n) { int rc = p[j]; j += 2 + 2 * rc; }
            if (msec && j + 5 <= n) {
                uint8_t sc = p[j];
                bool extnonce = sc & (1 << 5);
                j += 5;                         /* sec ctrl + frame counter */
                if (extnonce && j + 8 <= n && nwksrc == src) ieee = rd64(p + j);
            }
        }
    }
    outf("D,%u,%d,%u,%04x,%04x,%04x,%04x,%04x,%d,%d,%016" PRIx64,
         it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff, dst & 0xffff,
         nwksrc & 0xffff, nwkdst & 0xffff, radius, nft, ieee);
}

/* ---------------------------------------------------- acoes de radio */
static void do_survey(void)
{
    s_busy = true;
    outf("S,begin");
    for (int ch = 11; ch <= 26; ch++) {
        esp_ieee802154_set_channel(ch);
        int sum = 0, mx = -128, k = 0;
        for (int r = 0; r < 24; r++) {
            s_ed_done = false;
            esp_ieee802154_energy_detect(250);   /* ~4 ms (simbolos de 16 us) */
            int64_t t0 = esp_timer_get_time();
            while (!s_ed_done && esp_timer_get_time() - t0 < 30000) vTaskDelay(1);
            if (s_ed_done) { sum += s_ed_val; if (s_ed_val > mx) mx = s_ed_val; k++; }
        }
        if (k) outf("E,%d,%d,%d", ch, sum / k, mx);
        else outf("E,%d,,", ch);
    }
    radio_listen(s_ch);
    outf("S,end");
    s_busy = false;
}

static void send_beacon_request(void)
{
    /* FCF 0x0803: comando MAC, destino curto, sem origem. PAN/end = broadcast */
    static uint8_t f[10];
    f[0] = 10;                       /* tamanho com FCS */
    f[1] = 0x03; f[2] = 0x08;
    f[3] = s_mac_seq++;
    f[4] = 0xff; f[5] = 0xff;        /* PAN destino */
    f[6] = 0xff; f[7] = 0xff;        /* endereco destino */
    f[8] = 0x07;                     /* Beacon Request */
    esp_ieee802154_transmit(f, false);
}

static void set_antenna(bool external)
{
    gpio_set_level(RF_ANT_SEL, external ? 1 : 0);
}

static void enow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    s_enow_rx++;
    if (len < 6 || memcmp(data, ENOW_MAGIC, 3) != 0 || data[3] != 'C') return;
    int seq = data[4];
    if (seq == s_last_cmd_seq) return;          /* o Cardputer manda cada comando 2x */
    s_last_cmd_seq = seq;
    char cmd[48];
    int n = len - 5;
    if (n > (int)sizeof(cmd) - 1) n = sizeof(cmd) - 1;
    memcpy(cmd, data + 5, n);
    cmd[n] = 0;
    xQueueSend(s_cmdq, cmd, 0);
}

#define ENOW_TRY(step, x) do { esp_err_t _e = (x); if (_e != ESP_OK) { \
        s_enow_state = step; outf("ERR,ENOW %s %s", step, esp_err_to_name(_e)); return; } } while (0)
static void enow_start(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ENOW_TRY("wifi_init", esp_wifi_init(&cfg));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    ENOW_TRY("set_mode", esp_wifi_set_mode(WIFI_MODE_STA));
    ENOW_TRY("wifi_start", esp_wifi_start());
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    /* igual ao gateway Zigbee da Espressif: sem isso o 802.15.4 em RX continuo
       segura o radio e o Wi-Fi/ESP-NOW quase nunca transmite */
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_coex_wifi_i154_enable();
#else
    outf("ERR,ENOW coexistencia desligada no build");
#endif
    ENOW_TRY("set_channel", esp_wifi_set_channel(ENOW_CH, WIFI_SECOND_CHAN_NONE));
    ENOW_TRY("now_init", esp_now_init());
    esp_now_register_recv_cb(enow_recv);
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, ENOW_BCAST, 6);
    peer.channel = ENOW_CH;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ENOW_TRY("add_peer", esp_now_add_peer(&peer));
    memcpy(s_enow_buf, ENOW_MAGIC, 3);
    s_enow_buf[3] = 'L';
    s_enow_state = "on";
    s_enow_on = true;
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    outf("OK,ENOW on canal %d mac %02x:%02x:%02x:%02x:%02x:%02x", ENOW_CH,
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void enow_stop(void)
{
    if (!s_enow_on) return;
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    s_enow_on = false;
    s_enow_len = 0;
    xSemaphoreGive(s_enow_mx);
    esp_now_deinit();
    esp_wifi_stop();
    s_enow_state = "off (cabo)";
}

static void enow_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(25));
        if (!s_enow_on) continue;
        xSemaphoreTake(s_enow_mx, portMAX_DELAY);
        if (s_enow_on) enow_flush_locked();
        xSemaphoreGive(s_enow_mx);
    }
}

/* ----------------------------------------------------------- comandos */
static void handle_cmd(char *line)
{
    for (char *c = line; *c; c++) *c = toupper((unsigned char)*c);
    if (!strncmp(line, "CH ", 3)) {
        int ch = atoi(line + 3);
        if (ch < 11 || ch > 26) { outf("ERR,canal"); return; }
        s_ch = ch;
        radio_listen(ch);
        outf("OK,CH %d", ch);
    } else if (!strcmp(line, "SURVEY")) {
        do_survey();
    } else if (!strcmp(line, "BEACON")) {
        send_beacon_request();
        outf("OK,BEACON");
    } else if (!strcmp(line, "ANT EXT")) {
        set_antenna(true);  outf("OK,ANT EXT");
    } else if (!strcmp(line, "ANT INT")) {
        set_antenna(false); outf("OK,ANT INT");
    } else if (!strncmp(line, "ECHO ", 5)) {
        s_echo = line[5] == '1'; outf("OK,ECHO %d", s_echo);
    } else if (!strcmp(line, "ENOW OFF")) {
        enow_stop(); outf("OK,ENOW OFF");
    } else if (!strcmp(line, "PING")) {
        outf("OK,PONG " FW_VER);
    } else if (line[0]) {
        outf("ERR,cmd");
    }
}

static void cmd_task(void *arg)
{
    char line[48];
    char qcmd[48];
    int pos = 0;
    uint8_t c;
    for (;;) {
        if (xQueueReceive(s_cmdq, qcmd, 0) == pdTRUE) handle_cmd(qcmd);
        if (uart_read_bytes(LINK_UART, &c, 1, pdMS_TO_TICKS(20)) == 1) {
            if (c == '\n' || c == '\r') {
                line[pos] = 0;
                if (pos) {
                    if (s_enow_on) enow_stop();     /* tem cabo: radio todo para o Zigbee */
                    handle_cmd(line);
                }
                pos = 0;
            } else if (pos < (int)sizeof(line) - 1) {
                line[pos++] = c;
            }
        }
    }
}

static void rx_task(void *arg)
{
    rx_item_t it;
    int64_t last_hb = 0;
    for (;;) {
        if (xQueueReceive(s_rxq, &it, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (!s_busy) process_frame(&it);
        }
        int64_t now = esp_timer_get_time();
        if (now - last_hb >= 1000000) {
            last_hb = now;
            outf("H," FW_VER ",%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
                 s_ch, s_frames, s_drops, s_acks_win, s_frames_win);
            outf("N,%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32, s_enow_state,
                 s_enow_tx, s_enow_txerr, s_enow_rx);
            s_acks_win = 0;
            s_frames_win = 0;
        }
    }
}

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    /* antena: liga o switch de RF e usa a ceramica */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << RF_SW_EN) | (1ULL << RF_ANT_SEL),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(RF_SW_EN, 0);
    set_antenna(false);

    uart_config_t uc = {
        .baud_rate = LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(LINK_UART, 1024, 8192, 0, NULL, 0);
    uart_param_config(LINK_UART, &uc);
    uart_set_pin(LINK_UART, LINK_TX, LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    s_rxq = xQueueCreate(64, sizeof(rx_item_t));
    s_cmdq = xQueueCreate(8, 48);
    s_enow_mx = xSemaphoreCreateMutex();
    enow_start();

    esp_ieee802154_enable();
    esp_ieee802154_set_promiscuous(true);
    esp_ieee802154_set_rx_when_idle(true);
    esp_ieee802154_set_coordinator(false);
    radio_listen(s_ch);

    vTaskDelay(pdMS_TO_TICKS(1500));   /* da tempo do monitor serial abrir */
    outf("OK,BOOT ZigProbe " FW_VER);
    xTaskCreate(rx_task, "rx", 4096, NULL, 10, NULL);
    xTaskCreate(cmd_task, "cmd", 3072, NULL, 9, NULL);
    xTaskCreate(enow_task, "enow", 3072, NULL, 8, NULL);
}
