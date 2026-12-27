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
 * "ZigRouter-C6", versao no swBuildId), Identify (LED pisca), Temperature
 * Measurement com a temperatura do chip (reporta sozinho) e, desde a v0.8, o
 * cluster proprio 0xFC10 com o atributo 0x0000 "status" (octet string, 22
 * bytes, little endian), reportado ao coordenador a cada 60 s:
 *   0 versao(1) 1 vizinhos 2 routers 3 filhos 4 melhor_lqi 5 lqi_coord
 *   6-7 proximo_salto_ate_o_coord (0xffff = sem rota) 8 custo_do_salto (0 = ?)
 *   9 ping_ok_% (255 = sem dados) 10-11 ping_ms 12-13 erros_nwk 14 nota
 *   15-18 uptime_s 19 tx_dBm 20 antena(1 = EXT) 21 routers_fortes(LQI>=150)
 *   22-24 versao do firmware (v0.9)
 *   v0.9.8 (29 bytes): 25 flags (bit0 nota pronta, bit1 proximo salto inferido
 *   pelo vizinho coordenador, sem rota na tabela, bit2 tabela de vizinhos nao
 *   lida agora: valores da leitura anterior) 26 pings tentados na janela
 *   27-28 minutos desde a entrada na rede. v0.11.3 (34 bytes): 25 bit3 = LQI
 *   refeito pelo RSSI e ativo; 29 RSSI do coordenador (int8 dBm, 127 = sem
 *   quadro dele) 30 LQI de hardware do coordenador (255 = sem) 31 modo do LQI
 *   (0 hardware, 1 RSSI) 32-33 curva (RSSI min/max, int8). Atributos
 *   gravaveis 0x0001 lqi_rssi_min (int8) 0x0002 lqi_rssi_max (int8)
 *   0x0003 lqi_mode (uint8), guardados no NVS. Desde a v0.9.8: 3 = filhos end
 *   device (antes: qualquer filho), 10-11 = 0xffff sem ping respondido,
 *   o ping zera a cada entrada na rede. Nota pronta = 10 min na rede e
 *   5+ pings tentados desde a entrada.
 * O converter externo do Z2M (z2m/zigrouter.mjs) abre isso em sensores.
 * Mgmt_Lqi e Mgmt_Rtg (networkmap com rotas) sao respondidos pela pilha.
 *
 * Ping: a cada 30 s um IEEE_addr_req ao coordenador; guarda os 10 ultimos
 * (sucesso e latencia).
 *
 * Nota de candidato (0-100), para escolher onde instalar:
 *   40 ligacao a malha: melhor LQI de router/coord (60 -> 0, 200 -> 40)
 *   30 redundancia: 10 por router/coord com LQI >= 150 (max 3)
 *   20 ping ao coordenador: 20 x sucesso, menos ate 10 se a media > 100 ms
 *   10 custo do proximo salto ate o coord: custo 1 -> 10 ... 7 -> 0
 *   >=75 OTIMO, 50-74 BOM, 30-49 FRACO, <30 RUIM
 *
 * Cabo (UART1 em D6=TX/D7=RX, 460800 8N1) e USB, linhas com "*XX":
 *   Z,ver,estado,ch,pan,short,txdbm,ant,viz,routers,filhos,melhor_lqi,temp_dC,uptime_s,nlme,saidas,
 *     ping_n,ping_ok%,ping_ms,prox_salto,custo,lqi_coord,nota,
 *     rssi_coord,lqi_hw_coord,lqi_modo,lqi_min,lqi_max,quadros (v0.11.3)
 *       a cada 1 s; estado = init|busca|rede (os 7 ultimos campos sao da v0.8)
 *   V,short,ieee,tipo,rel,lqi,rssi,custo,idade
 *       tabela de vizinhos a cada 10 s (e com o comando NBR); tipo C/R/E,
 *       rel P(pai) F(filho) I(irmao) N(nenhum) A(ex-filho)
 *   OK,... / ERR,...
 * Comandos: PING, APP, APP PROBE|APP SONDA, DL, ANT INT|EXT (fica gravado),
 *           NBR, LED 0|1, RESET ZB (sai da rede e procura de novo), KA,
 *           LQI (mostra), LQI HW, LQI RSSI [min max] (v0.11.3, fica gravado).
 *
 * Botao BOOT (GPIO9) segurado 5 s: sai da rede e procura de novo.
 * Botao BOOT 3 toques curtos em ate 3 s: volta para a sonda (APP PROBE), sem
 * cabo; o router continua no slot e a rede fica guardada (v0.9.1).
 * Botao BOOT 1 toque: troca a antena INT <-> EXT e grava (v0.9.4); o LED pisca
 * 1x = INT (ceramica, padrao), 2x = EXT (U.FL).
 *
 * OTA pelo Zigbee (v0.10): cluster OTA Upgrade (cliente) no endpoint 1,
 * fabricante 0x131B (Espressif), tipo de imagem 0xC610, versao do arquivo =
 * FW_VER em 0x00MMmmpp (0.10.0 = 0x000A00). O Z2M (aba OTA) manda o arquivo
 * ZigRouter-x.y.z.ota da release; o router grava o outro slot (se ali estava
 * a sonda, ela sai: o router instalado fica sozinho, A/B) e reinicia. Volta
 * sozinho para a versao anterior se reiniciar antes do coordenador responder
 * a um ping (rollback do bootloader; NVS zr/otav marca que veio de um OTA).
 * O rollback so existe com o bootloader da v0.10+ (imagem final/completa
 * gravada pelo cabo/Chrome); com bootloader antigo o OTA grava sem rollback.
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
#include "zcl/esp_zigbee_zcl_ota.h"
#include "esp_ieee802154.h"
#include "esp_attr.h"

#define FW_VER      "0.11.3"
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
#define CL_TH       0xFC10  /* cluster proprio: telemetria do ZigRouter */
#define ATTR_STATUS 0x0000  /* octet string com o pacote de estado (v1) */
#define ST_LEN      34      /* v0.9: versao (22-24); v0.9.8: flags, pings, minutos (25-28); v0.11.3: LQI (29-33) */
#define ATTR_LQI_MIN  0x0001  /* int8 dBm: RSSI que vira LQI 0 (gravavel, NVS) */
#define ATTR_LQI_MAX  0x0002  /* int8 dBm: RSSI que vira LQI 255 */
#define ATTR_LQI_MODE 0x0003  /* uint8: 0 = LQI do hardware, 1 = LQI pelo RSSI */
#define LQI_MIN_DEF   (-95)
#define LQI_MAX_DEF   (-45)
#define REPORT_S    60      /* report do estado ao coordenador */
#define PING_S      30      /* ping (ZDO IEEE_addr_req) ao coordenador */
#define PING_N      10      /* janela de pings para % e latencia */
#define OTA_MANUF   0x131B  /* Espressif */
#define OTA_IMG     0xC610  /* ZigRouter-C6 (o CI gera o .ota com o mesmo valor) */
#define OTA_HW      1

static const char *TAG = "zigrouter";

/* --------------------------------------------------------------- estado */
static volatile int  s_state;          /* 0 init, 1 busca, 2 rede */
static volatile bool s_identify;
static volatile bool s_btn_held;
static volatile bool s_led_en = true;
static volatile uint32_t s_nlme, s_leaves;
static bool s_ver_reported;            /* swBuildId reportado nesta entrada na rede */
static volatile int16_t s_temp_dc = 0x7fff;   /* decimos de grau */
static uint8_t s_ant_ext = 0;                 /* v0.9.4: antena interna (ceramica) por padrao */
static volatile int s_blink_n;               /* piscadas de aviso (antena) */
static volatile int64_t s_blink_t0;
static temperature_sensor_handle_t s_tsens;

/* ping ao coordenador */
static uint8_t  s_ping_ok[PING_N];
static uint16_t s_ping_ms[PING_N];
static int      s_ping_cnt, s_ping_idx;
static volatile bool s_ping_pending;
static uint32_t s_ping_seq;
static int64_t  s_ping_t0;
static bool     s_ping_started;
static int64_t  s_join_t;           /* entrada na rede (us); 0 = fora */

/* OTA (v0.10) */
static const esp_partition_t *s_ota_part;
static esp_ota_handle_t s_ota_h;
static bool     s_ota_open, s_ota_tag;
static uint32_t s_ota_off, s_ota_total, s_ota_want;   /* want = sub-elemento inteiro */
static int      s_ota_pct = -1;
static bool     s_ota_verify;       /* veio de um OTA e o coordenador ainda nao respondeu */

static uint32_t ota_file_ver(void)
{
    unsigned a = 0, b = 0, c = 0;
    sscanf(FW_VER, "%u.%u.%u", &a, &b, &c);
    return (a << 16) | (b << 8) | c;
}

static void ota_flag(uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "otav", v);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void outf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* depois de um OTA: o 1o ping respondido pelo coordenador confirma a versao
   nova (cancela o rollback) */
static void ota_confirm(void)
{
    if (!s_ota_verify) return;
    s_ota_verify = false;
    esp_ota_mark_app_valid_cancel_rollback();
    ota_flag(0);
    outf("OK,OTA versao " FW_VER " confirmada (coordenador respondeu)");
}

/* nova entrada na rede: o ping e a idade da nota comecam do zero */
static void net_joined(void)
{
    s_join_t = esp_timer_get_time();
    s_ping_cnt = s_ping_idx = 0;
    s_ping_pending = false;
}

static void ping_record(bool ok, uint32_t ms)
{
    s_ping_ok[s_ping_idx] = ok;
    s_ping_ms[s_ping_idx] = ms > 65535 ? 65535 : ms;
    s_ping_idx = (s_ping_idx + 1) % PING_N;
    if (s_ping_cnt < PING_N) s_ping_cnt++;
}

static void ping_cb(esp_zb_zdp_status_t st, esp_zb_zdo_ieee_addr_rsp_t *resp, void *ctx)
{
    if ((uint32_t)(uintptr_t)ctx != s_ping_seq || !s_ping_pending) return;   /* resposta atrasada */
    s_ping_pending = false;
    if (st == ESP_ZB_ZDP_STATUS_SUCCESS) ota_confirm();
    ping_record(st == ESP_ZB_ZDP_STATUS_SUCCESS, (uint32_t)((esp_timer_get_time() - s_ping_t0) / 1000));
}

/* roda no contexto da pilha (scheduler alarm) */
static void ping_tick(uint8_t arg)
{
    if (s_ping_pending) { s_ping_pending = false; ping_record(false, 0); }   /* sem resposta em 30 s */
    if (s_state == 2) {
        esp_zb_zdo_ieee_addr_req_param_t rq = {
            .dst_nwk_addr = 0x0000, .addr_of_interest = 0x0000, .request_type = 0, .start_index = 0,
        };
        s_ping_seq++;
        s_ping_t0 = esp_timer_get_time();
        s_ping_pending = true;
        esp_zb_zdo_ieee_addr_req(&rq, ping_cb, (void *)(uintptr_t)s_ping_seq);
    }
    esp_zb_scheduler_alarm(ping_tick, 0, PING_S * 1000);
}

static void ping_start(void)
{
    if (s_ping_started) return;
    s_ping_started = true;
    esp_zb_scheduler_alarm(ping_tick, 0, 5000);
}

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
        if (nvs_get_u8(h, "ant2", &v) == ESP_OK) s_ant_ext = v ? 1 : 0;
        nvs_close(h);
    }
}

static void ant_save(void)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "ant2", s_ant_ext);   /* chave nova na v0.9.4: padrao volta a INT */
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ------------------------------------------------------------------ LQI
 * v0.11.3. O LQI que o hardware do C6 entrega e bem mais baixo que o do
 * EFR32 (coordenador) no mesmo enlace (C6 diz 25, o coordenador diz 151).
 * O ZBOSS tira desse LQI o custo de entrada que o router anuncia no Link
 * Status; o vizinho usa como custo de saida e o enlace fica com o pior dos
 * dois: LQI baixo = custo ~7 = a malha evita o C6 mesmo ouvindo-o bem.
 * Aqui o LQI de cada quadro recebido e refeito pelo RSSI, antes de o ZBOSS
 * ver o quadro: --wrap no esp_ieee802154_receive_done (o driver chama esse
 * simbolo de dentro da interrupcao; quem o define e a camada de porte do
 * esp-zigbee-lib) e no transmit_done (LQI do ACK). Os dois lugares onde o
 * LQI mora sao ajustados: frame_info->lqi (tambem lido por
 * esp_ieee802154_get_recent_lqi) e o byte depois do RSSI no fim do quadro
 * (o driver guarda RSSI e LQI no lugar do FCS).
 * Curva linear: RSSI <= min -> 0, >= max -> 255. Sem bonus: enlace ruim
 * continua ruim. min/max/modo ficam no NVS e mudam pelo cluster 0xFC10
 * (atributos 0x0001-0x0003) ou pelo cabo (LQI ...), sem novo build.
 * Do coordenador (MAC src 0x0000) guarda RSSI e LQI do hardware para a
 * telemetria: assim da para ver se o problema era escala (RSSI bom, LQI de
 * hardware baixo) ou recepcao (RSSI ruim).
 */
static volatile int8_t  s_lqi_min = LQI_MIN_DEF, s_lqi_max = LQI_MAX_DEF;
static volatile uint8_t s_lqi_mode = 1;
static volatile uint32_t s_rx_hook;              /* quadros vistos pelo wrap */
static volatile int32_t  s_co_rssi_sum, s_co_hw_sum, s_co_n;   /* coord, no segundo */
static portMUX_TYPE s_lqi_mux = portMUX_INITIALIZER_UNLOCKED;

static IRAM_ATTR uint8_t lqi_from_rssi(int rssi)
{
    int lo = s_lqi_min, hi = s_lqi_max;
    if (hi <= lo) return 0;
    if (rssi <= lo) return 0;
    if (rssi >= hi) return 255;
    return (uint8_t)((rssi - lo) * 255 / (hi - lo));
}

/* data[0] = tamanho (com os 2 do FCS); data[len-1] = RSSI, data[len] = LQI */
static IRAM_ATTR void lqi_fix(uint8_t *data, esp_ieee802154_frame_info_t *fi, bool count)
{
    if (!data || !fi) return;
    uint8_t len = data[0] & 0x7f;
    uint8_t hw = fi->lqi;
    if (count && len >= 9) {
        /* origem MAC curta 0x0000 = coordenador (quadro de 1 salto) */
        uint16_t fcf = data[1] | (data[2] << 8);
        int dm = (fcf >> 10) & 3, sm = (fcf >> 14) & 3, ft = fcf & 7;
        int p = 4;                                  /* depois de tamanho, FCF e seq */
        if (dm == 2) p += 4; else if (dm == 3) p += 10;
        if (sm && !(fcf & 0x40)) p += 2;
        if ((ft == 1 || ft == 3) && sm == 2 && p + 1 < len && data[p] == 0 && data[p + 1] == 0) {
            portENTER_CRITICAL_ISR(&s_lqi_mux);
            s_co_rssi_sum += fi->rssi;
            s_co_hw_sum += hw;
            s_co_n++;
            portEXIT_CRITICAL_ISR(&s_lqi_mux);
        }
        s_rx_hook++;
    }
    if (s_lqi_mode != 1) return;
    uint8_t q = lqi_from_rssi(fi->rssi);
    fi->lqi = q;
    if (len >= 2 && len <= 127) data[len] = q;
}

extern void __real_esp_ieee802154_receive_done(uint8_t *data, esp_ieee802154_frame_info_t *frame_info);
extern void __real_esp_ieee802154_transmit_done(const uint8_t *frame, const uint8_t *ack,
                                                esp_ieee802154_frame_info_t *ack_frame_info);

IRAM_ATTR void __wrap_esp_ieee802154_receive_done(uint8_t *data, esp_ieee802154_frame_info_t *frame_info)
{
    lqi_fix(data, frame_info, true);
    __real_esp_ieee802154_receive_done(data, frame_info);
}

IRAM_ATTR void __wrap_esp_ieee802154_transmit_done(const uint8_t *frame, const uint8_t *ack,
                                                   esp_ieee802154_frame_info_t *ack_frame_info)
{
    lqi_fix((uint8_t *)ack, ack_frame_info, false);
    __real_esp_ieee802154_transmit_done(frame, ack, ack_frame_info);
}

static bool lqi_valid(int lo, int hi, int mode)
{
    return lo >= -110 && lo <= -50 && hi >= -80 && hi <= -10 && hi - lo >= 10 && (mode == 0 || mode == 1);
}

static void lqi_load(void)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READONLY, &h) == ESP_OK) {
        int8_t lo = LQI_MIN_DEF, hi = LQI_MAX_DEF;
        uint8_t md = 1;
        nvs_get_i8(h, "lqimin", &lo);
        nvs_get_i8(h, "lqimax", &hi);
        nvs_get_u8(h, "lqimode", &md);
        nvs_close(h);
        if (lqi_valid(lo, hi, md)) { s_lqi_min = lo; s_lqi_max = hi; s_lqi_mode = md; }
    }
}

static void lqi_save(void)
{
    nvs_handle_t h;
    if (nvs_open("zr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i8(h, "lqimin", s_lqi_min);
        nvs_set_i8(h, "lqimax", s_lqi_max);
        nvs_set_u8(h, "lqimode", s_lqi_mode);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* contexto da pilha (sem trava): espelha a curva nos atributos do 0xFC10 */
static void lqi_attrs_sync(void)
{
    int8_t lo = s_lqi_min, hi = s_lqi_max;
    uint8_t md = s_lqi_mode;
    esp_zb_zcl_set_attribute_val(EP, CL_TH, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_LQI_MIN, &lo, false);
    esp_zb_zcl_set_attribute_val(EP, CL_TH, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_LQI_MAX, &hi, false);
    esp_zb_zcl_set_attribute_val(EP, CL_TH, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_LQI_MODE, &md, false);
}

static bool lqi_set(int lo, int hi, int mode)
{
    if (!lqi_valid(lo, hi, mode)) return false;
    s_lqi_min = lo; s_lqi_max = hi; s_lqi_mode = mode;
    lqi_save();
    return true;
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
            net_joined();
            ping_start();
            outf("OK,ZB voltou para a rede ch %u pan %04x short %04x", esp_zb_get_current_channel(),
                 esp_zb_get_pan_id(), esp_zb_get_short_address());
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (st == ESP_OK) {
            s_state = 2;
            apply_tx_power();
            net_joined();
            ping_start();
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
        s_ver_reported = false;
        s_state = 1;
        s_join_t = 0;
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

static void ota_close(void)
{
    if (s_ota_open) esp_ota_abort(s_ota_h);
    s_ota_open = false;
    s_ota_tag = false;
    s_ota_off = s_ota_total = s_ota_want = 0;
    s_ota_pct = -1;
}

/* roda no contexto da pilha: nao bloquear (o apagamento e feito aos poucos) */
static esp_err_t ota_value(const esp_zb_zcl_ota_upgrade_value_message_t *m)
{
    if (m->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) return ESP_OK;
    esp_err_t e = ESP_OK;
    switch (m->upgrade_status) {
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_START: {
        ota_close();
        s_ota_part = esp_ota_get_next_update_partition(NULL);
        if (!s_ota_part) { outf("ERR,OTA sem slot livre"); return ESP_FAIL; }
        esp_app_desc_t d;
        if (esp_ota_get_partition_description(s_ota_part, &d) == ESP_OK && !strcmp(d.project_name, "zigprobe"))
            outf("OK,OTA a sonda do slot %s sai (router instalado fica sozinho)", s_ota_part->label);
        e = esp_ota_begin(s_ota_part, OTA_WITH_SEQUENTIAL_WRITES, &s_ota_h);
        if (e != ESP_OK) { outf("ERR,OTA begin %s", esp_err_to_name(e)); return e; }
        s_ota_open = true;
        outf("OK,OTA comecou: %s -> slot %s", FW_VER, s_ota_part->label);
        break;
    }
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_RECEIVE: {
        if (!s_ota_open) return ESP_FAIL;
        s_ota_total = m->ota_header.image_size;
        const uint8_t *d = m->payload;
        uint32_t n = m->payload_size;
        if (!n || !d) break;
        s_ota_off += n;
        if (!s_ota_tag) {   /* 1o bloco: sub-elemento tag(2) + tamanho(4) */
            if (n <= 6) { outf("ERR,OTA bloco curto"); return ESP_FAIL; }
            uint16_t tag = d[0] | (d[1] << 8);
            uint32_t len = d[2] | (d[3] << 8) | ((uint32_t)d[4] << 16) | ((uint32_t)d[5] << 24);
            if (tag != 0 || len + 6 > s_ota_total || len < 1024) {
                outf("ERR,OTA sub-elemento tag %u len %" PRIu32 " / %" PRIu32, tag, len, s_ota_total);
                return ESP_FAIL;
            }
            s_ota_tag = true;
            s_ota_want = len + 6;
            d += 6;
            n -= 6;
        }
        e = esp_ota_write(s_ota_h, d, n);
        if (e != ESP_OK) { outf("ERR,OTA write %s", esp_err_to_name(e)); return e; }
        int pct = s_ota_want ? (int)(100ULL * s_ota_off / s_ota_want) : 0;
        if (pct / 10 != s_ota_pct / 10) outf("OK,OTA %d%%", pct);
        s_ota_pct = pct;
        break;
    }
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_CHECK:
        e = (s_ota_open && s_ota_tag && s_ota_off == s_ota_want) ? ESP_OK : ESP_FAIL;
        if (e != ESP_OK) outf("ERR,OTA tamanho %" PRIu32 " / %" PRIu32, s_ota_off, s_ota_want);
        break;
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_FINISH:
        if (!s_ota_open) return ESP_FAIL;
        s_ota_open = false;
        e = esp_ota_end(s_ota_h);          /* confere checksum + SHA-256 */
        if (e == ESP_OK) e = esp_ota_set_boot_partition(s_ota_part);
        if (e != ESP_OK) { outf("ERR,OTA imagem %s", esp_err_to_name(e)); ota_close(); return e; }
        ota_flag(1);
        outf("OK,OTA gravado e conferido (%" PRIu32 " bytes), reiniciando", s_ota_total);
        vTaskDelay(pdMS_TO_TICKS(300));
        esp_restart();
        break;
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ABORT:
    case ESP_ZB_ZCL_OTA_UPGRADE_STATUS_ERROR:
        if (s_ota_open) outf("ERR,OTA interrompido em %" PRIu32 " / %" PRIu32, s_ota_off, s_ota_total);
        ota_close();
        break;
    default:
        break;
    }
    return e;
}

static esp_err_t action_cb(esp_zb_core_action_callback_id_t id, const void *msg)
{
    switch (id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID: {
        /* Z2M escreveu a curva do LQI no 0xFC10 */
        const esp_zb_zcl_set_attr_value_message_t *m = msg;
        if (!m || m->info.cluster != CL_TH || !m->attribute.data.value) return ESP_OK;
        int lo = s_lqi_min, hi = s_lqi_max, md = s_lqi_mode;
        if (m->attribute.id == ATTR_LQI_MIN) lo = *(int8_t *)m->attribute.data.value;
        else if (m->attribute.id == ATTR_LQI_MAX) hi = *(int8_t *)m->attribute.data.value;
        else if (m->attribute.id == ATTR_LQI_MODE) md = *(uint8_t *)m->attribute.data.value;
        else return ESP_OK;
        if (lqi_set(lo, hi, md)) outf("OK,LQI %s %d %d (Zigbee)", md ? "RSSI" : "HW", lo, hi);
        else outf("ERR,LQI invalido (Zigbee): %d %d %d, fica %d %d %d", lo, hi, md, s_lqi_min, s_lqi_max, s_lqi_mode);
        lqi_attrs_sync();
        return ESP_OK;
    }
    case ESP_ZB_CORE_OTA_UPGRADE_VALUE_CB_ID:
        return ota_value((const esp_zb_zcl_ota_upgrade_value_message_t *)msg);
    case ESP_ZB_CORE_OTA_UPGRADE_QUERY_IMAGE_RESP_CB_ID: {
        const esp_zb_zcl_ota_upgrade_query_image_resp_message_t *r = msg;
        if (r->info.status == ESP_ZB_ZCL_STATUS_SUCCESS)
            outf("OK,OTA imagem oferecida: versao %06" PRIx32 " (%" PRIu32 " bytes)", r->file_version, r->image_size);
        if (s_ota_verify) { outf("ERR,OTA recusado: versao atual ainda nao confirmada (sem ping)"); return ESP_FAIL; }
        return ESP_OK;
    }
    default:
        return ESP_OK;
    }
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
    static char swb[sizeof(FW_VER) + 1];   /* tamanho calculado: 0.10.0 tem 6 */
    swb[0] = (char)(sizeof(FW_VER) - 1);
    memcpy(swb + 1, FW_VER, sizeof(FW_VER));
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
    /* telemetria propria: octet string (1o byte = tamanho) */
    static uint8_t st0[ST_LEN + 1] = {ST_LEN, 1};
    esp_zb_attribute_list_t *th = esp_zb_zcl_attr_list_create(CL_TH);
    esp_zb_custom_cluster_add_custom_attr(th, ATTR_STATUS, ESP_ZB_ZCL_ATTR_TYPE_OCTET_STRING,
                                          ESP_ZB_ZCL_ATTR_ACCESS_READ_ONLY | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, st0);
    /* curva do LQI (v0.11.3), gravavel pelo Z2M */
    static int8_t a_lo, a_hi;
    static uint8_t a_md;
    a_lo = s_lqi_min; a_hi = s_lqi_max; a_md = s_lqi_mode;
    esp_zb_custom_cluster_add_custom_attr(th, ATTR_LQI_MIN, ESP_ZB_ZCL_ATTR_TYPE_S8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &a_lo);
    esp_zb_custom_cluster_add_custom_attr(th, ATTR_LQI_MAX, ESP_ZB_ZCL_ATTR_TYPE_S8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &a_hi);
    esp_zb_custom_cluster_add_custom_attr(th, ATTR_LQI_MODE, ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &a_md);
    esp_zb_cluster_list_add_custom_cluster(cl, th, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    /* OTA Upgrade cliente (v0.10): o Z2M atualiza pela aba OTA */
    esp_zb_ota_cluster_cfg_t ocfg = {
        .ota_upgrade_file_version = ota_file_ver(),
        .ota_upgrade_downloaded_file_ver = 0xFFFFFFFF,
        .ota_upgrade_manufacturer = OTA_MANUF,
        .ota_upgrade_image_type = OTA_IMG,
    };
    esp_zb_attribute_list_t *ota = esp_zb_ota_cluster_create(&ocfg);
    esp_zb_zcl_ota_upgrade_client_variable_t ovar = {
        .timer_query = ESP_ZB_ZCL_OTA_UPGRADE_QUERY_TIMER_COUNT_DEF,
        .hw_version = OTA_HW,
        .max_data_size = 64,
    };
    uint16_t osrv = 0xffff;
    uint8_t oep = 0xff;
    esp_zb_ota_cluster_add_attr(ota, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_CLIENT_DATA_ID, &ovar);
    esp_zb_ota_cluster_add_attr(ota, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ADDR_ID, &osrv);
    esp_zb_ota_cluster_add_attr(ota, ESP_ZB_ZCL_ATTR_OTA_UPGRADE_SERVER_ENDPOINT_ID, &oep);
    esp_zb_cluster_list_add_ota_cluster(cl, ota, ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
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

        /* tabela de vizinhos; sem a trava da pilha fica a leitura anterior
           (marcada), nunca "zero vizinhos" inventado */
        static int n = 0;
        bool stale = false;
        int nr = nbr_read();
        if (nr >= 0) n = nr; else stale = true;
        int routers = 0, kids = 0, best = 0, strong = 0, coord_lqi = 0;
        for (int i = 0; i < n; i++) {
            if (s_nbr[i].type <= 1) {
                routers++;
                if (s_nbr[i].lqi > best) best = s_nbr[i].lqi;
                if (s_nbr[i].lqi >= 150) strong++;
            }
            if (s_nbr[i].sa == 0x0000) coord_lqi = s_nbr[i].lqi;
            if (s_nbr[i].rel == 1 && s_nbr[i].type == 2) kids++;   /* filho end device */
        }

        /* RSSI e LQI do hardware dos quadros do coordenador (media ~1 min) */
        static int32_t co_rssi16 = 0, co_hw16 = 0;   /* x16 */
        static int64_t co_last = 0;
        {
            int32_t rs, hs, cn;
            portENTER_CRITICAL(&s_lqi_mux);
            rs = s_co_rssi_sum; hs = s_co_hw_sum; cn = s_co_n;
            s_co_rssi_sum = s_co_hw_sum = s_co_n = 0;
            portEXIT_CRITICAL(&s_lqi_mux);
            if (cn) {
                int32_t r16 = rs * 16 / cn, h16 = hs * 16 / cn;
                if (!co_last || now - co_last > 120000000LL) { co_rssi16 = r16; co_hw16 = h16; }
                else { co_rssi16 += (r16 - co_rssi16) / 8; co_hw16 += (h16 - co_hw16) / 8; }
                co_last = now;
            }
        }
        bool co_ok = co_last && now - co_last <= 300000000LL;   /* 5 min sem quadro = desconhecido */
        int co_rssi = co_ok ? (co_rssi16 - 8) / 16 : 127;      /* arredonda (negativo) */
        int co_hw = co_ok ? (co_hw16 + 8) / 16 : -1;

        /* proximo salto ate o coordenador e o custo desse link */
        uint16_t nh = 0xffff;
        if (s_state == 2 && esp_zb_lock_acquire(pdMS_TO_TICKS(500))) {
            esp_zb_nwk_info_iterator_t it = ESP_ZB_NWK_INFO_ITERATOR_INIT;
            esp_zb_nwk_route_info_t ri;
            while (esp_zb_nwk_get_next_route(&it, &ri) == ESP_OK) {
                if (ri.dest_addr == 0x0000 && ri.flags.status == ESP_ZB_NWK_ROUTE_STATE_ACTIVE) { nh = ri.next_hop_addr; break; }
            }
            esp_zb_lock_release();
        }
        bool inferred = false;
        if (nh == 0xffff && coord_lqi) { nh = 0x0000; inferred = true; }   /* coordenador vizinho: supoe direto */
        int cost = 0;
        for (int i = 0; i < n; i++) if (s_nbr[i].sa == nh) cost = s_nbr[i].cost;

        /* ping */
        int pn = s_ping_cnt, pok = 0;
        uint32_t pms = 0;
        for (int i = 0; i < pn; i++) if (s_ping_ok[i]) { pok++; pms += s_ping_ms[i]; }
        int ok_pct = pn ? pok * 100 / pn : 255;
        uint32_t avg_ms = pok ? pms / pok : 0;

        /* nota de candidato 40/30/20/10 */
        int sc = 0;
        if (s_state == 2) {
            int a = best <= 60 ? 0 : best >= 200 ? 40 : (best - 60) * 40 / 140;
            int b = 10 * (strong > 3 ? 3 : strong);
            int c = 0;
            if (pn) {
                c = 20 * pok / pn;
                if (avg_ms > 100) c -= (int)((avg_ms - 100) / 40 > 10 ? 10 : (avg_ms - 100) / 40);
                if (c < 0) c = 0;
            }
            int d = (cost >= 1 && cost <= 7) ? 10 * (7 - cost) / 6 : 0;
            sc = a + b + c + d;
        }

        /* report do estado ao coordenador */
        static int64_t last_rep = 0;
        if (s_state == 2 && now - last_rep > REPORT_S * 1000000LL) {
            last_rep = now;
            uint8_t st[ST_LEN + 1];
            uint32_t up = (uint32_t)(now / 1000000);
            uint32_t nl = s_nlme > 65535 ? 65535 : s_nlme;
            int8_t txp = 0;
            st[0] = ST_LEN;
            uint8_t *q = st + 1;
            q[0] = 1;
            q[1] = n < 0 ? 0 : n; q[2] = routers; q[3] = kids; q[4] = best; q[5] = coord_lqi;
            q[6] = nh & 0xff; q[7] = nh >> 8; q[8] = cost;
            q[9] = ok_pct; q[10] = avg_ms & 0xff; q[11] = (avg_ms >> 8) & 0xff;
            q[12] = nl & 0xff; q[13] = nl >> 8; q[14] = sc;
            q[15] = up & 0xff; q[16] = (up >> 8) & 0xff; q[17] = (up >> 16) & 0xff; q[18] = up >> 24;
            q[20] = s_ant_ext; q[21] = strong;
            if (!pok) { q[10] = 0xff; q[11] = 0xff; }      /* sem resposta: latencia desconhecida */
            uint32_t in_s = s_join_t ? (uint32_t)((now - s_join_t) / 1000000) : 0;
            uint32_t in_min = in_s / 60 > 65535 ? 65535 : in_s / 60;
            q[25] = (in_s >= 600 && pn >= 5 ? 1 : 0) | (inferred ? 2 : 0) | (stale ? 4 : 0) |
                    (s_lqi_mode == 1 && s_rx_hook ? 8 : 0);
            /* v0.11.3: 29 RSSI do coord (int8, 127 = sem quadro) 30 LQI de hardware do coord
               (255 = sem) 31 modo do LQI 32-33 curva (RSSI min/max, int8) */
            q[29] = (uint8_t)(int8_t)co_rssi; q[30] = co_hw < 0 ? 255 : co_hw > 254 ? 254 : co_hw;
            q[31] = s_lqi_mode; q[32] = (uint8_t)s_lqi_min; q[33] = (uint8_t)s_lqi_max;
            q[26] = pn;
            q[27] = in_min & 0xff; q[28] = in_min >> 8;
            {   /* versao do firmware: o converter atualiza o softwareBuildID do Z2M */
                unsigned vM = 0, vm = 0, vp = 0;
                sscanf(FW_VER, "%u.%u.%u", &vM, &vm, &vp);
                q[22] = vM; q[23] = vm; q[24] = vp;
            }
            if (esp_zb_lock_acquire(pdMS_TO_TICKS(500))) {
                esp_zb_get_tx_power(&txp);
                q[19] = (uint8_t)txp;
                esp_zb_zcl_set_attribute_val(EP, CL_TH, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ATTR_STATUS, st, false);
                esp_zb_zcl_report_attr_cmd_t r = {0};
                r.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
                r.zcl_basic_cmd.dst_endpoint = 1;
                r.zcl_basic_cmd.src_endpoint = EP;
                r.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
                r.clusterID = CL_TH;
                r.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
                r.attributeID = ATTR_STATUS;
                esp_zb_zcl_report_attr_cmd_req(&r);
                /* versao (swBuildId) uma vez por entrada na rede: o Z2M so le
                   o Basic na entrevista e continuava mostrando a versao antiga
                   depois de regravar; o report atualiza o softwareBuildID */
                if (!s_ver_reported) {
                    esp_zb_zcl_report_attr_cmd_t v = r;
                    v.clusterID = ESP_ZB_ZCL_CLUSTER_ID_BASIC;
                    v.attributeID = ESP_ZB_ZCL_ATTR_BASIC_SW_BUILD_ID;
                    if (esp_zb_zcl_report_attr_cmd_req(&v) == ESP_OK) s_ver_reported = true;
                }
                esp_zb_lock_release();
            }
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
        outf("Z," FW_VER ",%s,%u,%04x,%04x,%d,%s,%d,%d,%d,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32
             ",%d,%d,%" PRIu32 ",%04x,%d,%d,%d,%d,%d,%s,%d,%d,%" PRIu32,
             stn[s_state], ch, pan, sa, tx, s_ant_ext ? "EXT" : "INT", n < 0 ? 0 : n, routers, kids, best,
             s_temp_dc, (uint32_t)(now / 1000000), s_nlme, s_leaves,
             pn, ok_pct == 255 ? -1 : ok_pct, avg_ms, nh, cost, coord_lqi, sc,
             co_ok ? co_rssi : 0, co_hw, s_lqi_mode ? "RSSI" : "HW", s_lqi_min, s_lqi_max, s_rx_hook);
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
        else if (s_blink_n && ms - s_blink_t0 / 1000 < 400 * s_blink_n)
            on = ((ms - s_blink_t0 / 1000) % 400) < 200;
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

/* v0.9.11: sonda e router podem estar em qualquer um dos dois slots (a
   gravacao sem fio troca os dois de lugar). Acha o app pelo nome do projeto. */
static const esp_partition_t *slot_named(const char *name, esp_app_desc_t *out)
{
    const esp_partition_subtype_t subs[] = {ESP_PARTITION_SUBTYPE_APP_OTA_0, ESP_PARTITION_SUBTYPE_APP_OTA_1};
    for (int i = 0; i < 2; i++) {
        const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, subs[i], NULL);
        esp_app_desc_t d;
        if (p && esp_ota_get_partition_description(p, &d) == ESP_OK && !strcmp(d.project_name, name)) {
            if (out) *out = d;
            return p;
        }
    }
    return NULL;
}

static void boot_slot(const esp_partition_t *p, const char *what)
{
    esp_err_t e = esp_ota_set_boot_partition(p);
    if (e != ESP_OK) { outf("ERR,APP %s %s", p->label, esp_err_to_name(e)); return; }
    outf("OK,APP %s, reiniciando", what);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static void to_probe(void)
{
    const esp_partition_t *p = slot_named("zigprobe", NULL);
    if (!p) { outf("ERR,APP sem sonda no outro slot"); return; }
    boot_slot(p, "sonda");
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
        esp_app_desc_t d;
        if (slot_named("zigprobe", &d)) outf("OK,APP router " FW_VER " / sonda %.31s", d.version);
        else outf("OK,APP router " FW_VER " / sonda vazio");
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
    } else if (!strcmp(line, "LQI") || !strncmp(line, "LQI ", 4)) {
        int lo = s_lqi_min, hi = s_lqi_max, md = s_lqi_mode, ok = 1;
        if (!strcmp(line, "LQI HW")) md = 0;
        else if (!strcmp(line, "LQI RSSI")) md = 1;
        else if (!strncmp(line, "LQI RSSI ", 9)) { md = 1; ok = sscanf(line + 9, "%d %d", &lo, &hi) == 2; }
        else if (line[3]) ok = 0;
        if (line[3] && !(ok && lqi_set(lo, hi, md))) { outf("ERR,LQI HW | LQI RSSI [min max] (min -110..-50, max -80..-10)"); return; }
        if (line[3] && esp_zb_lock_acquire(pdMS_TO_TICKS(1000))) { lqi_attrs_sync(); esp_zb_lock_release(); }
        outf("OK,LQI %s %d %d (quadros %" PRIu32 ")", s_lqi_mode ? "RSSI" : "HW", s_lqi_min, s_lqi_max, s_rx_hook);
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

/* botao BOOT segurado 5 s: sai da rede; 3 toques curtos: volta para a sonda */
static void btn_task(void *arg)
{
    int64_t t0 = 0, last = 0;
    int taps = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        bool down = gpio_get_level(BOOT_BTN) == 0;
        int64_t now = esp_timer_get_time();
        /* 1,2 s sem novo toque: decide. 1 = antena, 3+ = sonda, 2 = nada */
        if (taps && !down && now - last > 1200000) {
            if (taps == 1) {
                set_antenna(!s_ant_ext);
                ant_save();
                outf("OK,ANT %s (botao)", s_ant_ext ? "EXT" : "INT");
                s_blink_n = s_ant_ext ? 2 : 1;
                s_blink_t0 = now;
            } else if (taps >= 3) {
                to_probe();
            }
            taps = 0;
        }
        if (!down) {
            if (t0 && now - t0 < 600000) { taps++; last = now; }   /* toque curto */
            t0 = 0; s_btn_held = false; continue;
        }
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

    /* rollback (v0.10): versao vinda de um OTA so vale depois de entrar na rede;
       vinda da sonda/cabo vale na hora */
    esp_ota_img_states_t ost;
    bool pend = esp_ota_get_state_partition(esp_ota_get_running_partition(), &ost) == ESP_OK &&
                ost == ESP_OTA_IMG_PENDING_VERIFY;
    uint8_t ov = 0;
    nvs_handle_t oh;
    if (nvs_open("zr", NVS_READONLY, &oh) == ESP_OK) { nvs_get_u8(oh, "otav", &ov); nvs_close(oh); }
    if (pend && ov) s_ota_verify = true;
    else {
        if (pend) esp_ota_mark_app_valid_cancel_rollback();
        if (ov) ota_flag(0);    /* bootloader sem rollback: nada a confirmar */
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
    lqi_load();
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
    outf("OK,BOOT ZigRouter " FW_VER " ant %s%s", s_ant_ext ? "EXT" : "INT",
         s_ota_verify ? " (OTA: confirma no 1o ping ao coordenador)" : "");
    xTaskCreate(zb_task, "zb", 6144, NULL, 5, NULL);
    xTaskCreate(telem_task, "telem", 4096, NULL, 3, NULL);
    xTaskCreate(cmd_task, "cmd", 3072, NULL, 4, NULL);
    xTaskCreate(btn_task, "btn", 3072, NULL, 3, NULL);
}
