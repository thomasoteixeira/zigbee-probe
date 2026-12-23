/*
 * TH ZigProbe — sonda 802.15.4 passiva para o Seeed XIAO ESP32-C6
 *
 * Ouve um canal Zigbee em modo promiscuo, decodifica os cabecalhos MAC/NWK
 * (que nao sao criptografados) e manda o resultado para o Cardputer.
 * Nao entra na rede e nao precisa da chave de rede.
 *
 * Protocolo (linhas ASCII terminadas em "*XX\n", XX = XOR dos caracteres
 * antes do '*', em hex; campos separados por virgula):
 *   H,ver,ch,frames,drops,acks_1s,frames_1s,wch,air_us,up_s,undec,agg_over   heartbeat (1 Hz);
 *     (v0.9.9: up_s = segundos ligado, conta heartbeats distintos; undec = quadros
 *      com cabecalho MAC que nao decodificamos (versao 2, IE, seguranca MAC):
 *      entram no airtime mas sem origem; agg_over = origens sem lugar no resumo)
 *                                    air_us = tempo de ar de todos os quadros
 *                                    ouvidos no ultimo segundo (inclui ACKs)
 *   N,estado,tx,txerr,rx,wch,intervalo,janela        status do ESP-NOW (1 Hz)
 *   D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee,len (so cabo)
 *   C,ch,rssi,lqi,pan,macsrc,macdst,cmd,len                          (so cabo)
 *   B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan,len                (so cabo)
 *   R,ch,src,pan,n,rssi_med,rssi_max,lqi,flags,ieee,bytes
 *                                    resumo por transmissor (MAC), 1x/s, so
 *                                    ESP-NOW; flags 1=beacon 2=dados 4=cmd MAC
 *   O,ch,nwksrc,pan,n                quadros de dados por ORIGEM (NWK), 1x/s,
 *                                    so ESP-NOW (no cabo sai no D)
 *   E,ch,avg,max                     energy detect (survey)
 *   I,ch,n,avg,p50,p90,max,busy      energy detect no canal atual (comando ED);
 *                                    busy = % das amostras >= -82 dBm
 *   P,ch,pan,extpan,n,rssi_max       rede achada pelo SCAN
 *   S,begin|end|scan_begin|scan_end  inicio/fim do survey e do scan
 *   OK,<texto> / ERR,<texto>         respostas a comandos
 *
 * Comandos aceitos (Cardputer -> C6):
 *   CH <11-26>        troca o canal Zigbee
 *   ED [n]            n amostras de 4 ms de energia no canal atual (padrao 40)
 *   SCAN              beacon request em 11..26, lista as redes (P) e volta
 *   SURVEY            varre 11..26 medindo energia e volta ao canal atual
 *   BEACON            envia um Beacon Request (todos os routers respondem)
 *   ANT INT|EXT       antena ceramica (padrao) ou U.FL externa
 *   ECHO 0|1          espelha a saida tambem no USB
 *   ENOW ON|OFF       liga/desliga o ESP-NOW
 *   WCH <1-13>        canal Wi-Fi do ESP-NOW
 *   ENOW WIN <i> <j>  Wi-Fi acorda j ms a cada i ms (0 0 = sempre acordado)
 *   LED 0|1           apaga/liga o LED
 *   DL                reinicia no bootloader da ROM (o Cardputer grava o C6
 *                     pelo cabo, protocolo do esptool, 115200 em D6/D7)
 *   APP               diz qual app esta rodando e se o slot do router tem app
 *   APP ROUTER|PROBE  troca o app de boot (ota_1 router / ota_0 sonda) e reinicia
 *   KA                keepalive silencioso (o Cardputer manda a cada 3 s)
 *   PING
 * Comandos podem vir com "*XX" no fim (mesmo checksum); se vier errado, ERR,ck.
 *
 * Transportes: UART (cabo no header/Grove do Cardputer), USB-Serial-JTAG
 * (computador ou o Dial como USB Host CDC-ACM; v0.7.1) e ESP-NOW (broadcast).
 * Comando pelo USB vale igual ao do cabo: *XX opcional, o primeiro desliga o
 * ESP-NOW (menos ENOW/WCH) e a resposta sai nos dois (UART e USB). DTR/RTS
 * nao sao tratados pelo firmware: so o hardware/ROM reage a eles (reset e
 * modo de gravacao pelo USB continuam funcionando).
 * O C6 liga com ESP-NOW no canal Wi-Fi 1. O Cardputer depois pede WCH para o
 * canal Wi-Fi que ele monitora (13 para Zigbee 25). Sem keepalive por 12 s o
 * C6 volta sozinho para o canal 1. O primeiro comando que chega pela UART
 * desliga o ESP-NOW (radio todo para o Zigbee); dai em diante so ENOW ON/OFF.
 *
 * Pacotes ESP-NOW ("ZF2" + tipo):
 *   'L' seq16(LE) texto      linhas do C6 (seq detecta perda no Cardputer)
 *   'C' seq8 texto           comando do Cardputer
 *   'A' seq8                 confirmacao do comando (o Cardputer reenvia ate chegar)
 *   'F' op off32 dados       gravacao do slot do router sem cabo (v0.9.1, ver fw_task)
 *   'Y' seq8                 ocupada: o comando veio de outro controlador (v0.9.6)
 * Dono (v0.9.6): a sonda obedece a um controlador por vez (MAC de origem).
 * O primeiro 'C'/'F' vira dono; ele perde a vez depois de 12 s sem mandar
 * nada (o KA de 3 s segura). Comando de outro MAC recebe 'Y' (e 'F' recebe
 * status 5) e nao e executado. As linhas 'L' continuam em broadcast: quem
 * escuta filtra pelo MAC da sonda.
 *
 * LED (amarelo, GPIO15), em ordem de prioridade:
 *   3 piscadas rapidas            ligou
 *   pisca rapido (10 Hz)          survey/scan em andamento
 *   5 piscadas a cada 2 s         erro no Wi-Fi/ESP-NOW
 *   aceso 1 s / apagado 1 s       nenhum quadro Zigbee nos ultimos 5 s
 *   aceso fixo, cintilando        cabo ligado (cada quadro Zigbee apaga 15 ms)
 *   2 piscadas a cada 2 s         ESP-NOW com o Cardputer
 *   1 piscada a cada 2 s          sozinho, esperando o Cardputer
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
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_ieee802154.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_coexist.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "soc/soc.h"
#include "soc/lp_aon_reg.h"

#define FW_VER      "0.11.1"
#define LINK_UART   UART_NUM_1
#define LINK_TX     16      /* XIAO D6 */
#define LINK_RX     17      /* XIAO D7 */
#define LINK_BAUD   460800
#define RF_SW_EN    3       /* XIAO C6: LOW liga o switch de RF */
#define RF_ANT_SEL  14      /* XIAO C6: LOW = ceramica, HIGH = U.FL */
#define LED_PIN     15      /* XIAO C6: LED amarelo do usuario */
#define LED_ON      0       /* acende com nivel baixo */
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
static volatile uint32_t s_frames, s_drops, s_acks_win, s_frames_win, s_undec;
static volatile bool     s_ed_done;
static volatile int8_t   s_ed_val;
static volatile bool     s_busy;     /* durante survey/ED */
static volatile bool     s_scanning; /* durante SCAN: so beacons */
static volatile bool     s_cmp;      /* durante CMP (v0.11): so beacons, linha K */
static volatile uint32_t s_air_win;  /* us de ar no ultimo segundo */
static bool s_echo;
static bool s_usb_ok;      /* driver do USB-Serial-JTAG instalado */
static uint8_t s_mac_seq = 0x5a;

/* ultimo sinal de vida de cada lado (us, esp_timer) */
static volatile int64_t s_last_uart_cmd = -100000000;
static volatile int64_t s_last_enow_cmd = -100000000;
static volatile int64_t s_last_frame    = 0;
static bool s_uart_seen;

/* ---------------------------------------------------------- ESP-NOW */
static const uint8_t ENOW_MAGIC[3] = {'Z', 'F', '2'};
static const uint8_t ENOW_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
#define ENOW_HDR 6               /* magic(3) + 'L' + seq16 */
static volatile bool s_enow_on;
static volatile bool s_fw_busy;     /* gravando o slot do router: sem linhas no ar */
static bool s_wifi_ready;
static volatile bool s_enow_err;
static SemaphoreHandle_t s_enow_mx;
static uint8_t s_enow_buf[250];
static int s_enow_len;           /* bytes de texto depois do cabecalho */
static uint16_t s_enow_seq;
static uint8_t s_wch = 1;        /* canal Wi-Fi do ESP-NOW */
static uint16_t s_win_int = 2000, s_win_len = 150;
static volatile uint32_t s_enow_tx, s_enow_txerr, s_enow_rx;
static const char *s_enow_state = "init";

typedef struct { uint8_t seq; bool dup; char txt[48]; } enow_cmd_t;
static QueueHandle_t s_cmdq;     /* comandos que chegaram por ESP-NOW */
static int s_last_cmd_seq = -1;
static uint8_t s_owner[6];       /* controlador dono (MAC); valido se s_owner_t > 0 */
static volatile int64_t s_owner_t;
#define OWNER_US 12000000LL

/* true se o MAC pode mandar; vira dono se nao ha dono vivo. Callback do Wi-Fi. */
static bool owner_ok(const uint8_t *mac)
{
    int64_t now = esp_timer_get_time();
    bool alive = s_owner_t > 0 && (now - s_owner_t < OWNER_US || s_fw_busy);
    if (alive && memcmp(mac, s_owner, 6)) return false;
    if (!alive || memcmp(mac, s_owner, 6)) {
        memcpy(s_owner, mac, 6);
        s_last_cmd_seq = -1;     /* sequencia e do dono novo */
    }
    s_owner_t = now;
    return true;
}

static void enow_flush_locked(void)
{
    if (s_enow_len <= 0) return;
    s_enow_buf[4] = s_enow_seq & 0xff;
    s_enow_buf[5] = s_enow_seq >> 8;
    if (esp_now_send(ENOW_BCAST, s_enow_buf, ENOW_HDR + s_enow_len) == ESP_OK) {
        s_enow_tx++;
        s_enow_seq++;            /* so conta o que saiu: perda no Cardputer = ar */
    } else {
        s_enow_txerr++;
    }
    s_enow_len = 0;
}

static void enow_push(const char *s, int n)
{
    if (!s_enow_on || s_fw_busy || n > (int)sizeof(s_enow_buf) - ENOW_HDR) return;
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    if (s_enow_on) {
        if (ENOW_HDR + s_enow_len + n > (int)sizeof(s_enow_buf)) enow_flush_locked();
        memcpy(s_enow_buf + ENOW_HDR + s_enow_len, s, n);
        s_enow_len += n;
    }
    xSemaphoreGive(s_enow_mx);
}

static void enow_send_ack(uint8_t seq, char t)
{
    uint8_t b[5] = {'Z', 'F', '2', (uint8_t)t, seq};
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    if (s_enow_on) esp_now_send(ENOW_BCAST, b, sizeof(b));
    xSemaphoreGive(s_enow_mx);
}

/* ------------------------------------------------------------ saida */
static void out_uart(const char *s, int n)
{
    uart_write_bytes(LINK_UART, s, n);
    /* USB: escrita direta no driver, sem esperar (host que nao le nao trava a sonda) */
    if (s_usb_ok && (s_echo || usb_serial_jtag_is_connected())) usb_serial_jtag_write_bytes(s, n, 0);
}

/* dest: 1 = cabo/USB, 2 = ESP-NOW, 3 = os dois */
static void voutf(int dest, const char *fmt, va_list ap)
{
    char line[200];
    int n = vsnprintf(line, sizeof(line) - 5, fmt, ap);
    if (n < 0) return;
    if (n > (int)sizeof(line) - 5) n = sizeof(line) - 5;
    uint8_t ck = 0;
    for (int i = 0; i < n; i++) ck ^= (uint8_t)line[i];
    static const char hx[] = "0123456789ABCDEF";
    line[n++] = '*';
    line[n++] = hx[ck >> 4];
    line[n++] = hx[ck & 15];
    line[n++] = '\n';
    if (dest & 1) out_uart(line, n);
    if (dest & 2) enow_push(line, n);
}

static void outf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); voutf(3, fmt, ap); va_end(ap);
}
/* linha por quadro: so no cabo (no ESP-NOW vai o resumo R) */
static void outf_frame(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf_frame(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); voutf(1, fmt, ap); va_end(ap);
}
static void outf_enow(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf_enow(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt); voutf(2, fmt, ap); va_end(ap);
}

/* ------------------------------------------------------- resumo (ESP-NOW) */
#define AGG_MAX 112
typedef struct {
    uint16_t src, pan;
    uint8_t  ch;                /* canal da captura (nao o canal na hora do envio) */
    uint16_t n;
    int32_t  rsum;
    int8_t   rmax;
    uint8_t  lqi;
    uint8_t  flags;
    uint64_t ieee;
    uint32_t bytes;
} agg_t;
static agg_t s_agg[AGG_MAX];
static int s_nagg;
static uint32_t s_agg_over;

/* quadros de dados por origem NWK (quem gera o trafego, mesmo repetido por routers) */
#define ORG_MAX 112
typedef struct { uint16_t src, pan; uint8_t ch; uint16_t n; } org_t;
static org_t s_org[ORG_MAX];
static int s_norg;

static void org_add(uint8_t ch, uint16_t src, uint16_t pan)
{
    if (!s_enow_on || src == 0xffff) return;
    for (int i = 0; i < s_norg; i++)
        if (s_org[i].src == src && s_org[i].pan == pan && s_org[i].ch == ch) { if (s_org[i].n < 0xffff) s_org[i].n++; return; }
    if (s_norg >= ORG_MAX) { s_agg_over++; return; }
    s_org[s_norg++] = (org_t){src, pan, ch, 1};
}

static void agg_add(uint8_t ch, uint16_t src, uint16_t pan, int rssi, int lqi, uint8_t flag, uint64_t ieee, int len)
{
    if (!s_enow_on) return;
    if (src == 0xffff || src == 0xfffe) return;
    agg_t *a = NULL;
    for (int i = 0; i < s_nagg; i++)
        if (s_agg[i].src == src && s_agg[i].pan == pan && s_agg[i].ch == ch) { a = &s_agg[i]; break; }
    if (!a) {
        if (s_nagg >= AGG_MAX) { s_agg_over++; return; }
        a = &s_agg[s_nagg++];
        memset(a, 0, sizeof(*a));
        a->src = src;
        a->pan = pan;
        a->ch = ch;
        a->rmax = -128;
    }
    if (a->n < 0xffff) a->n++;
    a->rsum += rssi;
    if (rssi > a->rmax) a->rmax = rssi;
    a->lqi = lqi;
    a->flags |= flag;
    a->bytes += len;
    if (ieee) a->ieee = ieee;
}

static void agg_flush(void)
{
    for (int i = 0; i < s_nagg; i++) {
        agg_t *a = &s_agg[i];
        outf_enow("R,%u,%04x,%04x,%u,%d,%d,%u,%x,%" PRIx64 ",%" PRIu32, a->ch, a->src, a->pan, a->n,
                  (int)(a->rsum / (int32_t)a->n), a->rmax, a->lqi, a->flags, a->ieee, a->bytes);
    }
    s_nagg = 0;
    for (int i = 0; i < s_norg; i++)
        outf_enow("O,%u,%04x,%04x,%u", s_org[i].ch, s_org[i].src, s_org[i].pan, s_org[i].n);
    s_norg = 0;
}

/* ------------------------------------------------------------ SCAN */
#define SCAN_MAX 16
typedef struct { uint8_t ch; uint16_t pan; uint64_t ext; uint16_t n; int8_t rmax; } scan_t;
static scan_t s_scan[SCAN_MAX];
static int s_nscan;

static void scan_add(uint8_t ch, uint16_t pan, uint64_t ext, int rssi)
{
    for (int i = 0; i < s_nscan; i++) {
        scan_t *e = &s_scan[i];
        if (e->ch == ch && e->pan == pan) {
            e->n++;
            if (rssi > e->rmax) e->rmax = rssi;
            if (ext) e->ext = ext;
            return;
        }
    }
    if (s_nscan >= SCAN_MAX) return;
    s_scan[s_nscan++] = (scan_t){ch, pan, ext, 1, (int8_t)rssi};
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
    /* tempo de ar: preambulo+SFD+PHR (6 bytes) + PSDU, 32 us por byte a 250 kbit/s */
    s_air_win += (it->len + 6) * 32;
    s_frames++;
    s_frames_win++;
    s_last_frame = esp_timer_get_time();

    uint16_t fcf = rd16(p);
    int ftype = fcf & 7;
    bool panc = fcf & (1 << 6);
    int dm = (fcf >> 10) & 3;
    int sm = (fcf >> 14) & 3;
    int i = 3;

    if (ftype == 2) { s_acks_win++; return; }   /* ACK: sem enderecos */
    /* 802.15.4-2015 (versao 2), IE ou seguranca MAC: o layout dos enderecos muda.
       Zigbee nao usa nada disso; conta como nao decodificado e nao atribui origem
       (o airtime ja foi somado acima). */
    if (((fcf >> 12) & 3) >= 2 || (fcf & (1 << 3)) || (fcf & (1 << 9))) { s_undec++; return; }
    if (fcf & (1 << 8)) i = 2;                  /* sem numero de sequencia */
    if ((s_scanning || s_cmp) && ftype != 0) return;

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
        if (s_scanning) { scan_add(it->ch, pan & 0xffff, ext, it->rssi); return; }
        if (s_cmp) {   /* v0.11: cabo e ESP-NOW (poucas linhas: so beacons) */
            if (src >= 0)
                outf("K,%u,%04x,%04x,%d,%u,%d,%d,%d", it->ch, pan & 0xffff, src & 0xffff, it->rssi, it->lqi,
                     (b2 >> 3) & 0xf, (b2 >> 2) & 1, (b2 >> 7) & 1);
            return;
        }
        outf_frame("B,%u,%d,%u,%04x,%04x,%d,%d,%d,%016" PRIx64 ",%u",
                   it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff,
                   (b2 >> 2) & 1, (b2 >> 3) & 0xf, (b2 >> 7) & 1, ext, it->len);
        if (src >= 0) agg_add(it->ch, src, pan & 0xffff, it->rssi, it->lqi, 1, 0, it->len);
        return;
    }

    if (ftype == 3) {                           /* comando MAC */
        uint8_t cmd = (i < n) ? p[i] : 0xff;
        if (src < 0 && sm == 3) {
            outf_frame("C,%u,%d,%u,%04x,x%016" PRIx64 ",%04x,%02x,%u",
                       it->ch, it->rssi, it->lqi, pan & 0xffff, srcx, dst & 0xffff, cmd, it->len);
        } else {
            outf_frame("C,%u,%d,%u,%04x,%04x,%04x,%02x,%u",
                       it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff, dst & 0xffff, cmd, it->len);
            if (src >= 0) agg_add(it->ch, src, pan & 0xffff, it->rssi, it->lqi, 4, 0, it->len);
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
    outf_frame("D,%u,%d,%u,%04x,%04x,%04x,%04x,%04x,%d,%d,%016" PRIx64 ",%u",
               it->ch, it->rssi, it->lqi, pan & 0xffff, src & 0xffff, dst & 0xffff,
               nwksrc & 0xffff, nwkdst & 0xffff, radius, nft, ieee, it->len);
    if (src >= 0) agg_add(it->ch, src, pan & 0xffff, it->rssi, it->lqi, 2, nwksrc == src ? ieee : 0, it->len);
    if (nwksrc >= 0 && nft == 0) org_add(it->ch, nwksrc, pan & 0xffff);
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

static int cmp_i8(const void *a, const void *b) { return *(const int8_t *)a - *(const int8_t *)b; }

/* energia no canal atual: n amostras de ~4 ms. Pausa a escuta por ~n*5 ms */
static void ed_on(int ch, int n)
{
    if (n < 4) n = 4;
    if (n > 100) n = 100;
    int8_t v[100];
    int k = 0, sum = 0, busy = 0;
    s_busy = true;
    for (int r = 0; r < n; r++) {
        s_ed_done = false;
        esp_ieee802154_energy_detect(250);
        int64_t t0 = esp_timer_get_time();
        while (!s_ed_done && esp_timer_get_time() - t0 < 30000) vTaskDelay(1);
        if (s_ed_done) {
            v[k++] = s_ed_val;
            sum += s_ed_val;
            if (s_ed_val >= -82) busy++;
        }
    }
    s_busy = false;
    if (!k) { outf("I,%u,0,,,,,", ch); return; }
    qsort(v, k, 1, cmp_i8);
    outf("I,%u,%d,%d,%d,%d,%d,%d", ch, k, sum / k, v[k / 2], v[(k * 9) / 10], v[k - 1], busy * 100 / k);
}

static void do_ed(int n)
{
    ed_on(s_ch, n);
    radio_listen(s_ch);
}

static void send_beacon_request(void);
/* v0.11, Redes A x B: em cada um dos dois canais, beacon request + 350 ms
   (linhas K, uma por beacon: K,ch,pan,src,rssi,lqi,depth,rcap,edcap) e ED de
   40 amostras (linha I com o canal). ~1,2 s fora do canal; volta ao s_ch. */
static void do_cmp(int a, int b)
{
    int chs[2] = {a, b};
    outf("S,cmp_begin");
    for (int k = 0; k < 2; k++) {
        radio_listen(chs[k]);
        vTaskDelay(pdMS_TO_TICKS(5));
        s_cmp = true;
        send_beacon_request();
        vTaskDelay(pdMS_TO_TICKS(350));
        vTaskDelay(pdMS_TO_TICKS(30));   /* rx_task termina a fila */
        s_cmp = false;
        ed_on(chs[k], 40);
    }
    radio_listen(s_ch);
    outf("S,cmp_end");
}

/* procura redes: beacon request em cada canal e escuta 300 ms */
static void do_scan(void)
{
    outf("S,scan_begin");
    s_nscan = 0;
    s_scanning = true;
    for (int ch = 11; ch <= 26; ch++) {
        radio_listen(ch);
        vTaskDelay(pdMS_TO_TICKS(5));
        send_beacon_request();
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    vTaskDelay(pdMS_TO_TICKS(50));      /* rx_task termina a fila */
    s_scanning = false;
    radio_listen(s_ch);
    for (int i = 0; i < s_nscan; i++)
        outf("P,%u,%04x,%016" PRIx64 ",%u,%d", s_scan[i].ch, s_scan[i].pan, s_scan[i].ext,
             s_scan[i].n, s_scan[i].rmax);
    outf("S,scan_end");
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

/* ------------------------------------------------------------ ESP-NOW */
/* ---- gravacao do slot do router pelo ESP-NOW (v0.9.1)
   Pacote do Cardputer: "ZF2" 'F' op off32 dados   (op B/D/E/X)
     B: off = tamanho da imagem -> esp_ota_begin no ota_1 (apaga)
     D: off = posicao, dados ate 240 B -> esp_ota_write se off == proximo
     E: esp_ota_end (confere a imagem: checksum + SHA-256)
     X: cancela
   Resposta: "ZF2" 'F' 'a' op status off32 (off = proximo byte esperado)
   status 0 ok, 1 sem gravacao aberta, 2 sem particao/grande demais,
   3 erro de escrita, 4 imagem invalida, 5 ocupada (outro controlador). A sonda nunca regrava o proprio
   slot (ota_0): o router (ota_1) e o unico alvo. */
#define FW_CHUNK 240
typedef struct { uint8_t op; uint32_t off; uint16_t n; uint8_t d[FW_CHUNK]; } fw_pkt_t;
static QueueHandle_t s_fwq;
static volatile int64_t s_fw_last;   /* ultimo pacote F do dono (prazo da gravacao) */

static void enow_win_awake(void)
{
    esp_now_set_wake_window(65535);
    esp_wifi_connectionless_module_set_wake_interval(ESP_WIFI_CONNECTIONLESS_INTERVAL_DEFAULT_MODE);
}

static void fw_ack(uint8_t op, uint8_t st, uint32_t off)
{
    uint8_t b[11] = {'Z', 'F', '2', 'F', 'a', op, st,
                     (uint8_t)off, (uint8_t)(off >> 8), (uint8_t)(off >> 16), (uint8_t)(off >> 24)};
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    if (s_enow_on) esp_now_send(ENOW_BCAST, b, sizeof(b));
    xSemaphoreGive(s_enow_mx);
}

static void enow_apply_win(void);

static void fw_task(void *arg)
{
    static fw_pkt_t p;
    esp_ota_handle_t h = 0;
    const esp_partition_t *part = NULL;
    bool open = false;
    uint32_t size = 0, next = 0;
    int last_end = -1;                       /* resultado do ultimo E (reenvio) */
    for (;;) {
        if (xQueueReceive(s_fwq, &p, pdMS_TO_TICKS(1000)) != pdTRUE) {
            /* 20 s sem pacote no meio da gravacao: cancela */
            if (open && esp_timer_get_time() - s_fw_last > 20000000) {
                esp_ota_abort(h); open = false; s_fw_busy = false; enow_apply_win();
                outf("ERR,FW tempo esgotado, cancelado");
            }
            continue;
        }
        if (p.op == 'B') {
            /* reenvio do B (mesmo tamanho): nao apaga de novo; o D diz onde parou */
            if (open && p.off == size) { fw_ack('B', 0, 0); continue; }
            if (open) { esp_ota_abort(h); open = false; s_fw_busy = false; enow_apply_win(); }
            last_end = -1;
            part = esp_ota_get_next_update_partition(NULL);   /* o slot que nao esta rodando */
            if (!part || p.off == 0 || p.off > part->size) { fw_ack('B', 2, 0); continue; }
            s_fw_busy = true;
            enow_win_awake();
            outf("OK,FW apagando %s (%" PRIu32 " bytes)", part->label, p.off);
            esp_err_t e = esp_ota_begin(part, p.off, &h);
            if (e != ESP_OK) {
                s_fw_busy = false; enow_apply_win();
                outf("ERR,FW begin %s", esp_err_to_name(e));
                fw_ack('B', 2, 0);
                continue;
            }
            open = true; size = p.off; next = 0;
            fw_ack('B', 0, 0);
        } else if (p.op == 'D') {
            if (!open) { fw_ack('D', 1, 0); continue; }
            if (p.off == next && p.n && next + p.n <= size) {
                esp_err_t e = esp_ota_write(h, p.d, p.n);
                if (e != ESP_OK) {
                    esp_ota_abort(h); open = false; s_fw_busy = false; enow_apply_win();
                    outf("ERR,FW write %s", esp_err_to_name(e));
                    fw_ack('D', 3, next);
                    continue;
                }
                next += p.n;
            }
            fw_ack('D', 0, next);            /* repetido ou fora de ordem: diz onde esta */
        } else if (p.op == 'E') {
            if (!open) { fw_ack('E', last_end < 0 ? 1 : last_end, next); continue; }
            esp_err_t e = next == size ? esp_ota_end(h) : ESP_ERR_INVALID_SIZE;
            if (next != size) esp_ota_abort(h);
            open = false; s_fw_busy = false; enow_apply_win();
            last_end = e == ESP_OK ? 0 : 4;
            if (e == ESP_OK) outf("OK,FW app gravado e conferido (%" PRIu32 " bytes)", size);
            else outf("ERR,FW imagem %s", esp_err_to_name(e));
            fw_ack('E', last_end, next);
        } else if (p.op == 'X') {
            if (open) { esp_ota_abort(h); open = false; s_fw_busy = false; enow_apply_win(); }
            fw_ack('X', 0, 0);
        }
    }
}

static void enow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    s_enow_rx++;
    if (len >= 9 && !memcmp(data, ENOW_MAGIC, 3) && data[3] == 'F' && data[4] != 'a' && s_fwq) {
        static fw_pkt_t p;                   /* callback do Wi-Fi: uma tarefa so */
        if (!owner_ok(info->src_addr)) {     /* 5 = ocupada; a resposta sai pela cmd_task */
            enow_cmd_t y = {.seq = data[4], .dup = true, .txt = "YF"};
            xQueueSend(s_cmdq, &y, 0);
            return;
        }
        p.op = data[4];
        p.off = data[5] | (data[6] << 8) | (data[7] << 16) | ((uint32_t)data[8] << 24);
        p.n = len - 9 > FW_CHUNK ? FW_CHUNK : len - 9;
        memcpy(p.d, data + 9, p.n);
        s_last_enow_cmd = s_fw_last = esp_timer_get_time();
        xQueueSend(s_fwq, &p, 0);            /* fila cheia: o Cardputer reenvia */
        return;
    }
    if (len < 6 || memcmp(data, ENOW_MAGIC, 3) != 0 || data[3] != 'C') return;
    enow_cmd_t c;
    c.seq = data[4];
    if (!owner_ok(info->src_addr)) { c.dup = true; c.txt[0] = 'Y'; c.txt[1] = 0; xQueueSend(s_cmdq, &c, 0); return; }
    c.dup = (c.seq == s_last_cmd_seq);       /* reenvio: so confirma de novo */
    int n = len - 5;
    if (n > (int)sizeof(c.txt) - 1) n = sizeof(c.txt) - 1;
    memcpy(c.txt, data + 5, n);
    c.txt[n] = 0;
    /* so marca a sequencia se entrou na fila: fila cheia = sem 'A', o dono reenvia */
    if (xQueueSend(s_cmdq, &c, 0) == pdTRUE) {
        s_last_cmd_seq = c.seq;
        s_last_enow_cmd = esp_timer_get_time();
    }
}

static void enow_apply_win(void)
{
    if (!s_enow_on || s_fw_busy) return;
    if (s_win_int == 0) {
        esp_now_set_wake_window(65535);
        esp_wifi_connectionless_module_set_wake_interval(ESP_WIFI_CONNECTIONLESS_INTERVAL_DEFAULT_MODE);
    } else {
        esp_now_set_wake_window(s_win_len);
        esp_wifi_connectionless_module_set_wake_interval(s_win_int);
    }
}

#define ENOW_TRY(step, x) do { esp_err_t _e = (x); if (_e != ESP_OK) { \
        s_enow_state = step; s_enow_err = true; \
        outf("ERR,ENOW %s %s", step, esp_err_to_name(_e)); return; } } while (0)

static void wifi_once(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ENOW_TRY("wifi_init", esp_wifi_init(&cfg));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    ENOW_TRY("set_mode", esp_wifi_set_mode(WIFI_MODE_STA));
    s_wifi_ready = true;
}

static void enow_up(void)
{
    if (s_enow_on || !s_wifi_ready) return;
    s_enow_err = false;
    ENOW_TRY("wifi_start", esp_wifi_start());
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    /* igual ao gateway Zigbee da Espressif: sem isso o 802.15.4 em RX continuo
       segura o radio e o Wi-Fi/ESP-NOW quase nunca transmite */
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_coex_wifi_i154_enable();
#else
    outf("ERR,ENOW coexistencia desligada no build");
#endif
    ENOW_TRY("set_channel", esp_wifi_set_channel(s_wch, WIFI_SECOND_CHAN_NONE));
    ENOW_TRY("now_init", esp_now_init());
    esp_now_register_recv_cb(enow_recv);
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, ENOW_BCAST, 6);
    peer.channel = 0;                /* 0 = canal atual: WCH nao precisa mexer no peer */
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ENOW_TRY("add_peer", esp_now_add_peer(&peer));
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    memcpy(s_enow_buf, ENOW_MAGIC, 3);
    s_enow_buf[3] = 'L';
    s_enow_len = 0;
    s_nagg = 0;
    s_enow_on = true;
    xSemaphoreGive(s_enow_mx);
    enow_apply_win();
    s_enow_state = "on";
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    outf("OK,ENOW on canal %d mac %02x:%02x:%02x:%02x:%02x:%02x", s_wch,
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void enow_down(void)
{
    if (!s_enow_on) return;
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    s_enow_on = false;
    s_enow_len = 0;
    xSemaphoreGive(s_enow_mx);
    esp_now_deinit();
    esp_wifi_stop();
    s_enow_state = "off";
}

static void enow_set_channel(uint8_t ch)
{
    if (ch == s_wch) return;
    s_wch = ch;
    if (!s_enow_on) return;
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    enow_flush_locked();             /* o que estava na fila sai no canal antigo */
    xSemaphoreGive(s_enow_mx);
    vTaskDelay(pdMS_TO_TICKS(150));  /* tempo do Cardputer receber a confirmacao */
    xSemaphoreTake(s_enow_mx, portMAX_DELAY);
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    xSemaphoreGive(s_enow_mx);
}

static void enow_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(25));
        if (!s_enow_on) continue;
        xSemaphoreTake(s_enow_mx, portMAX_DELAY);
        if (s_enow_on) enow_flush_locked();
        xSemaphoreGive(s_enow_mx);

        /* Cardputer sumiu num canal != 1: volta para o canal de encontro */
        int64_t now = esp_timer_get_time();
        if (s_wch != 1 && now - s_last_enow_cmd > 12000000 && now - s_last_uart_cmd > 12000000) {
            enow_set_channel(1);
            outf("OK,WCH 1 (sem keepalive)");
        }
    }
}

/* ---------------------------------------------------------------- LED */
static volatile bool s_led_en = true;
static void led_set(bool on) { gpio_set_level(LED_PIN, on ? LED_ON : !LED_ON); }

/* n piscadas de 100 ms (100 ms entre elas) no inicio de um ciclo de 2 s */
static bool led_blinks(int64_t ms, int n)
{
    int t = ms % 2000;
    return t < n * 200 && (t % 200) < 100;
}

static void led_task(void *arg)
{
    for (int k = 0; k < 3; k++) {    /* ligou */
        led_set(true);  vTaskDelay(pdMS_TO_TICKS(80));
        led_set(false); vTaskDelay(pdMS_TO_TICKS(120));
    }
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10));
        int64_t now = esp_timer_get_time();
        int64_t ms = now / 1000;
        bool on;
        if (!s_led_en) on = false;
        else if (s_busy || s_scanning || s_cmp) on = (ms % 100) < 50;
        else if (s_enow_err) on = led_blinks(ms, 5);
        else if (now - s_last_frame > 5000000) on = (ms % 2000) < 1000;
        else if (now - s_last_uart_cmd < 10000000) on = now - s_last_frame > 15000;
        else if (s_enow_on && now - s_last_enow_cmd < 10000000) on = led_blinks(ms, 2);
        else on = led_blinks(ms, 1);
        led_set(on);
    }
}

/* ------------------------------------------------ gravacao e troca de app */
/* ROM do C6: com LP_AON_FORCE_DOWNLOAD_BOOT ligado, o reset de CPU cai no
   bootloader da ROM (UART0 = GPIO16/17, os mesmos pinos do cabo). */
static void enter_download(void)
{
    outf("OK,DL");
    vTaskDelay(pdMS_TO_TICKS(150));
    uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(100));
    enow_down();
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

static void app_info(void)
{
    /* sem virgula: o Cardputer guarda o campo inteiro */
    esp_app_desc_t d;
    if (slot_named("zigrouter", &d)) outf("OK,APP sonda %s / router %.31s", FW_VER, d.version);
    else outf("OK,APP sonda %s / router vazio", FW_VER);
}

static void app_switch(bool router)
{
    if (!router) { outf("OK,APP sonda (ja esta)"); return; }
    const esp_partition_t *p = slot_named("zigrouter", NULL);
    if (!p) { outf("ERR,APP sem router no outro slot"); return; }
    boot_slot(p, "router");
}

/* APP NEXT: liga o app do outro slot, seja qual for (gravacao sem fio da sonda) */
static void app_next(void)
{
    const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
    esp_app_desc_t d;
    if (!p || esp_ota_get_partition_description(p, &d) != ESP_OK) { outf("ERR,APP outro slot vazio"); return; }
    boot_slot(p, d.project_name);
}

/* ----------------------------------------------------------- comandos */
static void handle_cmd(char *line)
{
    char *star = strrchr(line, '*');
    if (star && strlen(star) == 3 && isxdigit((unsigned char)star[1]) && isxdigit((unsigned char)star[2])) {
        uint8_t ck = 0;
        for (char *c = line; c < star; c++) ck ^= (uint8_t)*c;
        if (ck != (uint8_t)strtoul(star + 1, NULL, 16)) { outf("ERR,ck"); return; }
        *star = 0;
    }
    for (char *c = line; *c; c++) *c = toupper((unsigned char)*c);
    if (!strncmp(line, "CH ", 3)) {
        int ch = atoi(line + 3);
        if (ch < 11 || ch > 26) { outf("ERR,canal"); return; }
        s_ch = ch;
        radio_listen(ch);
        outf("OK,CH %d", ch);
    } else if (!strcmp(line, "SURVEY")) {
        do_survey();
    } else if (!strcmp(line, "SCAN")) {
        do_scan();
    } else if (!strncmp(line, "CMP ", 4)) {
        int a = 0, b = 0;
        if (sscanf(line + 4, "%d %d", &a, &b) != 2 || a < 11 || a > 26 || b < 11 || b > 26) outf("ERR,CMP canais");
        else do_cmp(a, b);
    } else if (!strcmp(line, "ED") || !strncmp(line, "ED ", 3)) {
        do_ed(line[2] ? atoi(line + 3) : 40);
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
        enow_down(); outf("OK,ENOW OFF");
    } else if (!strcmp(line, "ENOW ON")) {
        bool was = s_enow_on;
        enow_up();
        if (!s_enow_on) outf("ERR,ENOW ON");
        else if (was) outf("OK,ENOW ON");      /* ja estava ligado: confirma mesmo assim */
    } else if (!strncmp(line, "ENOW WIN ", 9)) {
        char *e;
        long a = strtol(line + 9, &e, 10);
        long b = strtol(e, NULL, 10);
        if (a < 0 || a > 10000 || b < 0 || (a && (b < 10 || b > a))) { outf("ERR,ENOW WIN"); return; }
        s_win_int = a;
        s_win_len = b;
        enow_apply_win();
        outf("OK,ENOW WIN %u %u", s_win_int, s_win_len);
    } else if (!strncmp(line, "WCH ", 4)) {
        int ch = atoi(line + 4);
        if (ch < 1 || ch > 13) { outf("ERR,WCH"); return; }
        outf("OK,WCH %d", ch);
        enow_set_channel(ch);
    } else if (!strncmp(line, "LED ", 4)) {
        s_led_en = line[4] == '1'; outf("OK,LED %d", s_led_en);
    } else if (s_fw_busy && (!strcmp(line, "DL") || !strncmp(line, "APP ", 4))) {
        outf("ERR,FW gravando o router; espere ou cancele");
    } else if (!strcmp(line, "DL")) {
        enter_download();
    } else if (!strcmp(line, "APP")) {
        app_info();
    } else if (!strcmp(line, "APP ROUTER")) {
        app_switch(true);
    } else if (!strcmp(line, "APP PROBE") || !strcmp(line, "APP SONDA")) {
        app_switch(false);
    } else if (!strcmp(line, "APP NEXT")) {
        app_next();
    } else if (!strcmp(line, "KA")) {
        /* keepalive: so atualiza o "ultimo sinal" */
    } else if (!strcmp(line, "PING")) {
        outf("OK,PONG " FW_VER);
    } else if (line[0]) {
        outf("ERR,cmd");
    }
}

/* monta linhas de comando; src 0 = UART (D6/D7), 1 = USB-Serial-JTAG */
static void cmd_feed(int src, const uint8_t *b, int n)
{
    static char line[2][48];
    static int pos[2];
    for (int i = 0; i < n; i++) {
        char c = b[i];
        if (c == '\n' || c == '\r') {
            line[src][pos[src]] = 0;
            if (pos[src]) {
                s_last_uart_cmd = esp_timer_get_time();
                if (!s_uart_seen) {
                    s_uart_seen = true;
                    /* tem cabo/USB: radio todo para o Zigbee (o teste A/B religa com ENOW ON) */
                    if (strncmp(line[src], "ENOW", 4) != 0 && strncmp(line[src], "WCH", 3) != 0) enow_down();
                }
                handle_cmd(line[src]);
            }
            pos[src] = 0;
        } else if (pos[src] < (int)sizeof(line[0]) - 1) {
            line[src][pos[src]++] = c;
        }
    }
}

static void cmd_task(void *arg)
{
    enow_cmd_t qc;
    uint8_t b[64];
    for (;;) {
        if (xQueueReceive(s_cmdq, &qc, 0) == pdTRUE) {
            if (qc.dup && !strcmp(qc.txt, "Y")) { enow_send_ack(qc.seq, 'Y'); continue; }
            if (qc.dup && !strcmp(qc.txt, "YF")) { fw_ack(qc.seq, 5, 0); continue; }
            enow_send_ack(qc.seq, 'A');      /* confirma antes de executar (survey demora) */
            if (!qc.dup) handle_cmd(qc.txt);
        }
        int n = uart_read_bytes(LINK_UART, b, sizeof(b), pdMS_TO_TICKS(10));
        if (n > 0) cmd_feed(0, b, n);
        if (s_usb_ok) {
            n = usb_serial_jtag_read_bytes(b, sizeof(b), 0);
            if (n > 0) cmd_feed(1, b, n);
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
            agg_flush();
            outf("H," FW_VER ",%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%" PRIu32
                 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
                 s_ch, s_frames, s_drops, s_acks_win, s_frames_win, s_wch, s_air_win,
                 (uint32_t)(now / 1000000), s_undec, s_agg_over);
            s_air_win = 0;
            outf("N,%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%u,%u,%u", s_enow_state,
                 s_enow_tx, s_enow_txerr, s_enow_rx, s_wch, s_win_int, s_win_len);
            s_acks_win = 0;
            s_frames_win = 0;
        }
    }
}

void app_main(void)
{
    /* v0.10: o bootloader tem rollback (para o OTA do router); a sonda vale na hora */
    esp_ota_mark_app_valid_cancel_rollback();
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    /* antena: liga o switch de RF e usa a ceramica; LED apagado */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << RF_SW_EN) | (1ULL << RF_ANT_SEL) | (1ULL << LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(RF_SW_EN, 0);
    set_antenna(false);
    led_set(false);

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

    /* USB-Serial-JTAG com driver: comandos tambem pelo USB (Dial/computador).
       O console (ESP_LOG) passa a usar o mesmo driver para nao disputar a FIFO. */
    usb_serial_jtag_driver_config_t uj = { .tx_buffer_size = 4096, .rx_buffer_size = 512 };
    if (usb_serial_jtag_driver_install(&uj) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        s_usb_ok = true;
    }

    s_rxq = xQueueCreate(64, sizeof(rx_item_t));
    s_cmdq = xQueueCreate(8, sizeof(enow_cmd_t));
    s_fwq = xQueueCreate(6, sizeof(fw_pkt_t));
    s_enow_mx = xSemaphoreCreateMutex();
    xTaskCreate(led_task, "led", 2048, NULL, 5, NULL);
    wifi_once();
    enow_up();

    esp_ieee802154_enable();
    esp_ieee802154_set_promiscuous(true);
    esp_ieee802154_set_rx_when_idle(true);
    esp_ieee802154_set_coordinator(false);
    radio_listen(s_ch);
    s_last_frame = esp_timer_get_time();

    vTaskDelay(pdMS_TO_TICKS(1500));   /* da tempo do monitor serial abrir */
    outf("OK,BOOT ZigProbe " FW_VER);
    xTaskCreate(rx_task, "rx", 4096, NULL, 10, NULL);
    xTaskCreate(cmd_task, "cmd", 4096, NULL, 9, NULL);
    xTaskCreate(enow_task, "enow", 3072, NULL, 8, NULL);
    xTaskCreate(fw_task, "fw", 4096, NULL, 7, NULL);
}
