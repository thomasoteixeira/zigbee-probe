/*
 * ZProbe core: the analysis shared by the Cardputer app and the Dial
 * (DialOS ZProbe), in plain C without Arduino or ESP-IDF, tested on the host.
 *
 * The canonical copy lives in thomasoteixeira/zigbee-probe, core/. DialOS
 * vendors it byte for byte (components/zprobe) and its CI checks that; change
 * it here, never in the copy.
 *
 * Lines from the c6-probe (`*XX` checksum), device table, point score
 * (60 + 40), interference 0-100, capture quality and CSV rows.
 *
 * Not thread safe: the caller serializes (zp.c holds a mutex).
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZP_MAXH 160 /* devices heard */
#define ZP_RS 16    /* live RSSI ring per device */
#define ZP_WS 48    /* samples per device during a point measurement */
#define ZP_REG_MAX 200
#define ZP_WALK_MS 30000u

#define ZP_CORE_VERSION "1.0.0"
#define ZP_CSV_SCHEMA 2

/* how the probe's lines reach the host: wired (UART, USB) has no packet loss
   to measure; ESP-NOW does, and no count at all is not "0% loss" */
enum { ZP_LINK_WIRED = 0, ZP_LINK_ESPNOW = 1 };

typedef struct {
    uint16_t nwk; /* 0xffff = unknown */
    uint64_t ieee;
    char type;    /* C R E */
    char label[24];
} zp_reg_t;

typedef struct {
    uint16_t a;
    int8_t r[ZP_RS];
    uint8_t ri, rn, lqi;
    bool beacon; /* answered a beacon request: a router for sure */
    uint32_t last_ms, cnt;
    int16_t reg; /* index in reg[] or -1 */
    int8_t w[ZP_WS];
    uint8_t wn;
    uint32_t wtx, wtxb, worg; /* walk: frames/bytes sent (MAC src), data originated (NWK src) */
} zp_heard_t;

/* A network found by SCAN (P line): beacons answered on one channel. */
typedef struct {
    int ch;
    uint16_t pan;
    uint64_t ext;
    int n, rssi;
} zp_net_t;
#define ZP_NETS 16

typedef struct {
    int score, heard_n, routers_heard, routers_ok, routers_good;
    int best, second, coord;
    char best_lab[24], second_lab[24];
    int top_idx[6], top_med[6], top_n;
    uint32_t frames;
    int wifi_pps, wifi_max, wifi_ch;
    int secs;
    float fps, air_pct, mmw_org_pct, mmw_tx_pct;
    int ed_p50, ed_max, ed_busy; /* -128 / -1 = no reading */
    int interf;                  /* 0-100, -1 = no data */
    uint32_t org_total;
    int talk_idx[8], talk_n;
    /* capture quality: an invalid capture has no score (score = -1), so a
       dropped link is never recorded as a dead spot */
    int quality;  /* ZP_Q_* */
    char why[32]; /* reason, no commas ("" when ok) */
} zp_result_t;

enum { ZP_Q_OK = 0, ZP_Q_PARTIAL = 1, ZP_Q_INVALID = 2 };

typedef struct {
    /* configuration */
    uint16_t pan;
    int channel;

    zp_reg_t reg[ZP_REG_MAX];
    int nreg;
    zp_heard_t h[ZP_MAXH];
    int nh;

    /* from the probe */
    char probe_ver[16];
    char c6_app[32];
    uint32_t fps, aps, frames_total, air_us;
    int c6_wch;
    uint32_t last_hb_ms;
    int hb_ch;                    /* Zigbee channel the C6 says it is on (0 = it did not say) */
    char nstate[12];
    int ed_last_p50, ed_last_busy;
    int ed[27], ed_avg[27];
    bool survey_busy, survey_have;
    zp_net_t nets[ZP_NETS];
    int nnets;
    bool scan_busy, scan_done;
    uint32_t lines, ck_bad;
    bool ck_seen;                 /* a checksummed line arrived: from then on it is required */

    /* point measurement */
    bool walking;
    uint32_t wk_t0, wk_frames0, wk_frames, wk_air, wk_h;
    long wk_last_up;              /* up_s of the last counted H (probe >= 0.9.9), -1 = none */
    int wk_ed_n, wk_ed_p50_sum, wk_ed_max, wk_ed_busy_sum;
    uint32_t wifi_acc_pps, wifi_acc_n;
    int wifi_acc_max;
    int wifi_ch;
    int wk_bad_ch;                /* heartbeats with the probe on another channel */
    int wk_no_ch;                 /* heartbeats without the channel: not confirmed */
    int wk_link;                  /* ZP_LINK_* (zp_walk_link) */
    uint32_t wk_link_rx, wk_link_lost; /* ESP-NOW packets during the walk (zp_walk_link) */
} zp_core_t;

void zp_init(zp_core_t *z, uint16_t pan, int channel);

/* devices.csv: "ieee,nwk,type,label,name" (header line is skipped by the caller) */
bool zp_reg_add_csv(zp_core_t *z, const char *line);

/* One line from the probe (without '\n'); modified in place. Returns the
 * line type ('H', 'R', ...) or 0 when rejected (bad checksum, other PAN).
 * zp_line = zp_ck_accept + zp_parse; a host that also reads the line itself
 * (Cardputer: router Z/V) calls the two and keeps a copy in between. */
char zp_line(zp_core_t *z, char *line, uint32_t now_ms);
/* Checksum: strips "*XX"; once a checksummed line arrived a line without one
 * is rejected (ck_seen; clear it when another probe is taken). Counts ck_bad. */
bool zp_ck_accept(zp_core_t *z, char *line);
char zp_parse(zp_core_t *z, char *line, uint32_t now_ms);
int zp_reg_by_nwk(const zp_core_t *z, uint16_t a);
int zp_reg_by_ieee(const zp_core_t *z, uint64_t ieee);

/* "*XX": XOR of the characters, appended (what the probe expects). */
void zp_with_ck(const char *cmd, char *out, size_t n);
/* Checks and strips "*XX"; a line without one passes (old firmware). */
bool zp_check_ck(char *line);

int zp_median(const int8_t *v, int n);
int zp_heard_median(const zp_heard_t *h);
char zp_type(const zp_core_t *z, const zp_heard_t *h);
const char *zp_label(const zp_core_t *z, const zp_heard_t *h, char buf[24]);
bool zp_is_mmw(const zp_core_t *z, const zp_heard_t *h);
bool zp_is_routerish(const zp_core_t *z, const zp_heard_t *h);
int zp_wifi_ch_for_zigbee(int zch);
/* Wi-Fi networks that reach a Zigbee channel (20 MHz wide): counts and best
 * RSSI per Wi-Fi channel 1..14 in, totals for zch out (wifiOverlap). */
void zp_wifi_overlap(const int cnt[15], const int best[15], int zch, int *n, int *rssi);
/* SURVEY and SCAN: clear the old answers before sending the command. */
void zp_survey_clear(zp_core_t *z);
void zp_scan_clear(zp_core_t *z);
/* The network to follow after a SCAN (most beacons, then strongest); with
 * pan_set only that PAN. -1 = none. */
int zp_scan_pick(const zp_core_t *z, bool pan_set);
/* "mais limpo": the channel with the lowest peak energy (fewer Wi-Fi as the
 * tie break); -1 before a survey. */
int zp_cleanest(const zp_core_t *z, const int wifi_n[27]);

/* Live list: indexes of devices heard in the last 60 s, strongest first. */
int zp_live(const zp_core_t *z, uint32_t now_ms, int *idx, int max, int *routers);

/* Point measurement (30 s): start, per-second Wi-Fi monitor sample, finish. */
void zp_walk_start(zp_core_t *z, uint32_t now_ms);
void zp_walk_wifi(zp_core_t *z, int pps, int max_rssi);
void zp_walk_finish(zp_core_t *z, zp_result_t *r);
/* How the lines came (ZP_LINK_*) and, for ESP-NOW, packets received / lost
 * (sequence gaps) during the walk; call before zp_walk_finish. */
void zp_walk_link(zp_core_t *z, int link, uint32_t rx, uint32_t lost);
/* The quality rules (pure, for tests): heartbeats in 30 s, heartbeats on
 * another channel or without one, ED answers (of 4), link type and ESP-NOW
 * rx/lost (ignored when wired). */
int zp_walk_quality(int secs, int bad_ch, int ed_n, int link, uint32_t link_rx, uint32_t link_lost, char *why,
                    size_t n);
const char *zp_quality_text(int q); /* "ok", "parcial", "invalida" */

int zp_interf_score(int ed_p50, int wifi_max, int wifi_pps, bool wifi_on);
const char *zp_interf_text(int v);
const char *zp_score_text(int s);

/* CSV rows (no trailing newline). Schema 2 (zigbee-probe 0.9.10) only adds
 * columns at the end of walk_summary.csv; a row with "schema" empty is an
 * older (legacy) measurement and stays valid. Text fields are cleaned
 * (comma, quote, CR/LF -> space), so a plain split on ',' reads them. */
extern const char ZP_SUMMARY_HDR[];
extern const char ZP_DETAIL_HDR[];
extern const char ZP_NOTES_HDR[];
typedef struct {
    uint32_t session, point; /* host boot counter and point counter (local) */
    const char *loc;
    uint32_t ms;             /* host uptime: not a clock shared between hosts */
    bool baseline;
    const char *transport;   /* "cabo", "usb", "enow" (how the lines came) */
    const char *capture_id;  /* random hex per measurement: dedup on import */
    const char *host;        /* "cardputer-a1b2c3", "dial-a1b2c3" */
    const char *host_ver;
    const char *probe;       /* C6 MAC (last 3 bytes) or "" when unknown */
    const char *wifi_src;    /* Wi-Fi monitor: "host" (same radio as the host), "dialcore", "" = none */
} zp_meta_t;
int zp_summary_csv(const zp_core_t *z, const zp_result_t *r, const zp_meta_t *m, char *out, size_t n);
/* Copies s into out with ',', '"', CR and LF replaced by spaces. */
const char *zp_csv_clean(const char *s, char *out, size_t n);
/* Detail rows for every device with walk data; calls emit() per row. */
void zp_detail_csv(const zp_core_t *z, const zp_meta_t *m, void (*emit)(const char *row, void *ctx), void *ctx);

#ifdef __cplusplus
}
#endif
