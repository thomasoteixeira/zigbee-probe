/* Host tests for the ZProbe core (canonical: zigbee-probe/core): real line formats from the c6-probe and
 * the Cardputer rules (score 60 + 40, interference, CSV columns). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "zp_core.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            fails++;                                                     \
        }                                                                \
    } while (0)

static zp_core_t z;

static char feed(const char *txt, uint32_t now)
{
    char ck[200], buf[200];
    zp_with_ck(txt, ck, sizeof(ck));
    snprintf(buf, sizeof(buf), "%s", ck);
    return zp_line(&z, buf, now);
}

static int commas(const char *s)
{
    int n = 0;
    for (; *s; s++) n += *s == ',';
    return n;
}

static void emit_count(const char *row, void *ctx)
{
    CHECK(commas(row) == commas(ZP_DETAIL_HDR));
    (*(int *)ctx)++;
}

int main(void)
{
    zp_init(&z, 0x238b, 25);
    CHECK(z.wifi_ch == 13);
    CHECK(zp_wifi_ch_for_zigbee(11) == 1);
    CHECK(zp_wifi_ch_for_zigbee(15) == 4);

    CHECK(zp_reg_add_csv(&z, "0x7cc6b6fffec9d607,0000,C,COORDENADOR,Coordenador (Sonoff)"));
    CHECK(zp_reg_add_csv(&z, "0xa4c1388ca44d58b5,d1d5,R,Escrit Int,[Escritorio] Interruptor"));
    CHECK(zp_reg_add_csv(&z, "0xa4c1385c12366035,1bc9,R,Cozinha mmW,[Cozinha] Sensor Presenca"));
    CHECK(zp_reg_add_csv(&z, "0xa4c13800000000aa,-,E,Porta Fundos\r"));
    CHECK(z.nreg == 4 && z.reg[3].nwk == 0xffff && !strcmp(z.reg[3].label, "Porta Fundos"));

    /* checksum: good passes and is stripped, bad is counted, none passes */
    char l1[64] = "PING*00";
    CHECK(!zp_check_ck(l1));
    char ck[64];
    zp_with_ck("OK,PONG 0.7.1", ck, sizeof(ck));
    CHECK(zp_check_ck(ck) && !strcmp(ck, "OK,PONG 0.7.1"));
    char bad[64];
    zp_with_ck("H,0.7.1,25,10,0,1,5,13,1000", bad, sizeof(bad));
    bad[2] = '9';
    CHECK(zp_line(&z, bad, 0) == 0 && z.ck_bad == 1);

    CHECK(feed("H,0.7.1,25,100,0,3,40,13,12000", 1000) == 'H');
    CHECK(!strcmp(z.probe_ver, "0.7.1") && z.fps == 40 && z.c6_wch == 13 && z.last_hb_ms == 1000);

    /* other PAN is ignored */
    CHECK(feed("R,25,1234,1111,3,-50,-48,200,2,0,90", 1000) == 0);

    zp_walk_start(&z, 2000);
    for (int s = 0; s < 30; s++) {
        uint32_t t = 2000 + s * 1000;
        CHECK(feed("R,25,0000,238b,2,-60,-58,180,2,7cc6b6fffec9d607,80", t) == 'R');
        CHECK(feed("R,25,d1d5,238b,1,-75,-74,120,1,0,40", t) == 'R');
        CHECK(feed("R,25,1bc9,238b,5,-85,-82,60,2,a4c1385c12366035,300", t) == 'R');
        CHECK(feed("O,25,1bc9,238b,5", t) == 'O');
        CHECK(feed("O,25,d1d5,238b,1", t) == 'O');
        CHECK(feed("H,0.7.1,25,100,0,3,40,13,20000", t) == 'H');
        zp_walk_wifi(&z, 50, -70);
    }
    for (int k = 0; k < 4; k++) CHECK(feed("I,25,40,-88,-90,-80,-75,5", 30000) == 'I');

    int idx[ZP_MAXH], routers = 0;
    int n = zp_live(&z, 33000, idx, ZP_MAXH, &routers);
    CHECK(n == 3 && routers == 3); /* the mmW sensors are routers in devices.csv */
    CHECK(z.h[idx[0]].a == 0x0000 && z.h[idx[2]].a == 0x1bc9);

    zp_result_t r;
    zp_walk_link(&z, ZP_LINK_ESPNOW, 600, 0); /* ESP-NOW counted: no sample would be partial */
    zp_walk_finish(&z, &r);
    /* best -60: link = 35*60/45 = 46; routers >= -80: coordinator + d1d5 = 2 -> 20 (the mmW at -85 is not) */
    CHECK(r.best == -60 && r.second == -75 && r.coord == -60);
    CHECK(r.routers_heard == 3 && r.routers_ok == 2 && r.routers_good == 1);
    CHECK(r.score == 66 && !strcmp(zp_score_text(r.score), "OK"));
    CHECK(!strcmp(r.best_lab, "COORDENADOR") && !strcmp(r.second_lab, "Escrit Int"));
    /* the mmW sensor originates 5 of every 6 data frames */
    CHECK(r.org_total == 180 && r.mmw_org_pct > 83.2f && r.mmw_org_pct < 83.4f);
    CHECK(r.talk_n == 2 && z.h[r.talk_idx[0]].a == 0x1bc9);
    /* ED p50 -90 -> 20; Wi-Fi -70 at 50 pps -> 42 * 50 / 100 = 21 */
    CHECK(r.ed_p50 == -90 && r.interf == 21 && !strcmp(zp_interf_text(r.interf), "baixa"));
    CHECK(r.secs == 30 && r.fps > 39.9f && r.air_pct > 1.99f && r.air_pct < 2.01f);
    CHECK(zp_interf_score(-80, -127, 0, false) == 60);
    CHECK(zp_interf_score(-128, -40, 500, true) == 100);

    char row[600];
    zp_meta_t m = {3, 7, "Cozinha", 123456, true, "enow", "0a1b2c3d4e5f6071", "dial-a1b2c3", "0.30.1", "c6:d1:e2",
                   "dialcore"};
    zp_summary_csv(&z, &r, &m, row, sizeof(row));
    CHECK(commas(row) == commas(ZP_SUMMARY_HDR));
    CHECK(!strncmp(row, "3,7,Cozinha,123456,baseline,enow,66,3,2,1,-60,COORDENADOR,-75,Escrit Int,-60,", 76));
    CHECK(r.quality == ZP_Q_OK && r.why[0] == 0);
    CHECK(strstr(row, ",21,ok,,2,0a1b2c3d4e5f6071,dial-a1b2c3,0.30.1,c6:d1:e2,0.7.1," ZP_CORE_VERSION ",25,238b,dialcore,"));
    int rows = 0;
    zp_detail_csv(&z, &m, emit_count, &rows);
    CHECK(rows == 3);

    /* capture quality: a dropped link is not a dead spot */
    zp_walk_start(&z, 50000);
    for (int s = 0; s < 10; s++) CHECK(feed("H,0.7.1,25,100,0,3,40,13,20000", 50000 + s * 1000) == 'H');
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_INVALID && r.score == -1 && !strcmp(r.why, "link 10/30 s"));
    zp_meta_t m2 = {3, 8, "Sala, \"grande\"", 1, true, "cabo", "x", "cardputer-1", "0.9.10", "", ""};
    zp_summary_csv(&z, &r, &m2, row, sizeof(row));
    CHECK(!strncmp(row, "3,8,Sala   grande ,1,", 20));
    CHECK(commas(row) == commas(ZP_SUMMARY_HDR) && strstr(row, ",invalida,link 10/30 s"));
    zp_walk_start(&z, 90000);
    for (int s = 0; s < 30; s++) CHECK(feed("H,0.7.1,15,100,0,3,40,13,20000", 90000 + s * 1000) == 'H');
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_INVALID && r.score == -1 && !strncmp(r.why, "C6 fora do canal", 16));
    zp_walk_start(&z, 130000);
    for (int s = 0; s < 25; s++) CHECK(feed("H,0.7.1,25,100,0,3,40,13,20000", 130000 + s * 1000) == 'H');
    for (int k = 0; k < 4; k++) CHECK(feed("I,25,40,-88,-90,-80,-75,5", 160000) == 'I');
    zp_walk_link(&z, ZP_LINK_ESPNOW, 100, 2);
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_PARTIAL && r.score >= 0 && !strcmp(r.why, "link 25/30 s; sem Wi-Fi"));

    /* zigbee-probe 0.9.9: H counted by distinct up_s, other channel adds nothing,
       ED only on the channel with 20+ samples, frames from another channel ignored */
    zp_walk_start(&z, 200000);
    for (int s = 0; s < 30; s++) {
        char hl[80];
        snprintf(hl, sizeof(hl), "H,0.9.9,25,100,0,3,40,13,20000,%d,0,0", 500 + s);
        CHECK(feed(hl, 200000 + s * 1000) == 'H');
        if (s < 5) CHECK(feed(hl, 200000 + s * 1000) == 'H'); /* repeated second */
    }
    CHECK(z.wk_h == 30 && z.wk_frames == 30 * 40);
    CHECK(feed("H,0.9.9,15,100,0,3,40,13,20000,530,0,0", 231000) == 'H');
    CHECK(z.wk_h == 30 && z.wk_bad_ch == 1 && z.wk_frames == 30 * 40);
    CHECK(feed("I,15,40,-60,-60,-55,-50,90", 231000) == 'I'); /* other channel */
    CHECK(feed("I,25,8,-60,-60,-55,-50,90", 231000) == 'I');  /* too few samples */
    CHECK(z.wk_ed_n == 0);
    for (int k = 0; k < 4; k++) CHECK(feed("I,25,40,-88,-90,-80,-75,5", 231000) == 'I');
    CHECK(z.wk_ed_n == 4);
    CHECK(feed("R,15,7777,238b,3,-50,-48,200,2,0,90", 231000) == 0);
    CHECK(feed("D,25,-300,200,238b,7777,0000,7777,0000,30,0,0,40", 231000) == 0);
    zp_walk_wifi(&z, 50, -70);
    zp_walk_link(&z, ZP_LINK_ESPNOW, 300, 0);
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_OK && r.secs == 30 && !strcmp(r.why, ""));

    /* audit 20/12, test 2: the same heartbeat 30 times, ED on another channel
       with one sample, a frame from another channel -> not a valid point */
    zp_walk_start(&z, 400000);
    for (int s = 0; s < 30; s++) CHECK(feed("H,0.9.9,25,1234,0,0,1,13,1000,77,0,0", 400000) == 'H');
    for (int k = 0; k < 4; k++) CHECK(feed("I,11,1,-90,-90,-90,-90,0", 400000) == 'I');
    CHECK(feed("D,11,-55,100,238b,3456,0000,3456,0000,0,0,0,30", 400000) == 0);
    zp_walk_link(&z, ZP_LINK_ESPNOW, 30, 0);
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_INVALID && r.secs == 1 && r.score == -1 && z.wk_ed_n == 0);

    /* once a checksummed line arrived, a line without one is rejected */
    uint32_t bad0 = z.ck_bad;
    char raw[32] = "H,0.9.9,25,1,0,0,1,13,0";
    CHECK(zp_line(&z, raw, 0) == 0 && z.ck_bad == bad0 + 1);
    char why[32];
    CHECK(zp_walk_quality(30, 0, 4, ZP_LINK_ESPNOW, 80, 20, why, sizeof(why)) == ZP_Q_PARTIAL &&
          !strcmp(why, "ESP-NOW perdeu 20%"));
    CHECK(zp_walk_quality(30, 0, 1, ZP_LINK_ESPNOW, 0, 0, why, sizeof(why)) == ZP_Q_PARTIAL && !strcmp(why, "ED 1/4"));
    CHECK(zp_walk_quality(30, 2, 4, ZP_LINK_ESPNOW, 0, 0, why, sizeof(why)) == ZP_Q_PARTIAL &&
          !strcmp(why, "ESP-NOW sem amostra"));
    CHECK(zp_walk_quality(30, 2, 4, ZP_LINK_ESPNOW, 100, 0, why, sizeof(why)) == ZP_Q_OK);
    /* wired (cable, USB): no packet count, and that is fine */
    CHECK(zp_walk_quality(30, 0, 4, ZP_LINK_WIRED, 0, 0, why, sizeof(why)) == ZP_Q_OK);
    CHECK(zp_walk_quality(30, 0, 4, ZP_LINK_WIRED, 10, 90, why, sizeof(why)) == ZP_Q_OK);
    /* heartbeats that do not say the channel: not confirmed, no score */
    zp_walk_start(&z, 300000);
    for (int s = 0; s < 30; s++) CHECK(feed("H,0.7.1,0,100,0,3,40,13,20000", 300000 + s * 1000) == 'H');
    for (int k = 0; k < 4; k++) CHECK(feed("I,25,40,-88,-90,-80,-75,5", 330000) == 'I');
    zp_walk_link(&z, ZP_LINK_ESPNOW, 100, 0);
    zp_walk_finish(&z, &r);
    CHECK(r.quality == ZP_Q_INVALID && z.hb_ch == 0);
    CHECK(feed("H,0.7.1,25,100,0,3,40,13,20000", 340000) == 'H' && z.hb_ch == 25);
    CHECK(!strcmp(zp_quality_text(ZP_Q_INVALID), "invalida"));

    /* unknown device gets a label; beacon makes it a router */
    CHECK(feed("B,25,-70,150,238b,abcd,1,1,1,1122334455667788,26", 40000) == 'B');
    char buf[24];
    zp_heard_t *h = NULL;
    for (int i = 0; i < z.nh; i++)
        if (z.h[i].a == 0xabcd) h = &z.h[i];
    CHECK(h && zp_type(&z, h) == 'R' && !strcmp(zp_label(&z, h, buf), "desconhecido abcd"));

    CHECK(feed("OK,APP sonda 0.7.1 slot router: vazio", 40000) == 'O');
    CHECK(!strncmp(z.c6_app, "sonda 0.7.1", 11));

    /* SURVEY: energy per channel, cleanest channel */
    zp_survey_clear(&z);
    CHECK(feed("S,begin", 41000) == 'S' && z.survey_busy);
    CHECK(feed("E,15,-97,-92", 41000) == 'E');
    CHECK(feed("E,20,-90,-75", 41000) == 'E');
    CHECK(feed("E,25,,", 41000) == 'E');
    CHECK(feed("S,end", 41000) == 'S' && z.survey_have && !z.survey_busy);
    CHECK(z.ed[15] == -92 && z.ed_avg[15] == -97 && z.ed[25] == -128);
    CHECK(zp_cleanest(&z, NULL) == 15);

    /* Wi-Fi overlap: Zigbee 15 (2425 MHz) touches Wi-Fi 2..6 (|f| <= 12 MHz) */
    int cnt[15] = {0}, best[15];
    for (int i = 0; i < 15; i++) best[i] = -127;
    cnt[1] = 2, best[1] = -50; /* 2412: 13 MHz away, out */
    cnt[3] = 1, best[3] = -70;
    cnt[6] = 4, best[6] = -60;
    int wn, wb;
    zp_wifi_overlap(cnt, best, 15, &wn, &wb);
    CHECK(wn == 5 && wb == -60);
    zp_wifi_overlap(cnt, best, 26, &wn, &wb);
    CHECK(wn == 0 && wb == -127);

    /* SCAN: most beacons wins; with the PAN set, only that PAN */
    zp_scan_clear(&z);
    CHECK(feed("S,scan_begin", 42000) == 'S' && z.scan_busy);
    CHECK(feed("P,15,1a2b,00124b0000000001,9,-60", 42000) == 'P');
    CHECK(feed("P,25,238b,00124b0000000002,4,-70", 42000) == 'P');
    CHECK(feed("P,20,238b,00124b0000000002,4,-55", 42000) == 'P');
    CHECK(feed("S,scan_end", 42000) == 'S' && z.scan_done && !z.scan_busy);
    CHECK(z.nnets == 3 && z.nets[0].pan == 0x1a2b && z.nets[0].n == 9);
    CHECK(zp_scan_pick(&z, false) == 0);
    CHECK(zp_scan_pick(&z, true) == 2); /* same beacons, stronger */

    if (fails) {
        fprintf(stderr, "%d failure(s)\n", fails);
        return 1;
    }
    printf("zprobe core: all checks passed\n");
    return 0;
}
