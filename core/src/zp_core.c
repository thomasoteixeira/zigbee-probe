/* ZProbe core (see zp_core.h). Canonical copy: zigbee-probe/core. */
#include "zp_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static int maxi(int a, int b)
{
    return a > b ? a : b;
}

void zp_init(zp_core_t *z, uint16_t pan, int channel)
{
    memset(z, 0, sizeof(*z));
    z->pan = pan;
    z->channel = channel;
    snprintf(z->probe_ver, sizeof(z->probe_ver), "?");
    snprintf(z->c6_app, sizeof(z->c6_app), "?");
    snprintf(z->nstate, sizeof(z->nstate), "?");
    z->ed_last_p50 = -128;
    z->ed_last_busy = -1;
    for (int c = 0; c < 27; c++) z->ed[c] = z->ed_avg[c] = -128;
    z->wifi_ch = zp_wifi_ch_for_zigbee(channel);
    z->pan2 = 0xffff;
}

/* ------------------------------------------------------------ registry (loadRegistry) */

int zp_reg_by_nwk(const zp_core_t *z, uint16_t a)
{
    for (int i = 0; i < z->nreg; i++)
        if (z->reg[i].nwk == a && !z->reg[i].net) return i;
    return -1;
}

int zp_reg_by_ieee(const zp_core_t *z, uint64_t x)
{
    for (int i = 0; i < z->nreg; i++)
        if (z->reg[i].ieee == x && !z->reg[i].net) return i;
    return -1;
}

bool zp_reg_add_csv(zp_core_t *z, const char *line)
{
    return zp_reg_add_csv_net(z, line, 0);
}

int zp_reg_by_nwk_net(const zp_core_t *z, uint16_t a, int net)
{
    for (int i = 0; i < z->nreg; i++)
        if (z->reg[i].nwk == a && z->reg[i].net == net) return i;
    return -1;
}

void zp_norm(const char *in, char *out, size_t n)
{
    size_t k = 0;
    bool sp = true; /* drops leading and repeated spaces */
    if (!n) return;
    for (const unsigned char *p = (const unsigned char *)in; *p && k + 1 < n; p++) {
        unsigned char c = *p;
        if (c == 0xc3 && p[1]) { /* Latin-1 supplement in UTF-8: accented vowels, c cedilla, n tilde */
            unsigned char d = p[1] | 0x20; /* upper -> lower (0x80-0x9e -> 0xa0-0xbe) */
            p++;
            if (d >= 0xa0 && d <= 0xa5) c = 'a';
            else if (d == 0xa7) c = 'c';
            else if (d >= 0xa8 && d <= 0xab) c = 'e';
            else if (d >= 0xac && d <= 0xaf) c = 'i';
            else if (d == 0xb1) c = 'n';
            else if (d >= 0xb2 && d <= 0xb6) c = 'o';
            else if (d >= 0xb9 && d <= 0xbc) c = 'u';
            else continue;
        } else if (c >= 0x80) {
            continue;
        }
        if (c >= 'A' && c <= 'Z') c += 32;
        bool is_sp = c == ' ' || c == '\t' || c == '_' || c == '-';
        if (is_sp) {
            if (sp) continue;
            c = ' ';
        }
        sp = is_sp;
        out[k++] = (char)c;
    }
    while (k && out[k - 1] == ' ') k--;
    out[k] = 0;
}

bool zp_room_in_point(const char *room, const char *point)
{
    if (!room || !room[0]) return false;
    char p[48];
    zp_norm(point, p, sizeof(p));
    size_t l = strlen(room);
    return !strncmp(p, room, l) && (p[l] == 0 || p[l] == ' ');
}

bool zp_reg_add_csv_net(zp_core_t *z, const char *line, int net)
{
    if (z->nreg >= ZP_REG_MAX) return false;
    const char *c1 = strchr(line, ',');
    const char *c2 = c1 ? strchr(c1 + 1, ',') : NULL;
    const char *c3 = c2 ? strchr(c2 + 1, ',') : NULL;
    if (!c3) return false;
    const char *c4 = strchr(c3 + 1, ',');
    zp_reg_t *d = &z->reg[z->nreg];
    d->ieee = strtoull(line, NULL, 16);
    d->nwk = c1[1] == '-' ? 0xffff : (uint16_t)strtoul(c1 + 1, NULL, 16);
    d->type = c2[1];
    size_t n = c4 ? (size_t)(c4 - (c3 + 1)) : strcspn(c3 + 1, "\r\n");
    if (n > sizeof(d->label) - 1) n = sizeof(d->label) - 1;
    memcpy(d->label, c3 + 1, n);
    d->label[n] = 0;
    d->net = net ? 1 : 0;
    d->room[0] = 0;
    /* room: "[Suite Master] Interruptor Porta" (5th column, the Z2M name) */
    const char *ob = c4 ? strchr(c4 + 1, '[') : NULL;
    const char *cb = ob ? strchr(ob, ']') : NULL;
    if (cb && cb - ob < 48) {
        char tmp[48];
        memcpy(tmp, ob + 1, cb - ob - 1);
        tmp[cb - ob - 1] = 0;
        zp_norm(tmp, d->room, sizeof(d->room));
    }
    z->nreg++;
    return true;
}

/* ------------------------------------------------------------ heard devices */

static zp_heard_t *heard(zp_core_t *z, uint16_t a)
{
    for (int i = 0; i < z->nh; i++)
        if (z->h[i].a == a) return &z->h[i];
    if (z->nh >= ZP_MAXH) return NULL;
    zp_heard_t *h = &z->h[z->nh++];
    memset(h, 0, sizeof(*h));
    h->a = a;
    h->reg = (int16_t)zp_reg_by_nwk(z, a);
    return h;
}

static int cmp_i8(const void *a, const void *b)
{
    return *(const int8_t *)a - *(const int8_t *)b;
}

int zp_median(const int8_t *v, int n)
{
    if (n <= 0) return -127;
    int8_t t[ZP_WS];
    if (n > ZP_WS) n = ZP_WS;
    memcpy(t, v, n);
    qsort(t, n, 1, cmp_i8);
    return t[n / 2];
}

int zp_heard_median(const zp_heard_t *h)
{
    return zp_median(h->r, h->rn);
}

char zp_type(const zp_core_t *z, const zp_heard_t *h)
{
    if (h->a == 0x0000) return 'C';
    if (h->beacon) return 'R';
    if (h->reg >= 0) return z->reg[h->reg].type;
    return '?';
}

const char *zp_label(const zp_core_t *z, const zp_heard_t *h, char buf[24])
{
    if (h->a == 0x0000) return "COORDENADOR";
    if (h->reg >= 0) return z->reg[h->reg].label;
    snprintf(buf, 24, "desconhecido %04x", h->a);
    return buf;
}

bool zp_is_mmw(const zp_core_t *z, const zp_heard_t *h)
{
    return h->reg >= 0 && strstr(z->reg[h->reg].label, "mmW") != NULL;
}

bool zp_is_routerish(const zp_core_t *z, const zp_heard_t *h)
{
    char t = zp_type(z, h);
    return t == 'R' || t == 'C';
}

int zp_wifi_ch_for_zigbee(int zch)
{
    int fz = 2405 + 5 * (zch - 11);
    int c = (fz - 2412 + 2) / 5 + 1;
    return clampi(c, 1, 13);
}

static void add_sample(zp_core_t *z, uint16_t a, int rssi, int lqi, int n, uint32_t now)
{
    if (a == 0xffff || a == 0xfffe) return;
    zp_heard_t *h = heard(z, a);
    if (!h) return;
    h->r[h->ri] = (int8_t)rssi;
    h->ri = (h->ri + 1) % ZP_RS;
    if (h->rn < ZP_RS) h->rn++;
    h->lqi = (uint8_t)lqi;
    h->last_ms = now;
    h->cnt += n;
    if (z->walking && h->wn < ZP_WS) h->w[h->wn++] = (int8_t)rssi;
}

static void add_tx(zp_core_t *z, uint16_t a, int frames, int bytes)
{
    if (!z->walking || a == 0xffff || a == 0xfffe) return;
    zp_heard_t *h = heard(z, a);
    if (h) {
        h->wtx += frames;
        h->wtxb += bytes;
    }
}

static void add_org(zp_core_t *z, uint16_t a, int frames)
{
    if (!z->walking || a == 0xffff || a == 0xfffe) return;
    zp_heard_t *h = heard(z, a);
    if (h) h->worg += frames;
}

static void match_ieee(zp_core_t *z, zp_heard_t *h, uint64_t ieee)
{
    if (!h || !ieee || h->reg >= 0) return;
    int r = zp_reg_by_ieee(z, ieee);
    if (r >= 0) h->reg = (int16_t)r;
}

int zp_live(const zp_core_t *z, uint32_t now, int *idx, int max, int *routers)
{
    int n = 0, rt = 0;
    int med[ZP_MAXH];
    for (int i = 0; i < z->nh && n < max && n < ZP_MAXH; i++) {
        if (now - z->h[i].last_ms < 60000 && z->h[i].rn) {
            med[n] = zp_heard_median(&z->h[i]);
            idx[n++] = i;
            if (zp_is_routerish(z, &z->h[i])) rt++;
        }
    }
    /* insertion sort by median, strongest first (n <= 160) */
    for (int i = 1; i < n; i++) {
        int v = idx[i], m = med[i], j = i - 1;
        while (j >= 0 && med[j] < m) {
            idx[j + 1] = idx[j];
            med[j + 1] = med[j];
            j--;
        }
        idx[j + 1] = v;
        med[j + 1] = m;
    }
    if (routers) *routers = rt;
    return n;
}

/* ------------------------------------------------------------ lines (handleLine) */

void zp_with_ck(const char *cmd, char *out, size_t n)
{
    uint8_t ck = 0;
    for (const char *c = cmd; *c; c++) ck ^= (uint8_t)*c;
    snprintf(out, n, "%s*%02X", cmd, ck);
}

bool zp_check_ck(char *line)
{
    char *st = strrchr(line, '*');
    if (!st) return true;
    if (strlen(st) != 3) return false;
    uint8_t ck = 0;
    for (char *c = line; c < st; c++) ck ^= (uint8_t)*c;
    if (ck != (uint8_t)strtoul(st + 1, NULL, 16)) return false;
    *st = 0;
    return true;
}

static int split_csv(char *s, char **f, int maxf)
{
    int n = 0;
    f[n++] = s;
    for (char *p = s; *p && n < maxf; p++) {
        if (*p == ',') {
            *p = 0;
            f[n++] = p + 1;
        }
    }
    return n;
}

static uint32_t hex(const char *s)
{
    return (uint32_t)strtoul(s, NULL, 16);
}

/* zigbee-probe 0.9.9: channel 11-26 and RSSI -128..0, else the line is corrupt;
   while measuring, a line from another channel does not count for the point */
static bool frame_ok(const zp_core_t *z, const char *chs, const char *rssis)
{
    int ch = atoi(chs), rssi = atoi(rssis);
    if (ch < 11 || ch > 26 || rssi < -128 || rssi > 0) return false;
    return !(z->walking && ch != z->channel);
}

/* an ED reading counts only on the measured channel and with 20+ samples */
static void walk_on_ed(zp_core_t *z, int ch, int ns, int p50, int mx, int busy)
{
    if (!z->walking || ch != z->channel || ns < 20) return;
    z->wk_ed_n++;
    z->wk_ed_p50_sum += p50;
    z->wk_ed_max = maxi(z->wk_ed_max, mx);
    z->wk_ed_busy_sum += busy;
}

/* Redes A x B: one beacon from the CMP command */
static void dual_add(zp_core_t *z, int ch, uint16_t pan, uint16_t src, int rssi, int lqi, int depth, bool rcap,
                     bool edcap)
{
    int net = -1;
    if (ch == z->dual_ch[0] && pan == z->dual_pan[0]) net = 0;
    else if (ch == z->dual_ch[1] && pan != z->dual_pan[0]) {
        if (z->dual_pan[1] == 0xffff) z->dual_pan[1] = pan; /* B not configured: first other PAN */
        if (pan == z->dual_pan[1]) net = 1;
    }
    if (net < 0) return;
    zp_dual_r_t *d = NULL;
    for (int i = 0; i < z->ndr; i++)
        if (z->dr[i].src == src && z->dr[i].net == net) d = &z->dr[i];
    if (!d) {
        if (z->ndr >= ZP_DUAL_MAX) return;
        d = &z->dr[z->ndr++];
        memset(d, 0, sizeof(*d));
        d->src = src;
        d->net = (uint8_t)net;
        d->best = -127;
    }
    if (d->n < 255) {
        d->n++;
        d->sum += rssi;
    }
    if (rssi > d->best) d->best = (int8_t)rssi;
    d->lqi = (uint8_t)lqi;
    d->depth = (uint8_t)depth;
    d->rcap = rcap;
    d->edcap = edcap;
}

bool zp_ck_accept(zp_core_t *z, char *line)
{
    bool has_ck = strrchr(line, '*') != NULL;
    if (!zp_check_ck(line) || (!has_ck && z->ck_seen)) {
        z->ck_bad++;
        return false;
    }
    if (has_ck) z->ck_seen = true;
    return true;
}

char zp_line(zp_core_t *z, char *line, uint32_t now)
{
    if (!zp_ck_accept(z, line)) return 0;
    return zp_parse(z, line, now);
}

char zp_parse(zp_core_t *z, char *line, uint32_t now)
{
    if (!line[0]) return 0;
    z->lines++;
    char *f[18];
    int n = split_csv(line, f, 18);
    char t = f[0][0];
    if (t == 'H' && n >= 7) {
        snprintf(z->probe_ver, sizeof(z->probe_ver), "%s", f[1]);
        z->aps = atoi(f[5]);
        z->fps = atoi(f[6]);
        if (n >= 8) z->c6_wch = atoi(f[7]);
        z->air_us = n >= 9 ? strtoul(f[8], NULL, 10) : 0;
        z->frames_total += z->fps;
        z->last_hb_ms = now;
        int hc = atoi(f[2]);
        z->hb_ch = hc >= 11 && hc <= 26 ? hc : 0;
        if (z->walking) {
            /* 0.9.9: distinct seconds (up_s; a repeat does not count) and a second
               with the probe on another channel adds no frames/airtime */
            long up = n >= 10 ? atol(f[9]) : -1;
            int hch = atoi(f[2]);
            if (up >= 0 && up == z->wk_last_up) return t;
            if (up >= 0) z->wk_last_up = up;
            if (z->channel >= 11 && hch >= 11 && hch != z->channel) {
                z->wk_bad_ch++;
            } else {
                z->wk_frames += z->fps;
                z->wk_air += z->air_us;
                z->wk_h++;
                if (z->channel >= 11 && !z->hb_ch) z->wk_no_ch++; /* the C6 did not confirm its channel */
            }
        }
    } else if (t == 'N' && n >= 5) {
        snprintf(z->nstate, sizeof(z->nstate), "%s", f[1]);
    } else if (t == 'R' && n >= 10) {
        /* 1 s summary per transmitter (ESP-NOW mode) */
        if (!frame_ok(z, f[1], f[5])) return 0;
        uint16_t src = (uint16_t)hex(f[2]);
        uint16_t pan = (uint16_t)hex(f[3]);
        int cnt = atoi(f[4]);
        int fl = (int)hex(f[8]);
        if (pan != z->pan && !((fl & 4) && pan == 0xffff)) return 0;
        add_sample(z, src, atoi(f[5]), atoi(f[7]), cnt > 0 ? cnt : 1, now);
        if (n >= 11) add_tx(z, src, cnt, atoi(f[10]));
        zp_heard_t *h = heard(z, src);
        if (!h) return t;
        if (fl & 1) h->beacon = true;
        match_ieee(z, h, strtoull(f[9], NULL, 16));
    } else if (t == 'O' && f[0][1] == 0 && n >= 5) {
        /* data frames per NWK source (ESP-NOW mode) */
        if (!frame_ok(z, f[1], "0")) return 0;
        if (hex(f[3]) != z->pan) return 0;
        add_org(z, (uint16_t)hex(f[2]), atoi(f[4]));
    } else if (t == 'I' && n >= 8) {
        if (atoi(f[2]) <= 0) return t;
        z->ed_last_p50 = atoi(f[4]);
        z->ed_last_busy = atoi(f[7]);
        walk_on_ed(z, atoi(f[1]), atoi(f[2]), z->ed_last_p50, atoi(f[6]), z->ed_last_busy);
        if (z->dual && atoi(f[2]) >= 20)
            for (int k = 0; k < 2; k++)
                if (atoi(f[1]) == z->dual_ch[k]) {
                    z->dual_ed_n[k]++;
                    z->dual_ed_sum[k] += z->ed_last_p50;
                    break; /* same channel twice: counts for A */
                }
    } else if (t == 'K' && n >= 9) {
        if (!frame_ok(z, f[1], f[4]) || !z->dual) return t;
        dual_add(z, atoi(f[1]), (uint16_t)hex(f[2]), (uint16_t)hex(f[3]), atoi(f[4]), atoi(f[5]), atoi(f[6]),
                 f[7][0] == '1', f[8][0] == '1');
    } else if (t == 'D' && n >= 12) {
        if (!frame_ok(z, f[1], f[2])) return 0;
        uint16_t pan = (uint16_t)hex(f[4]);
        if (pan != z->pan) return 0;
        uint16_t ms = (uint16_t)hex(f[5]), ns = (uint16_t)hex(f[7]);
        uint64_t ieee = strtoull(f[11], NULL, 16);
        add_sample(z, ms, atoi(f[2]), atoi(f[3]), 1, now);
        if (n >= 13) add_tx(z, ms, 1, atoi(f[12]));
        if (f[10][0] == '0' && f[10][1] == 0) add_org(z, ns, 1); /* nft 0 = data */
        if (ieee && ms == ns) match_ieee(z, heard(z, ms), ieee);
    } else if (t == 'C' && n >= 8) {
        if (!frame_ok(z, f[1], f[2])) return 0;
        if (f[5][0] == 'x') return t;
        uint16_t pan = (uint16_t)hex(f[4]);
        if (pan != z->pan && pan != 0xffff) return 0;
        add_sample(z, (uint16_t)hex(f[5]), atoi(f[2]), atoi(f[3]), 1, now);
        if (n >= 9) add_tx(z, (uint16_t)hex(f[5]), 1, atoi(f[8]));
    } else if (t == 'B' && n >= 10) {
        if (!frame_ok(z, f[1], f[2])) return 0;
        if ((uint16_t)hex(f[4]) != z->pan) return 0;
        uint16_t src = (uint16_t)hex(f[5]);
        add_sample(z, src, atoi(f[2]), atoi(f[3]), 1, now);
        if (n >= 11) add_tx(z, src, 1, atoi(f[10]));
        zp_heard_t *h = heard(z, src);
        if (h) h->beacon = true;
    } else if (t == 'E' && n >= 4) {
        int ch = atoi(f[1]);
        if (ch >= 11 && ch <= 26) {
            z->ed_avg[ch] = f[2][0] ? atoi(f[2]) : -128;
            z->ed[ch] = f[3][0] ? atoi(f[3]) : -128;
        }
    } else if (t == 'O' && f[0][1] == 'K' && n >= 2) {
        if (!strncmp(f[1], "APP ", 4)) snprintf(z->c6_app, sizeof(z->c6_app), "%s", f[1] + 4);
    } else if (t == 'P' && n >= 6) {
        if (z->nnets < ZP_NETS) {
            zp_net_t *p = &z->nets[z->nnets++];
            p->ch = atoi(f[1]);
            p->pan = (uint16_t)hex(f[2]);
            p->ext = strtoull(f[3], NULL, 16);
            p->n = atoi(f[4]);
            p->rssi = atoi(f[5]);
        }
    } else if (t == 'S' && n >= 2) {
        if (!strcmp(f[1], "begin")) z->survey_busy = true;
        else if (!strcmp(f[1], "end")) {
            z->survey_busy = false;
            z->survey_have = true;
        } else if (!strcmp(f[1], "scan_begin")) {
            z->scan_busy = true;
        } else if (!strcmp(f[1], "scan_end")) {
            z->scan_busy = false;
            z->scan_done = true;
        } else if (!strcmp(f[1], "cmp_end") && z->dual) {
            z->dual_rounds++;
        }
    }
    return t;
}

/* ------------------------------------------------------------ point (walkStart / walkFinish) */

void zp_walk_start(zp_core_t *z, uint32_t now)
{
    for (int i = 0; i < z->nh; i++) {
        z->h[i].wn = 0;
        z->h[i].wtx = z->h[i].wtxb = z->h[i].worg = 0;
    }
    z->walking = true;
    z->wk_t0 = now;
    z->wk_frames0 = z->frames_total;
    z->wk_frames = z->wk_air = z->wk_h = 0;
    z->wk_ed_n = z->wk_ed_p50_sum = z->wk_ed_busy_sum = 0;
    z->wk_ed_max = -128;
    z->wifi_acc_pps = z->wifi_acc_n = 0;
    z->wifi_acc_max = -127;
    z->wk_bad_ch = z->wk_no_ch = 0;
    z->wk_last_up = -1;
    z->wk_link = ZP_LINK_WIRED;
    z->wk_link_rx = z->wk_link_lost = 0;
}

void zp_walk_link(zp_core_t *z, int link, uint32_t rx, uint32_t lost)
{
    z->wk_link = link;
    z->wk_link_rx = rx;
    z->wk_link_lost = lost;
}

/* Invalid (no score): the link was gone for more than a third of the 30 s,
 * or the probe was on another channel. Partial (scored, flagged): a few
 * seconds missing, fewer than 3 of the 4 ED answers, or ESP-NOW lost more
 * than 10% of the packets. */
int zp_walk_quality(int secs, int bad_ch, int ed_n, int link, uint32_t link_rx, uint32_t link_lost, char *why,
                    size_t n)
{
    bool wl = link == ZP_LINK_ESPNOW;
    uint32_t tot = wl ? link_rx + link_lost : 0;
    int loss = tot ? (int)(100 * link_lost / tot) : 0;
    if (bad_ch >= 3) { /* first: since 0.9.9 those seconds are not link seconds */
        snprintf(why, n, "C6 fora do canal %d s", bad_ch); /* or did not say it */
        return ZP_Q_INVALID;
    }
    if (secs < 20) {
        snprintf(why, n, "link %d/30 s", secs);
        return ZP_Q_INVALID;
    }
    if (secs < 27) {
        snprintf(why, n, "link %d/30 s", secs);
        return ZP_Q_PARTIAL;
    }
    if (loss > 10) {
        snprintf(why, n, "ESP-NOW perdeu %d%%", loss);
        return ZP_Q_PARTIAL;
    }
    if (ed_n < 3) {
        snprintf(why, n, "ED %d/4", ed_n);
        return ZP_Q_PARTIAL;
    }
    if (wl && !tot) { /* no ESP-NOW count is not 0% loss */
        snprintf(why, n, "ESP-NOW sem amostra");
        return ZP_Q_PARTIAL;
    }
    if (n) why[0] = 0;
    return ZP_Q_OK;
}

const char *zp_quality_text(int q)
{
    return q == ZP_Q_INVALID ? "invalida" : q == ZP_Q_PARTIAL ? "parcial" : "ok";
}

void zp_walk_wifi(zp_core_t *z, int pps, int max_rssi)
{
    if (!z->walking) return;
    z->wifi_acc_pps += pps;
    z->wifi_acc_n++;
    z->wifi_acc_max = maxi(z->wifi_acc_max, max_rssi);
}

/* interfScore: the worse of two signals.
 *  ED: median energy on the Zigbee channel, -95 dBm = 0 ... -70 dBm = 100
 *  Wi-Fi: strongest signal on the overlapping channel (-85 = 0 ... -50 = 100),
 *         weighted by volume (100 packets/s or more = full weight) */
int zp_interf_score(int ed_p50, int wifi_max, int wifi_pps, bool wifi_on)
{
    int ed = ed_p50 > -128 ? clampi((ed_p50 + 95) * 100 / 25, 0, 100) : -1;
    int wf = -1;
    if (wifi_on) {
        int sig = clampi((wifi_max + 85) * 100 / 35, 0, 100);
        wf = sig * (wifi_pps < 100 ? wifi_pps : 100) / 100;
    }
    return maxi(ed, wf);
}

const char *zp_interf_text(int v)
{
    if (v < 0) return "?";
    if (v < 25) return "baixa";
    if (v < 50) return "media";
    return "ALTA";
}

const char *zp_score_text(int s)
{
    if (s >= 75) return "OTIMO";
    if (s >= 50) return "OK";
    if (s >= 30) return "FRACO";
    return "RUIM";
}

void zp_walk_finish(zp_core_t *z, zp_result_t *r)
{
    z->walking = false;
    memset(r, 0, sizeof(*r));
    r->best = r->second = r->coord = -127;
    r->frames = z->frames_total - z->wk_frames0;
    r->wifi_pps = z->wifi_acc_n ? (int)(z->wifi_acc_pps / z->wifi_acc_n) : 0;
    r->wifi_max = z->wifi_acc_max;
    r->wifi_ch = z->wifi_ch;
    r->secs = (int)z->wk_h;
    r->fps = z->wk_h ? (float)z->wk_frames / z->wk_h : 0;
    r->air_pct = z->wk_h ? z->wk_air / (z->wk_h * 10000.0f) : 0;
    r->ed_p50 = z->wk_ed_n ? z->wk_ed_p50_sum / z->wk_ed_n : -128;
    r->ed_max = z->wk_ed_n ? z->wk_ed_max : -128;
    r->ed_busy = z->wk_ed_n ? z->wk_ed_busy_sum / z->wk_ed_n : -1;
    r->interf = zp_interf_score(r->ed_p50, r->wifi_max, r->wifi_pps, z->wifi_acc_n > 0);

    int rt_m[ZP_MAXH], rt_i[ZP_MAXH], nrt = 0;
    uint32_t tk_v[ZP_MAXH];
    int tk_i[ZP_MAXH], ntk = 0;
    uint32_t tx_tot = 0, tx_mmw = 0, org_mmw = 0;
    for (int i = 0; i < z->nh; i++) {
        const zp_heard_t *h = &z->h[i];
        tx_tot += h->wtx;
        r->org_total += h->worg;
        if (zp_is_mmw(z, h)) {
            tx_mmw += h->wtx;
            org_mmw += h->worg;
        }
        if (h->worg) {
            tk_v[ntk] = h->worg;
            tk_i[ntk++] = i;
        }
        if (!h->wn) continue;
        r->heard_n++;
        int m = zp_median(h->w, h->wn);
        if (h->a == 0x0000) r->coord = m;
        if (!zp_is_routerish(z, h)) continue;
        r->routers_heard++;
        if (m >= -80) r->routers_ok++;
        if (m >= -70) r->routers_good++;
        rt_m[nrt] = m;
        rt_i[nrt++] = i;
    }
    r->mmw_org_pct = r->org_total ? 100.0f * org_mmw / r->org_total : 0;
    r->mmw_tx_pct = tx_tot ? 100.0f * tx_mmw / tx_tot : 0;
    /* stable sorts, strongest / most talkative first (std::sort is not stable,
       but ties only change the order of equal values) */
    for (int i = 1; i < nrt; i++) {
        int m = rt_m[i], x = rt_i[i], j = i - 1;
        while (j >= 0 && rt_m[j] < m) {
            rt_m[j + 1] = rt_m[j];
            rt_i[j + 1] = rt_i[j];
            j--;
        }
        rt_m[j + 1] = m;
        rt_i[j + 1] = x;
    }
    for (int i = 1; i < ntk; i++) {
        uint32_t v = tk_v[i];
        int x = tk_i[i], j = i - 1;
        while (j >= 0 && tk_v[j] < v) {
            tk_v[j + 1] = tk_v[j];
            tk_i[j + 1] = tk_i[j];
            j--;
        }
        tk_v[j + 1] = v;
        tk_i[j + 1] = x;
    }
    char buf[24];
    if (nrt > 0) {
        r->best = rt_m[0];
        snprintf(r->best_lab, sizeof(r->best_lab), "%s", zp_label(z, &z->h[rt_i[0]], buf));
    }
    if (nrt > 1) {
        r->second = rt_m[1];
        snprintf(r->second_lab, sizeof(r->second_lab), "%s", zp_label(z, &z->h[rt_i[1]], buf));
    }
    r->top_n = nrt < 6 ? nrt : 6;
    for (int k = 0; k < r->top_n; k++) {
        r->top_idx[k] = rt_i[k];
        r->top_med[k] = rt_m[k];
    }
    r->talk_n = ntk < 8 ? ntk : 8;
    for (int k = 0; k < r->talk_n; k++) r->talk_idx[k] = tk_i[k];

    /* score: 60% quality of the best link, 40% redundancy (routers >= -80) */
    int link = clampi((r->best + 95) * 60 / 45, 0, 60);
    int red = (r->routers_ok < 4 ? r->routers_ok : 4) * 10;
    r->score = link + red;
    r->quality = zp_walk_quality(r->secs, z->wk_bad_ch + z->wk_no_ch, z->wk_ed_n, z->wk_link, z->wk_link_rx,
                                 z->wk_link_lost, r->why, sizeof(r->why));
    if (r->quality == ZP_Q_INVALID) r->score = -1;
    /* no Wi-Fi monitor: interference is ED only; noted, quality unchanged */
    if (z->wifi_acc_n == 0 && r->quality != ZP_Q_INVALID) {
        size_t l = strlen(r->why);
        snprintf(r->why + l, sizeof(r->why) - l, "%ssem Wi-Fi", l ? "; " : "");
    }
}

/* ------------------------------------------------------------ CSV (walkFinish) */

const char ZP_SUMMARY_HDR[] =
    "session,point,location,ms,phase,transport,score,routers_heard,routers_ok,routers_good,"
    "best_rssi,best,second_rssi,second,coord_rssi,frames,secs,fps,air_pct,mmw_orig_pct,mmw_tx_pct,"
    "ed_p50,ed_max,ed_busy,wifi_ch,wifi_pps,wifi_max_rssi,interf,quality,quality_why,"
    "schema,capture_id,host,host_ver,probe,probe_ver,core_ver,zb_ch,pan,wifi_src,ed_n,link_rx,link_lost";
const char ZP_DETAIL_HDR[] =
    "session,point,location,nwk,label,type,median,max,count,tx_frames,tx_bytes,orig_frames,mmw,capture_id";
const char ZP_NOTES_HDR[] = "session,point,location,ms,note";

const char *zp_csv_clean(const char *s, char *out, size_t n)
{
    size_t k = 0;
    if (!n) return out;
    for (; s && *s && k + 1 < n; s++) {
        char ch = *s;
        out[k++] = (ch == ',' || ch == '"' || ch == '\r' || ch == '\n') ? ' ' : ch;
    }
    out[k] = 0;
    return out;
}

int zp_summary_csv(const zp_core_t *z, const zp_result_t *r, const zp_meta_t *m, char *out, size_t n)
{
    char loc[48], bl[24], sl[24], host[32], hv[16], pr[20], pv[16];
    return snprintf(out, n,
                    "%u,%u,%s,%u,%s,%s,%d,%d,%d,%d,%d,%s,%d,%s,%d,%u,%d,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%s,%s,"
                    "%d,%s,%s,%s,%s,%s,%s,%d,%04x,%s,%d,%u,%u",
                    (unsigned)m->session, (unsigned)m->point, zp_csv_clean(m->loc, loc, sizeof(loc)), (unsigned)m->ms,
                    m->baseline ? "baseline" : "depois", m->transport ? m->transport : "", r->score, r->routers_heard,
                    r->routers_ok, r->routers_good, r->best, zp_csv_clean(r->best_lab, bl, sizeof(bl)), r->second,
                    zp_csv_clean(r->second_lab, sl, sizeof(sl)), r->coord, (unsigned)r->frames, r->secs,
                    (double)r->fps, (double)r->air_pct, (double)r->mmw_org_pct, (double)r->mmw_tx_pct, r->ed_p50,
                    r->ed_max, r->ed_busy, r->wifi_ch, r->wifi_pps, r->wifi_max, r->interf,
                    zp_quality_text(r->quality), r->why, ZP_CSV_SCHEMA, m->capture_id ? m->capture_id : "",
                    zp_csv_clean(m->host, host, sizeof(host)), zp_csv_clean(m->host_ver, hv, sizeof(hv)),
                    zp_csv_clean(m->probe, pr, sizeof(pr)), zp_csv_clean(z->probe_ver, pv, sizeof(pv)),
                    ZP_CORE_VERSION, z->channel, z->pan, m->wifi_src ? m->wifi_src : "", z->wk_ed_n,
                    (unsigned)z->wk_link_rx, (unsigned)z->wk_link_lost);
}

void zp_detail_csv(const zp_core_t *z, const zp_meta_t *m, void (*emit)(const char *row, void *ctx), void *ctx)
{
    char buf[24], lb[24], lc[48], row[192];
    for (int i = 0; i < z->nh; i++) {
        const zp_heard_t *h = &z->h[i];
        if (!h->wn && !h->worg && !h->wtx) continue;
        int mx = -127;
        for (int k = 0; k < h->wn; k++) mx = maxi(mx, h->w[k]);
        snprintf(row, sizeof(row), "%u,%u,%s,%x,%s,%c,%d,%d,%u,%u,%u,%u,%d,%s", (unsigned)m->session,
                 (unsigned)m->point, zp_csv_clean(m->loc, lc, sizeof(lc)), h->a, zp_csv_clean(zp_label(z, h, buf), lb, sizeof(lb)), zp_type(z, h), h->wn ? zp_median(h->w, h->wn) : -127, mx,
                 (unsigned)h->wn, (unsigned)h->wtx, (unsigned)h->wtxb, (unsigned)h->worg, zp_is_mmw(z, h) ? 1 : 0,
                 m->capture_id ? m->capture_id : "");
        emit(row, ctx);
    }
}

/* ------------------------------------------------------------ survey and scan */

void zp_wifi_overlap(const int cnt[15], const int best[15], int zch, int *n, int *rssi)
{
    int fz = 2405 + 5 * (zch - 11);
    *n = 0;
    *rssi = -127;
    for (int c = 1; c <= 13; c++) {
        int fw = 2412 + 5 * (c - 1);
        if (abs(fz - fw) <= 12) {
            *n += cnt[c];
            if (best[c] > *rssi) *rssi = best[c];
        }
    }
}

void zp_survey_clear(zp_core_t *z)
{
    for (int c = 0; c < 27; c++) z->ed[c] = z->ed_avg[c] = -128;
    z->survey_busy = false;
    z->survey_have = false;
}

void zp_scan_clear(zp_core_t *z)
{
    z->nnets = 0;
    z->scan_busy = false;
    z->scan_done = false;
}

int zp_scan_pick(const zp_core_t *z, bool pan_set)
{
    int best = -1;
    for (int i = 0; i < z->nnets; i++) {
        const zp_net_t *n = &z->nets[i];
        if (pan_set && n->pan != z->pan) continue;
        if (n->ch < 11 || n->ch > 26) continue;
        if (best < 0 || n->n > z->nets[best].n || (n->n == z->nets[best].n && n->rssi > z->nets[best].rssi))
            best = i;
    }
    return best;
}

int zp_cleanest(const zp_core_t *z, const int wifi_n[27])
{
    int best = -1;
    for (int ch = 11; ch <= 26; ch++) {
        if (z->ed[ch] == -128) continue;
        if (best < 0 || z->ed[ch] < z->ed[best] ||
            (z->ed[ch] == z->ed[best] && wifi_n && wifi_n[ch] < wifi_n[best]))
            best = ch;
    }
    return best;
}

/* ------------------------------------------------------------ Redes A x B (core 1.1) */

int zp_scan_other(const zp_core_t *z, uint16_t pan_a)
{
    int best = -1;
    for (int i = 0; i < z->nnets; i++) {
        const zp_net_t *n = &z->nets[i];
        if (n->pan == pan_a || n->ch < 11 || n->ch > 26) continue;
        if (best < 0 || n->n > z->nets[best].n || (n->n == z->nets[best].n && n->rssi > z->nets[best].rssi))
            best = i;
    }
    return best;
}

void zp_dual_start(zp_core_t *z, int ch_a, uint16_t pan_a, int ch_b, uint16_t pan_b)
{
    z->dual = true;
    z->dual_ch[0] = ch_a;
    z->dual_ch[1] = ch_b;
    z->dual_pan[0] = pan_a;
    z->dual_pan[1] = pan_b;
    z->ndr = 0;
    z->dual_rounds = 0;
    z->dual_ed_n[0] = z->dual_ed_n[1] = 0;
    z->dual_ed_sum[0] = z->dual_ed_sum[1] = 0;
}

/* Same 60 + 40 as the point score (best router, routers >= -80), minus the
   depth (each hop past 2: -5, max -15) and the channel energy (medium -5,
   high -10). Nothing heard = 0. */
int zp_dual_score(int best, int good, int depth, int interf)
{
    if (best <= -127) return 0;
    int s = clampi((best + 95) * 60 / 45, 0, 60) + (good < 4 ? good : 4) * 10;
    if (depth > 2) s -= clampi((depth - 2) * 5, 0, 15);
    if (interf >= 50) s -= 10;
    else if (interf >= 25) s -= 5;
    return clampi(s, 0, 100);
}

/* Migrate: B at least 15 better, or A weak (< 50) and B ok (>= 50). Stay: A
   ok. Later: both weak, or (end device) no router of B with room for a child
   here. No B: no beacon of B at this spot. */
int zp_dual_verdict(int sa, int sb, int routers_b, bool end_device, int edcap_b, char *why, size_t n)
{
    if (routers_b <= 0) {
        snprintf(why, n, "B nao chega aqui");
        return ZP_V_NONE;
    }
    int v;
    if (sb >= sa + 15) {
        v = ZP_V_MIGRATE;
        snprintf(why, n, "B +%d", sb - sa);
    } else if (sa < 50 && sb >= 50) {
        v = ZP_V_MIGRATE;
        snprintf(why, n, "A fraca e B ok");
    } else if (sa >= 50) {
        v = ZP_V_STAY;
        snprintf(why, n, "A ok");
    } else {
        v = ZP_V_LATER;
        snprintf(why, n, "as duas fracas");
    }
    if (v == ZP_V_MIGRATE && end_device && edcap_b <= 0) {
        snprintf(why, n, "B sem pai com vaga");
        return ZP_V_LATER;
    }
    return v;
}

const char *zp_verdict_text(int v)
{
    switch (v) {
    case ZP_V_MIGRATE: return "migra";
    case ZP_V_STAY: return "fica";
    case ZP_V_LATER: return "depois";
    default: return "sem B";
    }
}

const char *zp_dual_label(const zp_core_t *z, const zp_dual_r_t *d, char buf[24])
{
    if (d->src == 0x0000) return "COORD";
    int r = zp_reg_by_nwk_net(z, d->src, d->net);
    if (r >= 0) return z->reg[r].label;
    snprintf(buf, 24, "0x%04x", d->src);
    return buf;
}

void zp_dual_finish(zp_core_t *z, zp_dual_res_t *r)
{
    z->dual = false;
    memset(r, 0, sizeof(*r));
    r->rounds = z->dual_rounds;
    for (int k = 0; k < 2; k++) {
        zp_dual_net_t *t = &r->net[k];
        t->best = t->coord = -127;
        t->best_depth = -1;
        t->ed_n = z->dual_ed_n[k];
        t->ed_p50 = t->ed_n ? z->dual_ed_sum[k] / t->ed_n : -128;
        t->interf = t->ed_n ? zp_interf_score(t->ed_p50, 0, 0, false) : -1;
        for (int i = 0; i < z->ndr; i++) {
            const zp_dual_r_t *d = &z->dr[i];
            if (d->net != k || !d->n) continue;
            int m = d->sum / d->n;
            t->routers++;
            if (m >= -80) t->good++;
            if (d->src == 0x0000) t->coord = m;
            if (m >= -85 && d->edcap) t->edcap++;
            if (m > t->best) {
                t->best = m;
                t->best_src = d->src;
                t->best_depth = d->depth;
            }
        }
        t->score = zp_dual_score(t->best, t->good, t->best_depth, t->interf < 0 ? 0 : t->interf);
    }
    /* quality: at least 4 rounds (of 8); ED on both channels in half of them */
    if (r->rounds < 4) {
        r->quality = ZP_Q_INVALID;
        snprintf(r->why, sizeof(r->why), "rodadas %d/%d", r->rounds, ZP_DUAL_ROUNDS);
    } else if (r->rounds < ZP_DUAL_ROUNDS - 1 || r->net[0].ed_n * 2 < r->rounds || r->net[1].ed_n * 2 < r->rounds) {
        r->quality = ZP_Q_PARTIAL;
        snprintf(r->why, sizeof(r->why), "rodadas %d ED %d/%d", r->rounds, r->net[0].ed_n, r->net[1].ed_n);
    }
    if (r->quality == ZP_Q_INVALID) {
        r->v_router = r->v_end = ZP_V_NONE;
        snprintf(r->vwhy, sizeof(r->vwhy), "medicao invalida");
        return;
    }
    char w2[40];
    r->v_router = zp_dual_verdict(r->net[0].score, r->net[1].score, r->net[1].routers, false, r->net[1].edcap,
                                  r->vwhy, sizeof(r->vwhy));
    r->v_end = zp_dual_verdict(r->net[0].score, r->net[1].score, r->net[1].routers, true, r->net[1].edcap, w2,
                               sizeof(w2));
    r->a_thin = r->net[0].good <= 1;
}

const char ZP_REDES_HDR[] =
    "schema,capture_id,session,point,location,ms,phase,transport,host,host_ver,probe,probe_ver,core_ver,"
    "ch_a,pan_a,ch_b,pan_b,rounds,quality,quality_why,"
    "score_a,routers_a,good_a,best_a,best_a_src,depth_a,coord_a,edcap_a,ed_a,interf_a,"
    "score_b,routers_b,good_b,best_b,best_b_src,depth_b,coord_b,edcap_b,ed_b,interf_b,"
    "v_router,v_end,verdict_why,a_thin";
const char ZP_REDES_DISP_HDR[] =
    "capture_id,session,point,location,ieee,nwk,label,type,verdict,score_a,score_b";

int zp_redes_csv(const zp_core_t *z, const zp_dual_res_t *r, const zp_meta_t *m, char *out, size_t n)
{
    char loc[48], host[32], hv[16], pr[20], pv[16];
    int k = snprintf(out, n, "%d,%s,%u,%u,%s,%u,%s,%s,%s,%s,%s,%s,%s,%d,%04x,%d,%04x,%d,%s,%s", ZP_CSV_SCHEMA,
                     m->capture_id ? m->capture_id : "", (unsigned)m->session, (unsigned)m->point,
                     zp_csv_clean(m->loc, loc, sizeof(loc)), (unsigned)m->ms, m->baseline ? "baseline" : "depois",
                     m->transport ? m->transport : "", zp_csv_clean(m->host, host, sizeof(host)),
                     zp_csv_clean(m->host_ver, hv, sizeof(hv)), zp_csv_clean(m->probe, pr, sizeof(pr)),
                     zp_csv_clean(z->probe_ver, pv, sizeof(pv)), ZP_CORE_VERSION, z->dual_ch[0], z->dual_pan[0],
                     z->dual_ch[1], z->dual_pan[1], r->rounds, zp_quality_text(r->quality), r->why);
    for (int i = 0; i < 2 && k > 0 && (size_t)k < n; i++) {
        const zp_dual_net_t *t = &r->net[i];
        k += snprintf(out + k, n - k, ",%d,%d,%d,%d,%04x,%d,%d,%d,%d,%d", t->score, t->routers, t->good, t->best,
                      t->best_src, t->best_depth, t->coord, t->edcap, t->ed_p50, t->interf);
    }
    if (k > 0 && (size_t)k < n)
        k += snprintf(out + k, n - k, ",%s,%s,%s,%d", zp_verdict_text(r->v_router), zp_verdict_text(r->v_end),
                      r->vwhy, r->a_thin ? 1 : 0);
    return k;
}

void zp_redes_disp_csv(const zp_core_t *z, const zp_dual_res_t *r, const zp_meta_t *m,
                       void (*emit)(const char *row, void *ctx), void *ctx)
{
    char row[192], lc[48], lb[24];
    for (int i = 0; i < z->nreg; i++) {
        const zp_reg_t *d = &z->reg[i];
        if (d->net || d->type == 'C' || !zp_room_in_point(d->room, m->loc)) continue;
        int v = d->type == 'E' ? r->v_end : r->v_router;
        snprintf(row, sizeof(row), "%s,%u,%u,%s,0x%016llx,%04x,%s,%c,%s,%d,%d", m->capture_id ? m->capture_id : "",
                 (unsigned)m->session, (unsigned)m->point, zp_csv_clean(m->loc, lc, sizeof(lc)),
                 (unsigned long long)d->ieee, d->nwk, zp_csv_clean(d->label, lb, sizeof(lb)), d->type,
                 zp_verdict_text(v), r->net[0].score, r->net[1].score);
        emit(row, ctx);
    }
}
