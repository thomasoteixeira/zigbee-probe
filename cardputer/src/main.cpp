// TH Zigbee Field — Cardputer ADV + sonda ZigProbe (Seeed XIAO ESP32-C6)
//
// Telas (TAB alterna):
//   LIVE   quem o Cardputer esta ouvindo agora, ordenado por RSSI
//   WALK   digite o nome do local, ENTER captura 30 s e da a nota do ponto
//   SURVEY energia por canal Zigbee (C6) + redes Wi-Fi por canal (S3)
//
// Teclas na LIVE: b = beacon request, l = liga/desliga log bruto no SD
//
// Arquivos no SD (/zigbee):
//   devices.csv        mapa ieee/nwk -> nome (gerado do Zigbee2MQTT)
//   config.txt         channel=25 / pan=238b
//   walk_summary.csv   uma linha por ponto medido
//   walk_detail.csv    cada dispositivo ouvido em cada ponto
//   raw_<sessao>.csv   log bruto (opcional)

#include <M5Cardputer.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <vector>
#include <algorithm>
#include "bootdiag.h"
#include <esp_now.h>
#include <esp_wifi.h>
#include "freertos/stream_buffer.h"

#define APP_VER "0.2.1"

// ---------------------------------------------------------------- config
static uint8_t  g_channel = 25;
static uint16_t g_pan = 0x238b;
static int      g_rotation = -1;  // -1 = automatico
static const uint32_t LINK_BAUD = 460800;
static const uint32_t WALK_MS = 30000;

// SD do Cardputer
static const int SD_SCK = 40, SD_MISO = 39, SD_MOSI = 14, SD_CS = 12;

HardwareSerial Link(1);
M5Canvas canvas(&M5.Display);
static bool g_skipSd = false, g_skipWifi = false;

static bool g_sdOk = false;
static int  g_linkRx = -1, g_linkTx = -1;
static bool g_linkOk = false;

// ------------------------------------------------------------ transporte
// O C6 pode estar no cabo (UART no header ou na Grove) ou solto, falando por
// ESP-NOW. O protocolo de linhas e o mesmo nos dois casos.
enum Transport { T_NONE, T_UART, T_ENOW };
static Transport g_transport = T_NONE;
static const uint8_t ENOW_MAGIC[3] = {'Z', 'F', '1'};
static const uint8_t ENOW_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static const int ENOW_CH = 1;   // longe do Zigbee 25 (2475 MHz) para nao poluir a medicao
static StreamBufferHandle_t g_enowRx = nullptr;
static bool g_enowOn = false;
static uint8_t g_enowSeq = 0;
static volatile uint32_t g_enowPk = 0;
static volatile uint32_t g_enowAny = 0;
static uint32_t g_lastHb = 0;
static String g_probeVer = "?";
static uint32_t g_fps = 0, g_aps = 0, g_framesTotal = 0;
static uint32_t g_session = 1, g_point = 0;
static bool g_rawLog = false;
static File g_rawFile;
static String g_status = "";
static uint32_t g_statusUntil = 0;

// ------------------------------------------------------- registro (csv)
struct RegDev {
  uint16_t nwk;      // 0xffff = desconhecido
  uint64_t ieee;
  char type;         // C R E
  char label[24];
};
static std::vector<RegDev> g_reg;

static int regByNwk(uint16_t a) {
  for (size_t i = 0; i < g_reg.size(); i++) if (g_reg[i].nwk == a) return i;
  return -1;
}
static int regByIeee(uint64_t x) {
  for (size_t i = 0; i < g_reg.size(); i++) if (g_reg[i].ieee == x) return i;
  return -1;
}

// ------------------------------------------------------- quem foi ouvido
static const int MAXH = 160, RS = 16, WS = 48;
struct Heard {
  uint16_t a;
  int8_t   r[RS];
  uint8_t  ri, rn;
  uint8_t  lqi;
  uint32_t last;
  uint32_t cnt;
  int      reg;        // indice em g_reg ou -1
  bool     beacon;     // respondeu beacon (e router com certeza)
  int8_t   w[WS];      // amostras durante o walk
  uint8_t  wn;
};
static Heard g_h[MAXH];
static int g_nh = 0;

static Heard *heard(uint16_t a) {
  for (int i = 0; i < g_nh; i++) if (g_h[i].a == a) return &g_h[i];
  if (g_nh >= MAXH) return nullptr;
  Heard &h = g_h[g_nh++];
  memset(&h, 0, sizeof(h));
  h.a = a;
  h.reg = regByNwk(a);
  return &h;
}

static int medianOf(const int8_t *v, int n) {
  if (n <= 0) return -127;
  int8_t t[WS];
  memcpy(t, v, n);
  std::sort(t, t + n);
  return t[n / 2];
}
static int heardMedian(const Heard &h) { return medianOf(h.r, h.rn); }

static char heardType(const Heard &h) {
  if (h.a == 0x0000) return 'C';
  if (h.beacon) return 'R';
  if (h.reg >= 0) return g_reg[h.reg].type;
  return '?';
}
static const char *heardLabel(const Heard &h, char *buf) {
  if (h.a == 0x0000) return "COORDENADOR";
  if (h.reg >= 0) return g_reg[h.reg].label;
  sprintf(buf, "desconhecido %04x", h.a);
  return buf;
}
static bool isRouterish(const Heard &h) {
  char t = heardType(h);
  return t == 'R' || t == 'C';
}

static bool g_walking = false;

static void addSample(uint16_t a, int rssi, int lqi) {
  if (a == 0xffff || a == 0xfffe) return;
  Heard *h = heard(a);
  if (!h) return;
  h->r[h->ri] = rssi;
  h->ri = (h->ri + 1) % RS;
  if (h->rn < RS) h->rn++;
  h->lqi = lqi;
  h->last = millis();
  h->cnt++;
  if (g_walking && h->wn < WS) h->w[h->wn++] = rssi;
}

// ------------------------------------------------- monitor Wi-Fi (S3)
// O S3 fica em modo promiscuo (so escuta, nao transmite) no canal Wi-Fi
// que mais se sobrepoe ao canal Zigbee. Mede pacotes/s, bytes/s e o sinal
// mais forte: e a interferencia que o Zigbee esta sofrendo naquele ponto.
#include "esp_wifi.h"
static volatile uint32_t g_wPk = 0, g_wBy = 0;
static volatile int8_t   g_wMax = -127;
static uint32_t g_wifiPps = 0, g_wifiBps = 0;
static int      g_wifiMaxRssi = -127;
static int      g_wifiMonCh = 13;
static bool     g_wifiMonOn = false;
static uint32_t g_wifiAccPps = 0, g_wifiAccN = 0;   // media durante o walk
static int      g_wifiAccMax = -127;

static void IRAM_ATTR wifiSniffCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  g_wPk++;
  g_wBy += p->rx_ctrl.sig_len;
  if (p->rx_ctrl.rssi > g_wMax) g_wMax = p->rx_ctrl.rssi;
}

static int wifiChForZigbee(int zch) {
  int fz = 2405 + 5 * (zch - 11);
  int c = (fz - 2412 + 2) / 5 + 1;
  return constrain(c, 1, 13);
}

static void wifiMonStart() {
  if (g_transport == T_ENOW) return;
  g_wifiMonCh = wifiChForZigbee(g_channel);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(wifiSniffCb);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(g_wifiMonCh, WIFI_SECOND_CHAN_NONE);
  g_wifiMonOn = true;
}

static void wifiMonStop() {
  if (!g_wifiMonOn) return;
  esp_wifi_set_promiscuous(false);
  g_wifiMonOn = false;
}

static void wifiMonTick() {
  static uint32_t last = 0;
  if (millis() - last < 1000) return;
  last = millis();
  g_wifiPps = g_wPk; g_wPk = 0;
  g_wifiBps = g_wBy; g_wBy = 0;
  g_wifiMaxRssi = g_wMax; g_wMax = -127;
  if (g_walking) {
    g_wifiAccPps += g_wifiPps;
    g_wifiAccN++;
    g_wifiAccMax = std::max(g_wifiAccMax, g_wifiMaxRssi);
  }
}

// --------------------------------------------------------------- survey
static int  g_ed[27];     // max por canal (dBm), -128 = sem leitura
static int  g_edAvg[27];
static bool g_surveyBusy = false;
static bool g_surveyHave = false;
static int  g_wifiCnt[15], g_wifiBest[15];

// ------------------------------------------------------------- SD utils
static void loadConfig() {
  File f = SD.open("/zigbee/config.txt");
  if (!f) return;
  while (f.available()) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (l.startsWith("channel=")) g_channel = l.substring(8).toInt();
    else if (l.startsWith("pan=")) g_pan = strtoul(l.substring(4).c_str(), nullptr, 16);
    else if (l.startsWith("rotation=")) g_rotation = l.substring(9).toInt();
  }
  f.close();
}

static void loadRegistry() {
  File f = SD.open("/zigbee/devices.csv");
  if (!f) return;
  f.readStringUntil('\n');  // cabecalho
  while (f.available()) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (!l.length()) continue;
    int c1 = l.indexOf(','), c2 = l.indexOf(',', c1 + 1), c3 = l.indexOf(',', c2 + 1);
    int c4 = l.indexOf(',', c3 + 1);
    if (c1 < 0 || c2 < 0 || c3 < 0) continue;
    RegDev d;
    d.ieee = strtoull(l.substring(0, c1).c_str(), nullptr, 16);
    String nw = l.substring(c1 + 1, c2);
    d.nwk = nw.startsWith("-") ? 0xffff : strtoul(nw.c_str(), nullptr, 16);
    d.type = l.charAt(c2 + 1);
    String lab = l.substring(c3 + 1, c4 > 0 ? c4 : l.length());
    strncpy(d.label, lab.c_str(), sizeof(d.label) - 1);
    d.label[sizeof(d.label) - 1] = 0;
    g_reg.push_back(d);
  }
  f.close();
}

static void loadSession() {
  File f = SD.open("/zigbee/walk_summary.csv");
  uint32_t mx = 0;
  if (f) {
    while (f.available()) {
      String l = f.readStringUntil('\n');
      uint32_t s = l.toInt();
      if (s > mx) mx = s;
    }
    f.close();
  }
  g_session = mx + 1;
}

static void appendLine(const char *path, const char *header, const String &line) {
  bool exists = SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (!f) return;
  if (!exists && header) f.println(header);
  f.println(line);
  f.close();
}

static void setStatus(const String &s, uint32_t ms = 2500) {
  g_status = s;
  g_statusUntil = millis() + ms;
}

static void beep(int f = 2000, int ms = 60) { M5Cardputer.Speaker.tone(f, ms); }

// ----------------------------------------------------------- link com C6
static void enowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  g_enowAny++;
  if (len < 5 || memcmp(data, ENOW_MAGIC, 3) != 0 || data[3] != 'L') return;
  g_enowPk++;
  if (g_enowRx) xStreamBufferSend(g_enowRx, data + 4, len - 4, 0);
}

static bool enowStart() {
  if (g_enowOn) return true;
  if (!g_enowRx) g_enowRx = xStreamBufferCreate(8192, 1);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_channel(ENOW_CH, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(enowRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ENOW_BCAST, 6);
  peer.channel = ENOW_CH;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  g_enowOn = true;
  return true;
}

static void enowStop() {
  if (!g_enowOn) return;
  esp_now_unregister_recv_cb();
  esp_now_deinit();
  g_enowOn = false;
}

static void linkSend(const char *cmd) {
  if (g_transport == T_ENOW) {
    // magic + 'C' + seq + texto; enviado 2x (broadcast nao tem retry), o C6 descarta repetidos pelo seq
    uint8_t b[64];
    memcpy(b, ENOW_MAGIC, 3);
    b[3] = 'C';
    b[4] = ++g_enowSeq;
    size_t n = strnlen(cmd, sizeof(b) - 5);
    memcpy(b + 5, cmd, n);
    esp_now_send(ENOW_BCAST, b, 5 + n);
    delay(4);
    esp_now_send(ENOW_BCAST, b, 5 + n);
    return;
  }
  Link.print(cmd);
  Link.print('\n');
}

// le o que chegou por ESP-NOW procurando um heartbeat do C6
static bool enowHeard() {
  if (!g_enowRx) return false;
  static String buf;
  uint8_t tmp[256];
  size_t n;
  while ((n = xStreamBufferReceive(g_enowRx, tmp, sizeof(tmp), 0)) > 0) {
    for (size_t i = 0; i < n; i++) {
      char c = tmp[i];
      if (c == '\n') {
        bool ok = buf.startsWith("H,") || buf.startsWith("OK,");
        buf = "";
        if (ok) return true;
      } else if (buf.length() < 80) buf += c;
    }
  }
  return false;
}

static bool tryLink(int rx, int tx) {
  Link.end();
  Link.setRxBufferSize(8192);
  Link.begin(LINK_BAUD, SERIAL_8N1, rx, tx);
  uint32_t t0 = millis();
  String buf;
  while (millis() - t0 < 1600) {
    while (Link.available()) {
      char c = Link.read();
      if (c == '\n') {
        if (buf.startsWith("H,") || buf.startsWith("OK,")) {
          g_linkRx = rx;
          g_linkTx = tx;
          return true;
        }
        buf = "";
      } else if (buf.length() < 80) {
        buf += c;
      }
    }
    delay(5);
  }
  return false;
}

static void findProbe() {
  // header traseiro (G13/G15) nas duas orientacoes, depois Grove (G1/G2)
  const int pairs[][2] = {{15, 13}, {13, 15}, {1, 2}, {2, 1}};
  bool enow = enowStart();
  for (int round = 0; !g_linkOk; round++) {
    for (auto &p : pairs) {
      canvas.fillSprite(TFT_BLACK);
      canvas.setTextColor(TFT_CYAN);
      canvas.setCursor(4, 4);
      canvas.printf("TH ZIGBEE FIELD %s\n\n", APP_VER);
      canvas.setTextColor(TFT_WHITE);
      canvas.printf(" Procurando ZigProbe (C6)...\n\n");
      canvas.printf(" cabo: RX=G%d TX=G%d\n", p[0], p[1]);
      canvas.printf(" ESP-NOW: %s (canal %d)\n", enow ? "ouvindo" : "ERRO", ENOW_CH);
      canvas.printf("   pacotes: %lu  do C6: %lu\n\n", (unsigned long)g_enowAny, (unsigned long)g_enowPk);
      canvas.setTextColor(TFT_DARKGREY);
      canvas.printf(" C6 D6(TX) -> RX do Cardputer\n C6 D7(RX) <- TX do Cardputer\n GND comum, 3V3 ou 5V\n");
      canvas.printf("\n SD: %s  devices: %d", g_sdOk ? "ok" : "SEM SD", (int)g_reg.size());
      if (bd_wasCrash()) {
        canvas.setTextColor(TFT_RED);
        canvas.printf("\n boot anterior: %s no estagio %lu", bd_reasonName(bd_reason), (unsigned long)bd_prevStage);
      }
      canvas.pushSprite(0, 0);
      if (tryLink(p[0], p[1])) {
        g_linkOk = true;
        g_transport = T_UART;
        enowStop();
        break;
      }
      if (enow && enowHeard()) {
        g_linkOk = true;
        g_transport = T_ENOW;
        Link.end();
        break;
      }
    }
  }
  char cmd[12];
  snprintf(cmd, sizeof(cmd), "CH %d", g_channel);
  linkSend(cmd);
  beep(2600, 80);
}

static int splitCsv(char *s, char **f, int maxf) {
  int n = 0;
  f[n++] = s;
  for (char *p = s; *p && n < maxf; p++) {
    if (*p == ',') { *p = 0; f[n++] = p + 1; }
  }
  return n;
}

static void handleLine(char *line) {
  if (g_rawLog && g_rawFile) {
    g_rawFile.print(millis());
    g_rawFile.print(',');
    g_rawFile.println(line);
  }
  char *f[14];
  int n = splitCsv(line, f, 14);
  char t = f[0][0];
  if (t == 'H' && n >= 7) {
    g_probeVer = f[1];
    g_aps = atoi(f[5]);
    g_fps = atoi(f[6]);
    g_framesTotal += g_fps;
    g_lastHb = millis();
  } else if (t == 'D' && n >= 12) {
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan) return;
    int rssi = atoi(f[2]), lqi = atoi(f[3]);
    uint16_t ms = strtoul(f[5], nullptr, 16);
    uint16_t ns = strtoul(f[7], nullptr, 16);
    uint64_t ieee = strtoull(f[11], nullptr, 16);
    addSample(ms, rssi, lqi);
    if (ieee && ms == ns) {
      Heard *h = heard(ms);
      if (h && h->reg < 0) {
        int r = regByIeee(ieee);
        if (r >= 0) h->reg = r;
      }
    }
  } else if (t == 'C' && n >= 8) {
    if (f[5][0] == 'x') return;
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan && pan != 0xffff) return;
    addSample(strtoul(f[5], nullptr, 16), atoi(f[2]), atoi(f[3]));
  } else if (t == 'B' && n >= 10) {
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan) return;
    uint16_t src = strtoul(f[5], nullptr, 16);
    addSample(src, atoi(f[2]), atoi(f[3]));
    Heard *h = heard(src);
    if (h) h->beacon = true;
  } else if (t == 'E' && n >= 4) {
    int ch = atoi(f[1]);
    if (ch >= 11 && ch <= 26) {
      g_edAvg[ch] = f[2][0] ? atoi(f[2]) : -128;
      g_ed[ch] = f[3][0] ? atoi(f[3]) : -128;
    }
  } else if (t == 'S' && n >= 2) {
    if (!strcmp(f[1], "end")) {
      g_surveyBusy = false;
      g_surveyHave = true;
    }
  }
}

static char g_lb[200];
static int g_lbn = 0;
static void feedChar(char c);
static void pollLink() {
  if (g_transport == T_ENOW) {
    uint8_t tmp[256];
    size_t n;
    int guard = 16;
    while (guard-- && g_enowRx && (n = xStreamBufferReceive(g_enowRx, tmp, sizeof(tmp), 0)) > 0)
      for (size_t i = 0; i < n; i++) feedChar((char)tmp[i]);
    return;
  }
  int budget = 4000;
  while (Link.available() && budget--) feedChar(Link.read());
}

static void feedChar(char c) {
  {
    if (c == '\n') {
      g_lb[g_lbn] = 0;
      if (g_lbn) handleLine(g_lb);
      g_lbn = 0;
    } else if (c != '\r' && g_lbn < (int)sizeof(g_lb) - 1) {
      g_lb[g_lbn++] = c;
    }
  }
}

// ------------------------------------------------------------- desenho
static uint16_t rssiColor(int r) {
  if (r >= -65) return TFT_GREEN;
  if (r >= -75) return TFT_YELLOW;
  if (r >= -82) return TFT_ORANGE;
  return TFT_RED;
}

enum Screen { SCR_LIVE, SCR_WALK, SCR_SURVEY, SCR_N };
static Screen g_scr = SCR_LIVE;

static void drawHeader(const char *title) {
  canvas.fillRect(0, 0, 240, 12, 0x18E3);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(3, 2);
  canvas.print(title);
  canvas.setTextColor(TFT_WHITE);
  bool alive = millis() - g_lastHb < 2500;
  canvas.setCursor(70, 2);
  canvas.printf("ch%d %3luf/s", g_channel, (unsigned long)g_fps);
  canvas.setCursor(150, 2);
  canvas.setTextColor(alive ? TFT_GREEN : TFT_RED);
  canvas.print(alive ? (g_transport == T_ENOW ? "C6 ENOW" : "C6 cabo") : "C6 --");
  if (g_rawLog) {
    canvas.setTextColor(TFT_RED);
    canvas.setCursor(190, 2);
    canvas.print("REC");
  }
  canvas.setTextColor(g_sdOk ? TFT_DARKGREY : TFT_RED);
  canvas.setCursor(214, 2);
  canvas.print(g_sdOk ? "SD" : "!SD");
}

static void drawFooter(const char *txt) {
  canvas.fillRect(0, 124, 240, 11, 0x18E3);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 126);
  if (g_status.length() && millis() < g_statusUntil) {
    canvas.setTextColor(TFT_YELLOW);
    canvas.print(g_status);
  } else {
    canvas.print(txt);
  }
}

static void drawLive() {
  drawHeader("LIVE");
  std::vector<int> idx;
  uint32_t now = millis();
  int routers = 0;
  for (int i = 0; i < g_nh; i++) {
    if (now - g_h[i].last < 60000 && g_h[i].rn) {
      idx.push_back(i);
      if (isRouterish(g_h[i])) routers++;
    }
  }
  std::sort(idx.begin(), idx.end(), [](int a, int b) {
    return heardMedian(g_h[a]) > heardMedian(g_h[b]);
  });
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 15);
  canvas.printf("ouvidos: %d  routers: %d", (int)idx.size(), routers);
  canvas.setCursor(140, 15);
  if (g_wifiMonOn) {
    canvas.setTextColor(g_wifiPps > 300 ? TFT_ORANGE : TFT_MAGENTA);
    canvas.printf("WiFi%d %lup/s %d", g_wifiMonCh, (unsigned long)g_wifiPps, g_wifiMaxRssi);
  } else {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.print("WiFi mon: off");
  }
  char buf[24];
  int y = 26;
  for (size_t k = 0; k < idx.size() && y < 120; k++, y += 9) {
    Heard &h = g_h[idx[k]];
    int m = heardMedian(h);
    canvas.setTextColor(rssiColor(m));
    canvas.setCursor(3, y);
    canvas.printf("%4d", m);
    char t = heardType(h);
    canvas.setTextColor(t == 'R' || t == 'C' ? TFT_CYAN : TFT_DARKGREY);
    canvas.setCursor(32, y);
    canvas.print(t);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(42, y);
    canvas.print(heardLabel(h, buf));
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(210, y);
    canvas.printf("%2lus", (unsigned long)((now - h.last) / 1000));
  }
  drawFooter("TAB tela  b beacon  l log  r reset");
}

// ---------------------------------------------------------------- walk
enum WalkState { W_INPUT, W_CAPTURE, W_RESULT };
static WalkState g_ws = W_INPUT;
static String g_loc = "";
static uint32_t g_wStart = 0, g_wFrames0 = 0;
static int g_beaconsSent = 0;

struct WalkRes {
  int score, heardN, routersHeard, routersOk, routersGood;
  int best, second, coord;
  char bestLab[24], secondLab[24];
  int topIdx[6], topMed[6], topN;
  uint32_t frames;
  int wifiPps, wifiMax, wifiCh;
};
static WalkRes g_res;

static void walkStart() {
  for (int i = 0; i < g_nh; i++) g_h[i].wn = 0;
  g_walking = true;
  g_wStart = millis();
  g_wFrames0 = g_framesTotal;
  g_beaconsSent = 0;
  g_wifiAccPps = g_wifiAccN = 0;
  g_wifiAccMax = -127;
  g_ws = W_CAPTURE;
  beep(1800, 80);
}

static void walkFinish() {
  g_walking = false;
  g_point++;
  WalkRes &r = g_res;
  memset(&r, 0, sizeof(r));
  r.best = r.second = r.coord = -127;
  r.frames = g_framesTotal - g_wFrames0;
  r.wifiPps = g_wifiAccN ? g_wifiAccPps / g_wifiAccN : 0;
  r.wifiMax = g_wifiAccMax;
  r.wifiCh = g_wifiMonCh;
  char buf[24];
  std::vector<std::pair<int, int>> rt;  // (mediana, idx)
  for (int i = 0; i < g_nh; i++) {
    Heard &h = g_h[i];
    if (!h.wn) continue;
    r.heardN++;
    int m = medianOf(h.w, h.wn);
    if (h.a == 0x0000) r.coord = m;
    if (!isRouterish(h)) continue;
    r.routersHeard++;
    if (m >= -80) r.routersOk++;
    if (m >= -70) r.routersGood++;
    rt.push_back({m, i});
  }
  std::sort(rt.begin(), rt.end(), [](const std::pair<int, int> &a, const std::pair<int, int> &b) { return a.first > b.first; });
  if (rt.size() > 0) { r.best = rt[0].first; strcpy(r.bestLab, heardLabel(g_h[rt[0].second], buf)); }
  if (rt.size() > 1) { r.second = rt[1].first; strcpy(r.secondLab, heardLabel(g_h[rt[1].second], buf)); }
  r.topN = std::min<int>(6, rt.size());
  for (int k = 0; k < r.topN; k++) { r.topIdx[k] = rt[k].second; r.topMed[k] = rt[k].first; }

  // nota: 60% qualidade do melhor link, 40% redundancia (routers >= -80)
  int linkPart = constrain((r.best + 95) * 60 / 45, 0, 60);
  int redPart = std::min(r.routersOk, 4) * 10;
  r.score = linkPart + redPart;

  if (g_sdOk) {
    String s = String(g_session) + "," + g_point + "," + g_loc + "," + millis() + "," +
               r.score + "," + r.routersHeard + "," + r.routersOk + "," + r.routersGood + "," +
               r.best + "," + r.bestLab + "," + r.second + "," + r.secondLab + "," +
               r.coord + "," + r.frames + "," + r.wifiCh + "," + r.wifiPps + "," + r.wifiMax;
    appendLine("/zigbee/walk_summary.csv",
               "session,point,location,ms,score,routers_heard,routers_ok,routers_good,"
               "best_rssi,best,second_rssi,second,coord_rssi,frames,wifi_ch,wifi_pps,wifi_max_rssi",
               s);
    for (int i = 0; i < g_nh; i++) {
      Heard &h = g_h[i];
      if (!h.wn) continue;
      int8_t mx = -127;
      for (int k = 0; k < h.wn; k++) mx = std::max(mx, h.w[k]);
      String d = String(g_session) + "," + g_point + "," + g_loc + "," + String(h.a, HEX) + "," +
                 heardLabel(h, buf) + "," + heardType(h) + "," + medianOf(h.w, h.wn) + "," +
                 mx + "," + h.wn;
      appendLine("/zigbee/walk_detail.csv",
                 "session,point,location,nwk,label,type,median,max,count", d);
    }
  }
  g_ws = W_RESULT;
  if (r.score >= 50) { beep(2400, 80); delay(90); beep(3000, 120); }
  else { beep(700, 300); }
}

static const char *scoreText(int s) {
  if (s >= 75) return "OTIMO";
  if (s >= 50) return "OK";
  if (s >= 30) return "FRACO";
  return "RUIM";
}
static uint16_t scoreColor(int s) {
  if (s >= 75) return TFT_GREEN;
  if (s >= 50) return TFT_YELLOW;
  if (s >= 30) return TFT_ORANGE;
  return TFT_RED;
}

static void drawWalk() {
  drawHeader("WALK");
  if (g_ws == W_INPUT) {
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 18);
    canvas.printf("Sessao %lu  ponto %lu", (unsigned long)g_session, (unsigned long)g_point + 1);
    canvas.setCursor(3, 34);
    canvas.setTextColor(TFT_WHITE);
    canvas.print("Nome do local:");
    canvas.drawRect(3, 46, 234, 16, TFT_CYAN);
    canvas.setCursor(7, 50);
    canvas.print(g_loc);
    if ((millis() / 500) % 2) canvas.print("_");
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 72);
    canvas.print("Fique parado no ponto, segure o\nCardputer na altura onde o router\nficaria (tomada/interruptor).");
    drawFooter("ENTER mede 30s   TAB tela");
  } else if (g_ws == W_CAPTURE) {
    uint32_t el = millis() - g_wStart;
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 18);
    canvas.printf("Medindo: %s", g_loc.c_str());
    int left = (WALK_MS - std::min(el, WALK_MS)) / 1000;
    canvas.setTextSize(3);
    canvas.setTextColor(TFT_CYAN);
    canvas.setCursor(90, 36);
    canvas.printf("%2d", left);
    canvas.setTextSize(1);
    canvas.drawRect(10, 70, 220, 8, TFT_DARKGREY);
    canvas.fillRect(11, 71, 218 * std::min(el, WALK_MS) / WALK_MS, 6, TFT_CYAN);
    int rh = 0, n = 0;
    for (int i = 0; i < g_nh; i++) if (g_h[i].wn) { n++; if (isRouterish(g_h[i])) rh++; }
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 86);
    canvas.printf("dispositivos: %d  routers: %d\nbeacons enviados: %d\nWi-Fi ch%d: %lu pac/s, max %d dBm", n, rh, g_beaconsSent,
                  g_wifiMonCh, (unsigned long)g_wifiPps, g_wifiMaxRssi);
    drawFooter("nao se mexa...   DEL cancela");
  } else {
    WalkRes &r = g_res;
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 16);
    canvas.print(g_loc);
    canvas.setTextSize(2);
    canvas.setTextColor(scoreColor(r.score));
    canvas.setCursor(3, 27);
    canvas.printf("%d %s", r.score, scoreText(r.score));
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(130, 27);
    canvas.printf("routers %d", r.routersHeard);
    canvas.setCursor(130, 36);
    canvas.printf(">=-80: %d >=-70: %d", r.routersOk, r.routersGood);
    canvas.setCursor(3, 46);
    canvas.printf("coord: %s", r.coord > -127 ? String(r.coord).c_str() : "nao ouvido");
    canvas.setCursor(130, 46);
    canvas.setTextColor(r.wifiPps > 300 ? TFT_ORANGE : TFT_MAGENTA);
    canvas.printf("WiFi%d %dp/s", r.wifiCh, r.wifiPps);
    int y = 57;
    char buf[24];
    for (int k = 0; k < r.topN && y < 120; k++, y += 10) {
      canvas.setTextColor(rssiColor(r.topMed[k]));
      canvas.setCursor(3, y);
      canvas.printf("%4d", r.topMed[k]);
      canvas.setTextColor(TFT_WHITE);
      canvas.setCursor(32, y);
      canvas.print(heardLabel(g_h[r.topIdx[k]], buf));
    }
    drawFooter(g_sdOk ? "salvo no SD. ENTER proximo ponto" : "SEM SD! ENTER proximo ponto");
  }
}

static void walkTick() {
  if (g_ws != W_CAPTURE) return;
  uint32_t el = millis() - g_wStart;
  // beacon request em 1s, 8s, 15s, 22s: todo router ao alcance responde
  static const uint32_t marks[] = {1000, 8000, 15000, 22000};
  if (g_beaconsSent < 4 && el >= marks[g_beaconsSent]) {
    linkSend("BEACON");
    g_beaconsSent++;
  }
  if (el >= WALK_MS) walkFinish();
}

// --------------------------------------------------------------- survey
static void wifiScan() {
  wifiMonStop();
  memset(g_wifiCnt, 0, sizeof(g_wifiCnt));
  for (int i = 0; i < 15; i++) g_wifiBest[i] = -127;
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true, true, 150);  // passivo: nao transmite
  for (int i = 0; i < n; i++) {
    int c = WiFi.channel(i);
    if (c >= 1 && c <= 14) {
      g_wifiCnt[c]++;
      g_wifiBest[c] = std::max(g_wifiBest[c], (int)WiFi.RSSI(i));
    }
  }
  WiFi.scanDelete();
  if (g_transport == T_ENOW) esp_wifi_set_channel(ENOW_CH, WIFI_SECOND_CHAN_NONE);
  else wifiMonStart();
}

// Wi-Fi que encosta no canal Zigbee (20 MHz de largura)
static void wifiOverlap(int zch, int &cnt, int &best) {
  int fz = 2405 + 5 * (zch - 11);
  cnt = 0;
  best = -127;
  for (int c = 1; c <= 13; c++) {
    int fw = 2412 + 5 * (c - 1);
    if (abs(fz - fw) <= 12) {
      cnt += g_wifiCnt[c];
      best = std::max(best, g_wifiBest[c]);
    }
  }
}

static void runSurvey() {
  g_surveyBusy = true;
  for (int c = 0; c < 27; c++) g_ed[c] = g_edAvg[c] = -128;
  linkSend("SURVEY");
  uint32_t t0 = millis();
  while (g_surveyBusy && millis() - t0 < 8000) {
    pollLink();
    delay(5);
  }
  g_surveyBusy = false;
  setStatus("varrendo Wi-Fi...", 4000);
  canvas.fillRect(0, 124, 240, 11, 0x18E3);
  canvas.setTextColor(TFT_YELLOW);
  canvas.setCursor(3, 126);
  canvas.print("varrendo Wi-Fi (passivo)...");
  canvas.pushSprite(0, 0);
  wifiScan();
  g_surveyHave = true;
  setStatus("survey pronto", 2000);
  if (g_sdOk) {
    for (int ch = 11; ch <= 26; ch++) {
      int wc, wb;
      wifiOverlap(ch, wc, wb);
      appendLine("/zigbee/survey.csv", "session,ms,zb_ch,ed_avg,ed_max,wifi_aps,wifi_best",
                 String(g_session) + "," + millis() + "," + ch + "," + g_edAvg[ch] + "," +
                     g_ed[ch] + "," + wc + "," + wb);
    }
  }
}

static void drawSurvey() {
  drawHeader("SURVEY");
  if (!g_surveyHave) {
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 30);
    canvas.print("ENTER: mede energia nos canais\nZigbee 11-26 (C6) e depois as\nredes Wi-Fi por canal (S3).\n\nLeva ~6 s. O Cardputer fica\nparado durante a medicao.");
    drawFooter("ENTER medir   TAB tela");
    return;
  }
  // barras: -100 dBm (vazio) .. -40 dBm (cheio)
  int x0 = 6, bw = 13, base = 100, hmax = 78;
  for (int ch = 11; ch <= 26; ch++) {
    int x = x0 + (ch - 11) * (bw + 1);
    int v = g_ed[ch];
    int h = v <= -100 ? 0 : std::min(hmax, (v + 100) * hmax / 60);
    uint16_t col = v >= -70 ? TFT_RED : v >= -80 ? TFT_ORANGE : v >= -88 ? TFT_YELLOW : TFT_GREEN;
    canvas.fillRect(x, base - h, bw, h, col);
    int wc, wb;
    wifiOverlap(ch, wc, wb);
    if (wc) {
      canvas.setTextColor(TFT_MAGENTA);
      canvas.setCursor(x + 3, 15);
      canvas.print(wc > 9 ? 9 : wc);
    }
    canvas.setTextColor(ch == g_channel ? TFT_CYAN : TFT_DARKGREY);
    canvas.setCursor(x + 1, base + 3);
    canvas.printf("%d", ch % 100);
  }
  canvas.drawRect(x0 + (g_channel - 11) * (bw + 1) - 1, 24, bw + 2, base - 22, TFT_CYAN);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 113);
  canvas.printf("ch%d: max %d dBm  WiFi perto: ", g_channel, g_ed[g_channel]);
  int wc, wb;
  wifiOverlap(g_channel, wc, wb);
  canvas.printf("%d", wc);
  drawFooter("roxo = APs Wi-Fi  ENTER refaz");
}

// ---------------------------------------------------------------- input
static void toggleRaw() {
  if (!g_sdOk) { setStatus("sem SD"); return; }
  g_rawLog = !g_rawLog;
  if (g_rawLog) {
    char p[40];
    snprintf(p, sizeof(p), "/zigbee/raw_%lu.csv", (unsigned long)g_session);
    g_rawFile = SD.open(p, FILE_APPEND);
    setStatus(String("gravando ") + p);
  } else {
    if (g_rawFile) g_rawFile.close();
    setStatus("log bruto parado");
  }
}

static void handleKeys() {
  if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed()) return;
  Keyboard_Class::KeysState ks = M5Cardputer.Keyboard.keysState();
  if (ks.tab) {
    if (g_ws == W_CAPTURE) return;
    g_scr = (Screen)((g_scr + 1) % SCR_N);
    beep(1500, 20);
    return;
  }
  if (g_scr == SCR_WALK) {
    if (g_ws == W_INPUT) {
      for (char c : ks.word) if (g_loc.length() < 30 && c != ',') g_loc += c;
      if (ks.del && g_loc.length()) g_loc.remove(g_loc.length() - 1);
      if (ks.enter && g_loc.length()) walkStart();
    } else if (g_ws == W_CAPTURE) {
      if (ks.del) { g_walking = false; g_ws = W_INPUT; setStatus("cancelado"); }
    } else if (g_ws == W_RESULT) {
      if (ks.enter) { g_loc = ""; g_ws = W_INPUT; }
    }
    return;
  }
  if (g_scr == SCR_SURVEY) {
    if (ks.enter && !g_surveyBusy) runSurvey();
    return;
  }
  for (char c : ks.word) {
    if (c == 'b') { linkSend("BEACON"); setStatus("beacon request enviado"); }
    else if (c == 'l') toggleRaw();
    else if (c == 'r') { g_nh = 0; setStatus("lista zerada"); }
  }
}

// ---------------------------------------------------------- setup/loop
void setup() {
  bd_init();
  g_skipSd = bd_crashes >= 2 && (bd_prevStage == 3 || bd_prevStage == 4);
  g_skipWifi = bd_crashes >= 2 && bd_prevStage == 6;
  bd_mark(1, "M5Cardputer.begin");
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  bd_mark(2, "canvas");
  fixRotation();
  M5Cardputer.Speaker.setVolume(90);
  canvas.setColorDepth(16);
  canvas.createSprite(240, 135);
  canvas.setTextSize(1);

  bd_mark(3, "SD");
  if (!g_skipSd) {
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    g_sdOk = SD.begin(SD_CS, SPI, 25000000);
  }
  bd_mark(4, "config/registro no SD");
  if (g_sdOk) {
    SD.mkdir("/zigbee");
    loadConfig();
    loadRegistry();
    loadSession();
  }
  if (g_rotation >= 0 && g_rotation <= 3) fixRotation(g_rotation);  // rotation= no config.txt
  for (int c = 0; c < 27; c++) g_ed[c] = g_edAvg[c] = -128;
  bd_mark(5, "procurando C6");
  findProbe();
  bd_mark(6, "monitor Wi-Fi");
  if (!g_skipWifi) wifiMonStart();
  bd_mark(100, "setup ok");
}

void loop() {
  M5Cardputer.update();
  pollLink();
  handleKeys();
  walkTick();
  wifiMonTick();

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 120) {
    lastDraw = millis();
    canvas.fillSprite(TFT_BLACK);
    canvas.setTextSize(1);
    if (g_scr == SCR_LIVE) drawLive();
    else if (g_scr == SCR_WALK) drawWalk();
    else drawSurvey();
    canvas.pushSprite(0, 0);
  }
  if (g_rawLog && g_rawFile) {
    static uint32_t lastFlush = 0;
    if (millis() - lastFlush > 2000) { g_rawFile.flush(); lastFlush = millis(); }
  }
}
