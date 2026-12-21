// TH Zigbee Field — Cardputer ADV + sonda ZigProbe (Seeed XIAO ESP32-C6)
//
// Menu em lista (v0.7): ; . escolhem, ENTER ou / abre, ` (ESC), DEL ou TAB voltam.
// Telas:
//   LIVE   quem o Cardputer esta ouvindo agora, ordenado por RSSI
//   WALK   escolhe o ponto (points.txt) ou digita um nome, ENTER mede 30 s:
//          nota, interferencia e quem gera o trafego (mmWave marcados)
//   PONTOS antes (baseline) x depois por ponto; b troca a fase
//   SURVEY energia por canal Zigbee (C6) + redes Wi-Fi por canal (S3)
//   LINK   estado do link com o C6 (cabo/ESP-NOW) e teste A/B cabo x ESP-NOW
//   ROUTER C6 com o ZigRouter (cabo): estado na rede e vizinhos com LQI;
//          ENTER grava um retrato em router_nbr.csv (ponto = o escolhido em PONTOS)
//   SIST   atualizacao pelo GitHub (Wi-Fi), gravar o C6 pelo cabo, trocar app
//
// Teclas na LIVE: b = beacon request, l = liga/desliga log bruto no SD,
//                 r = zera a lista, w = liga/desliga o monitor Wi-Fi
//
// Arquivos no SD (/zigbee):
//   devices.csv        mapa ieee/nwk -> nome (gerado do Zigbee2MQTT)
//   config.txt         pan=238b (channel= opcional: sem ele o canal e detectado)
//   points.txt         pontos fixos do walk, um por linha
//   phase.txt          fase atual: baseline ou depois
//   walk_summary.csv   uma linha por ponto medido
//   walk_detail.csv    cada dispositivo ouvido em cada ponto
//   raw_<sessao>.csv   log bruto (opcional)
//   ab_test.csv        resultado do teste A/B
//   notes.csv          notas digitadas depois de cada ponto
//   router_nbr.csv     retratos dos vizinhos do ZigRouter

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
#include "espflash.h"
#include "ghupdate.h"

#define APP_VER "0.9.9"

// ---------------------------------------------------------------- config
static uint8_t  g_channel = 25;
static uint16_t g_pan = 0x238b;
static bool     g_chAuto = true;     // sem channel= no config.txt: SCAN no boot
static bool     g_panSet = false;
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
// ESP-NOW: o encontro e no canal Wi-Fi 1; depois os dois vao para o canal que
// o monitor Wi-Fi mede (13 para Zigbee 25), assim o Cardputer continua medindo
// o Wi-Fi no modo sem fio. Pacotes "ZF2": 'L' seq16 linhas do C6, 'C' seq8
// comando (reenviado ate chegar o 'A' seq8 de confirmacao).
static const uint8_t ENOW_MAGIC[3] = {'Z', 'F', '2'};
static const uint8_t ENOW_BCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static const int ENOW_MEET_CH = 1;
static StreamBufferHandle_t g_enowRx = nullptr;
// v0.9.1: resposta da sonda na gravacao do slot do router pelo ESP-NOW
static volatile uint8_t g_fwAckOp = 0, g_fwAckSt = 0;
static volatile uint32_t g_fwAckOff = 0, g_fwAckN = 0;
static bool g_enowOn = false;
static int g_enowCh = ENOW_MEET_CH;
static volatile uint32_t g_enowPk = 0;      // pacotes 'L' do C6
static volatile uint32_t g_enowAny = 0;     // qualquer pacote ESP-NOW
static volatile uint32_t g_enowLost = 0;    // buracos na sequencia do C6
static volatile uint32_t g_enowOvf = 0;     // buffer cheio no Cardputer
static volatile uint16_t g_enowLastSeq = 0;
static volatile bool g_enowSeqReset = true;
static volatile int g_ackSeq = -1;
static uint8_t g_c6mac[6];
static volatile bool g_c6macOk = false;
static volatile uint32_t g_c6macRx = 0;      // ultimo pacote da sonda travada (ms)
static volatile uint32_t g_c6Switch = 0;     // trocou de sonda (avisa na tela)
static volatile int g_ackBusy = -1;          // 'Y': sonda ocupada por outro controlador
static uint32_t g_lastHb = 0;
static String g_probeVer = "?";
static String g_c6App = "?";                // resposta do comando APP (sonda/router)

// ZigRouter (v0.6): linha Z (estado, 1 s) e V (vizinhos, 10 s)
struct RtNbr { uint16_t sa; uint64_t ieee; char type, rel; uint8_t lqi; int8_t rssi; uint8_t cost, age; uint32_t seen; };
static std::vector<RtNbr> g_rtNbr;
static bool g_isRouter = false;
static String g_rtState = "-", g_rtAnt = "?";
static int g_rtCh = 0, g_rtTx = 0, g_rtNv = 0, g_rtRouters = 0, g_rtKids = 0, g_rtBest = 0, g_rtTemp = 0;
static uint16_t g_rtPan = 0xffff, g_rtShort = 0xffff;
static uint32_t g_rtUp = 0, g_rtNlme = 0, g_rtLeaves = 0, g_rtLastZ = 0, g_rtSnap = 0;
// v0.8: ping ao coordenador, proximo salto, nota de candidato
static int g_rtPingN = 0, g_rtPingOk = -1, g_rtPingMs = 0, g_rtCost = 0, g_rtCoordLqi = 0, g_rtScore = -1;
static uint16_t g_rtNextHop = 0xffff;
static int g_c6Wch = 0;                     // canal Wi-Fi que o C6 diz estar usando
static String g_nState = "?";
static uint32_t g_nTx = 0, g_nTxErr = 0;
static int g_nWinInt = -1, g_nWinLen = -1;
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
  uint32_t wTx, wTxB;  // walk: quadros/bytes transmitidos por ele (MAC src)
  uint32_t wOrg;       // walk: quadros de dados originados por ele (NWK src)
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
static bool isMmw(const Heard &h) {
  return h.reg >= 0 && strstr(g_reg[h.reg].label, "mmW") != nullptr;
}
static bool isRouterish(const Heard &h) {
  char t = heardType(h);
  return t == 'R' || t == 'C';
}

static bool g_walking = false;
static bool g_ckSeen = false;   // ja veio linha com checksum: dai em diante e obrigatorio

static void addSample(uint16_t a, int rssi, int lqi, int n = 1) {
  if (a == 0xffff || a == 0xfffe) return;
  Heard *h = heard(a);
  if (!h) return;
  h->r[h->ri] = rssi;
  h->ri = (h->ri + 1) % RS;
  if (h->rn < RS) h->rn++;
  h->lqi = lqi;
  h->last = millis();
  h->cnt += n;
  if (g_walking && h->wn < WS) h->w[h->wn++] = rssi;
}
// airtime durante o walk
static void addTx(uint16_t a, int frames, int bytes) {
  if (!g_walking || a == 0xffff || a == 0xfffe) return;
  Heard *h = heard(a);
  if (h) { h->wTx += frames; h->wTxB += bytes; }
}
static void addOrg(uint16_t a, int frames) {
  if (!g_walking || a == 0xffff || a == 0xfffe) return;
  Heard *h = heard(a);
  if (h) h->wOrg += frames;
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
static volatile uint32_t g_wOwn = 0;        // pacotes do proprio C6 (ignorados)
static bool     g_monUserOff = false;       // tecla w
static bool     g_monDisabled = false;      // conflito com o ESP-NOW detectado
static int      g_monConflicts = 0;
static uint32_t g_monStartT = 0;

static void IRAM_ATTR wifiSniffCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  // o ESP-NOW do C6 esta no mesmo canal: nao conta como interferencia
  if (g_c6macOk && p->rx_ctrl.sig_len >= 16 && memcmp(p->payload + 10, g_c6mac, 6) == 0) {
    g_wOwn++;
    return;
  }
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
  if (g_skipWifi || g_monUserOff || g_monDisabled || g_wifiMonOn) return;
  int target = wifiChForZigbee(g_channel);
  // no modo sem fio o S3 so mede se o ESP-NOW ja estiver no canal monitorado
  if (g_transport == T_ENOW && g_enowCh != target) return;
  g_wifiMonCh = target;
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(wifiSniffCb);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(g_wifiMonCh, WIFI_SECOND_CHAN_NONE);
  g_wifiMonOn = true;
  g_monStartT = millis();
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
    if (l.startsWith("#")) continue;
    if (l.startsWith("channel=")) {
      int c = l.substring(8).toInt();
      if (c >= 11 && c <= 26) { g_channel = c; g_chAuto = false; }
    } else if (l.startsWith("pan=")) { g_pan = strtoul(l.substring(4).c_str(), nullptr, 16); g_panSet = true; }
    else if (l.startsWith("rotation=")) g_rotation = l.substring(9).toInt();
    else if (l.startsWith("tls_insecure=")) ghupdate::insecure = l.substring(13).toInt() == 1;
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
  File t = SD.open("/zigbee/last_session.txt");
  if (t) { uint32_t v = t.readStringUntil('\n').toInt(); if (v > mx) mx = v; t.close(); }
  g_session = mx + 1;
  t = SD.open("/zigbee/last_session.txt", FILE_WRITE);
  if (t) { t.println(g_session); t.close(); }
}

// pontos fixos do walk
static std::vector<String> g_points;
static void loadPoints() {
  File f = SD.open("/zigbee/points.txt");
  if (!f) return;
  while (f.available() && g_points.size() < 80) {
    String l = f.readStringUntil('\n');
    l.trim();
    l.replace(",", " ");
    if (!l.length() || l.startsWith("#")) continue;
    if (l.length() > 30) l = l.substring(0, 30);
    g_points.push_back(l);
  }
  f.close();
}

// fase das medicoes: baseline (antes) ou depois; fica gravada no SD
static bool g_baseline = true;
static void loadPhase() {
  File f = SD.open("/zigbee/phase.txt");
  if (!f) return;
  String l = f.readStringUntil('\n');
  l.trim();
  g_baseline = l != "depois";
  f.close();
}
static void savePhase() {
  File f = SD.open("/zigbee/phase.txt", FILE_WRITE);
  if (f) { f.println(g_baseline ? "baseline" : "depois"); f.close(); }
}

// arquivo com cabecalho de versao antiga: renomeia para <nome>_old<n>.csv
static std::vector<String> g_hdrChecked;
// Cabecalho que so ganhou colunas no fim (v0.9: quality,quality_why): copia o
// arquivo com campos vazios, para os pontos ja medidos continuarem na PONTOS.
// Escreve num .tmp e so troca no fim.
static bool upgradeHeader(const char *path, const String &old, const char *header) {
  size_t lo = old.length();
  if (!lo || strncmp(header, old.c_str(), lo) != 0 || header[lo] != ',') return false;
  int extra = 0;
  for (const char *c = header + lo; *c; c++) extra += *c == ',';
  String base = String(path).substring(0, strlen(path) - 4);
  String tmp = base + ".tmp", bak = base + ".bak";
  File in = SD.open(path);
  if (!in) return false;
  SD.remove(tmp);
  File out = SD.open(tmp, FILE_WRITE);
  if (!out) { in.close(); return false; }
  in.readStringUntil('\n');
  out.println(header);
  String pad = String(",,,,,,,,").substring(0, extra);
  bool ok = true;
  while (in.available()) {
    String l = in.readStringUntil('\n');
    l.trim();
    if (!l.length()) continue;
    if (!out.println(l + pad)) { ok = false; break; }
  }
  in.close();
  out.close();
  if (!ok) { SD.remove(tmp); return false; }
  SD.remove(bak);
  if (!SD.rename(path, bak)) { SD.remove(tmp); return false; }
  if (!SD.rename(tmp, path)) { SD.rename(bak, path); return false; }
  SD.remove(bak);
  return true;
}

static void checkHeader(const char *path, const char *header) {
  for (auto &c : g_hdrChecked) if (c == path) return;
  g_hdrChecked.push_back(path);
  File f = SD.open(path);
  if (!f) return;
  String h = f.readStringUntil('\n');
  f.close();
  h.trim();
  if (h == header) return;
  if (upgradeHeader(path, h, header)) return;
  String base = String(path).substring(0, strlen(path) - 4);
  for (int i = 1; i < 100; i++) {
    String np = base + "_old" + i + ".csv";
    if (!SD.exists(np)) { SD.rename(path, np); return; }
  }
}

static void appendLine(const char *path, const char *header, const String &line) {
  if (header) checkHeader(path, header);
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
  if (len < 5 || memcmp(data, ENOW_MAGIC, 3) != 0) return;
  // v0.9.6: fica com uma sonda (MAC). Outra so entra se a nossa sumiu ha 20 s.
  if (g_c6macOk && memcmp(info->src_addr, g_c6mac, 6)) {
    if (data[3] != 'L' || millis() - g_c6macRx < 20000) return;
    memcpy(g_c6mac, info->src_addr, 6);
    g_enowSeqReset = true;
    g_c6Switch++;
  }
  if (g_c6macOk) g_c6macRx = millis();
  if (data[3] == 'A') { if (g_c6macOk) g_ackSeq = data[4]; return; }
  if (data[3] == 'Y') { if (g_c6macOk) g_ackBusy = data[4]; return; }
  if (data[3] == 'F') {
    if (len >= 11 && data[4] == 'a') {
      g_fwAckOp = data[5];
      g_fwAckSt = data[6];
      g_fwAckOff = data[7] | (data[8] << 8) | (data[9] << 16) | ((uint32_t)data[10] << 24);
      g_fwAckN++;
    }
    return;
  }
  if (data[3] != 'L' || len < 7) return;
  if (!g_c6macOk) { memcpy(g_c6mac, info->src_addr, 6); g_c6macOk = true; g_c6macRx = millis(); }
  uint16_t seq = data[4] | (data[5] << 8);
  if (g_enowSeqReset) g_enowSeqReset = false;
  else {
    uint16_t gap = seq - g_enowLastSeq;
    if (gap >= 1 && gap < 500) g_enowLost += gap - 1;   // gap enorme = C6 reiniciou
  }
  g_enowLastSeq = seq;
  g_enowPk++;
  if (g_enowRx && xStreamBufferSend(g_enowRx, data + 6, len - 6, 0) < (size_t)(len - 6)) g_enowOvf++;
}

static void enowSetCh(int ch) {
  g_enowCh = ch;
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
}

static bool enowStart(int ch) {
  if (!g_enowRx) g_enowRx = xStreamBufferCreate(8192, 1);
  if (!g_enowOn) {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    if (esp_now_init() != ESP_OK) return false;
    esp_now_register_recv_cb(enowRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, ENOW_BCAST, 6);
    peer.channel = 0;   // 0 = canal atual
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    g_enowOn = true;
  }
  enowSetCh(ch);
  return true;
}

static void enowStop() {
  if (!g_enowOn) return;
  esp_now_unregister_recv_cb();
  esp_now_deinit();
  g_enowOn = false;
}

// ---- comandos por ESP-NOW: um por vez, reenviado a cada 70 ms ate o 'A'
static std::vector<String> g_cmdQ;
static String g_cmdCur;
static bool g_cmdBusy = false;
static uint8_t g_cmdSeq = 0;
static uint32_t g_cmdT0 = 0, g_cmdTx = 0;
static uint32_t g_cmdOk = 0, g_cmdFail = 0, g_cmdRtt = 0;
static bool g_wchDone = false;

// "*XX" no fim: XOR dos caracteres, igual ao que o C6 manda
static String withCk(const char *cmd) {
  uint8_t ck = 0;
  for (const char *c = cmd; *c; c++) ck ^= (uint8_t)*c;
  char t[4];
  snprintf(t, sizeof(t), "*%02X", ck);
  return String(cmd) + t;
}

static void enowSendCur() {
  uint8_t b[64];
  memcpy(b, ENOW_MAGIC, 3);
  b[3] = 'C';
  b[4] = g_cmdSeq;
  String c = withCk(g_cmdCur.c_str());
  size_t n = std::min<size_t>(c.length(), sizeof(b) - 5);
  memcpy(b + 5, c.c_str(), n);
  esp_now_send(ENOW_BCAST, b, 5 + n);
}

static void onCmdDone(bool ok) {
  if (g_cmdCur.startsWith("WCH")) g_wchDone = true;
  if (g_ackBusy == g_cmdSeq) setStatus("sonda ocupada por outro controlador", 4000);
  else if (!ok && g_cmdCur != "KA") setStatus("C6 nao confirmou: " + g_cmdCur);
}

static void enowCmdTick() {
  if (!g_enowOn) return;
  uint32_t now = millis();
  if (g_cmdBusy) {
    if (g_ackBusy == g_cmdSeq) {   // outro controlador e o dono: desiste ja
      g_cmdBusy = false;
      g_cmdFail++;
      onCmdDone(false);
    } else if (g_ackSeq == g_cmdSeq) {
      g_cmdBusy = false;
      g_cmdOk++;
      g_cmdRtt = now - g_cmdT0;
      onCmdDone(true);
    } else if (now - g_cmdT0 > 4000) {
      g_cmdBusy = false;
      g_cmdFail++;
      onCmdDone(false);
    } else if (now - g_cmdTx >= 70) {
      enowSendCur();
      g_cmdTx = now;
    }
  }
  if (!g_cmdBusy && !g_cmdQ.empty()) {
    g_cmdCur = g_cmdQ.front();
    g_cmdQ.erase(g_cmdQ.begin());
    g_cmdSeq++;
    g_ackBusy = -1;
    enowSendCur();
    g_cmdT0 = g_cmdTx = now;
    g_cmdBusy = true;
  }
}

static void linkSend(const char *cmd) {
  if (g_transport == T_NONE) return;
  if (g_transport == T_ENOW) {
    bool ka = !strcmp(cmd, "KA");
    if (ka && (g_cmdBusy || !g_cmdQ.empty())) return;   // qualquer comando ja serve de keepalive
    if (g_cmdQ.size() < 8) g_cmdQ.push_back(cmd);
    enowCmdTick();
    return;
  }
  Link.print(withCk(cmd));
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
        if (buf.startsWith("H,") || buf.startsWith("OK,") || buf.startsWith("Z,")) {
          if (buf.startsWith("Z,")) g_isRouter = true;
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

static bool g_noProbe = false;
static void findProbe() {
  // header traseiro (G13/G15) nas duas orientacoes, depois Grove (G1/G2)
  const int pairs[][2] = {{15, 13}, {13, 15}, {1, 2}, {2, 1}};
  const int target = wifiChForZigbee(g_channel);
  bool enow = enowStart(ENOW_MEET_CH);
  int k = 0;
  g_ckSeen = false;   // outra sonda pode ser antiga (sem checksum)
  for (int round = 0; !g_linkOk; round++) {
    for (auto &p : pairs) {
      // o C6 pode ter ficado no canal de trabalho (Cardputer reiniciou): alterna
      if (enow) enowSetCh((k++ % 2) ? target : ENOW_MEET_CH);
      canvas.fillSprite(TFT_BLACK);
      canvas.setTextColor(TFT_CYAN);
      canvas.setCursor(4, 4);
      canvas.printf("TH ZIGBEE FIELD %s\n\n", APP_VER);
      canvas.setTextColor(TFT_WHITE);
      canvas.printf(" Procurando ZigProbe (C6)...\n\n");
      canvas.printf(" cabo: RX=G%d TX=G%d\n", p[0], p[1]);
      canvas.printf(" ESP-NOW: %s (canal %d)\n", enow ? "ouvindo" : "ERRO", g_enowCh);
      canvas.printf("   pacotes: %lu  do C6: %lu\n\n", (unsigned long)g_enowAny, (unsigned long)g_enowPk);
      canvas.setTextColor(TFT_DARKGREY);
      canvas.printf(" C6 D6(TX) -> RX do Cardputer\n C6 D7(RX) <- TX do Cardputer\n GND comum, 3V3 ou 5V\n");
      canvas.printf("\n SD: %s  devices: %d", g_sdOk ? "ok" : "SEM SD", (int)g_reg.size());
      canvas.setTextColor(TFT_YELLOW);
      canvas.printf("\n qualquer tecla: seguir sem C6 (gravar)");
      if (bd_wasCrash()) {
        canvas.setTextColor(TFT_RED);
        canvas.printf("\n boot anterior: %s no estagio %lu", bd_reasonName(bd_reason), (unsigned long)bd_prevStage);
      }
      canvas.pushSprite(0, 0);
      M5Cardputer.update();
      if (M5Cardputer.Keyboard.isPressed()) {   // C6 sem firmware: vai direto para a tela SIST
        Link.end();
        enowStop();
        g_noProbe = true;
        return;
      }
      if (tryLink(p[0], p[1])) {
        g_linkOk = true;
        g_transport = T_UART;
        enowStop();
        break;
      }
      if (enow && enowHeard()) {
        g_linkOk = true;
        g_transport = T_ENOW;
        g_lastHb = millis();
        Link.end();
        break;
      }
    }
  }
  if (!g_chAuto) {
    char cmd[12];
    snprintf(cmd, sizeof(cmd), "CH %d", g_channel);
    linkSend(cmd);
  }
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

static void abOnHeartbeat(uint32_t fps);
static void walkOnHeartbeat(uint32_t fps, uint32_t airUs, int ch, long upS);
static void walkOnEd(int ch, int n, int p50, int mx, int busy);
static void abOnOk(const char *txt);
struct ScanNet { int ch; uint16_t pan; uint64_t ext; int n, rssi; };
static std::vector<ScanNet> g_scanNets;
static bool g_scanBusy = false;
static uint32_t g_airUs = 0;
static int g_edLastP50 = -128, g_edLastBusy = -1;
static uint32_t g_ckBad = 0;

// confere e remove o "*XX" do fim; linha sem checksum so passa enquanto o
// firmware do outro lado nunca mandou checksum (sonda antiga)
static bool checkCk(char *line) {
  char *st = strrchr(line, '*');
  if (!st) return !g_ckSeen;
  if (strlen(st) != 3) return false;
  uint8_t ck = 0;
  for (char *c = line; c < st; c++) ck ^= (uint8_t)*c;
  if (ck != (uint8_t)strtoul(st + 1, nullptr, 16)) return false;
  *st = 0;
  g_ckSeen = true;
  return true;
}

// v0.9.9: linha com canal fora de 11-26 ou RSSI fora de -128..0 esta corrompida;
// durante a medicao, linha de outro canal nao entra no ponto
static bool frameOk(const char *chs, const char *rssis) {
  int ch = atoi(chs), rssi = atoi(rssis);
  if (ch < 11 || ch > 26 || rssi < -128 || rssi > 0) return false;
  return !(g_walking && ch != g_channel);
}

static void handleLine(char *line) {
  if (!checkCk(line)) { g_ckBad++; return; }
  if (g_rawLog && g_rawFile) {
    g_rawFile.print(millis());
    g_rawFile.print(',');
    g_rawFile.println(line);
  }
  char *f[24];
  if (!line[0]) return;
  int n = splitCsv(line, f, 24);
  char t = f[0][0];
  if (t == 'H' && n >= 7) {
    g_probeVer = f[1];
    if (g_isRouter) { g_isRouter = false; g_c6App = "sonda"; g_rtNbr.clear(); }
    g_aps = atoi(f[5]);
    g_fps = atoi(f[6]);
    if (n >= 8) g_c6Wch = atoi(f[7]);
    g_airUs = n >= 9 ? strtoul(f[8], nullptr, 10) : 0;
    g_framesTotal += g_fps;
    g_lastHb = millis();
    abOnHeartbeat(g_fps);
    walkOnHeartbeat(g_fps, g_airUs, atoi(f[2]), n >= 10 ? atol(f[9]) : -1);
  } else if (t == 'N' && n >= 5) {
    g_nState = f[1];
    g_nTx = strtoul(f[2], nullptr, 10);
    g_nTxErr = strtoul(f[3], nullptr, 10);
    if (n >= 8) { g_nWinInt = atoi(f[6]); g_nWinLen = atoi(f[7]); }
  } else if (t == 'R' && n >= 10) {
    // resumo de 1 s por origem (modo ESP-NOW)
    if (!frameOk(f[1], f[5])) return;
    uint16_t src = strtoul(f[2], nullptr, 16);
    uint16_t pan = strtoul(f[3], nullptr, 16);
    int cnt = atoi(f[4]);
    int fl = strtoul(f[8], nullptr, 16);
    if (pan != g_pan && !((fl & 4) && pan == 0xffff)) return;
    addSample(src, atoi(f[5]), atoi(f[7]), cnt > 0 ? cnt : 1);
    if (n >= 11) addTx(src, cnt, atoi(f[10]));
    Heard *h = heard(src);
    if (!h) return;
    if (fl & 1) h->beacon = true;
    uint64_t ieee = strtoull(f[9], nullptr, 16);
    if (ieee && h->reg < 0) {
      int r = regByIeee(ieee);
      if (r >= 0) h->reg = r;
    }
  } else if (t == 'O' && f[0][1] == 0 && n >= 5) {
    // quadros de dados por origem NWK (modo ESP-NOW)
    if (!frameOk(f[1], "0")) return;
    if (strtoul(f[3], nullptr, 16) != g_pan) return;
    addOrg(strtoul(f[2], nullptr, 16), atoi(f[4]));
  } else if (t == 'I' && n >= 8) {
    if (atoi(f[2]) <= 0) return;
    g_edLastP50 = atoi(f[4]);
    g_edLastBusy = atoi(f[7]);
    walkOnEd(atoi(f[1]), atoi(f[2]), g_edLastP50, atoi(f[6]), g_edLastBusy);
  } else if (t == 'P' && n >= 6) {
    ScanNet sn = {atoi(f[1]), (uint16_t)strtoul(f[2], nullptr, 16), strtoull(f[3], nullptr, 16),
                  atoi(f[4]), atoi(f[5])};
    if (g_scanNets.size() < 16) g_scanNets.push_back(sn);
  } else if (t == 'D' && n >= 12) {
    if (!frameOk(f[1], f[2])) return;
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan) return;
    int rssi = atoi(f[2]), lqi = atoi(f[3]);
    uint16_t ms = strtoul(f[5], nullptr, 16);
    uint16_t ns = strtoul(f[7], nullptr, 16);
    uint64_t ieee = strtoull(f[11], nullptr, 16);
    addSample(ms, rssi, lqi);
    if (n >= 13) addTx(ms, 1, atoi(f[12]));
    if (f[10][0] == '0' && f[10][1] == 0) addOrg(ns, 1);   // nft 0 = dados
    if (ieee && ms == ns) {
      Heard *h = heard(ms);
      if (h && h->reg < 0) {
        int r = regByIeee(ieee);
        if (r >= 0) h->reg = r;
      }
    }
  } else if (t == 'C' && n >= 8) {
    if (!frameOk(f[1], f[2])) return;
    if (f[5][0] == 'x') return;
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan && pan != 0xffff) return;
    addSample(strtoul(f[5], nullptr, 16), atoi(f[2]), atoi(f[3]));
    if (n >= 9) addTx(strtoul(f[5], nullptr, 16), 1, atoi(f[8]));
  } else if (t == 'B' && n >= 10) {
    if (!frameOk(f[1], f[2])) return;
    uint16_t pan = strtoul(f[4], nullptr, 16);
    if (pan != g_pan) return;
    uint16_t src = strtoul(f[5], nullptr, 16);
    addSample(src, atoi(f[2]), atoi(f[3]));
    if (n >= 11) addTx(src, 1, atoi(f[10]));
    Heard *h = heard(src);
    if (h) h->beacon = true;
  } else if (t == 'E' && n >= 4) {
    int ch = atoi(f[1]);
    if (ch >= 11 && ch <= 26) {
      g_edAvg[ch] = f[2][0] ? atoi(f[2]) : -128;
      g_ed[ch] = f[3][0] ? atoi(f[3]) : -128;
    }
  } else if (t == 'O' && f[0][1] == 'K' && n >= 2) {
    // OK,APP sonda ... / OK,APP router ...
    if (!strncmp(f[1], "APP ", 4)) g_c6App = String(f[1] + 4);
    abOnOk(f[1]);
  } else if (t == 'Z' && n >= 16) {
    // ZigRouter: Z,ver,estado,ch,pan,short,tx,ant,viz,routers,filhos,melhor,temp_dC,up,nlme,saidas
    g_isRouter = true;
    g_probeVer = String("router ") + f[1];
    if (!g_c6App.startsWith("router")) g_c6App = g_probeVer;
    g_rtState = f[2];
    g_rtCh = atoi(f[3]);
    g_rtPan = strtoul(f[4], nullptr, 16);
    g_rtShort = strtoul(f[5], nullptr, 16);
    g_rtTx = atoi(f[6]);
    g_rtAnt = f[7];
    g_rtNv = atoi(f[8]);
    g_rtRouters = atoi(f[9]);
    g_rtKids = atoi(f[10]);
    g_rtBest = atoi(f[11]);
    g_rtTemp = atoi(f[12]);
    g_rtUp = strtoul(f[13], nullptr, 10);
    g_rtNlme = strtoul(f[14], nullptr, 10);
    g_rtLeaves = strtoul(f[15], nullptr, 10);
    if (n >= 23) {   // ZigRouter v0.8+
      g_rtPingN = atoi(f[16]);
      g_rtPingOk = atoi(f[17]);
      g_rtPingMs = atoi(f[18]);
      g_rtNextHop = strtoul(f[19], nullptr, 16);
      g_rtCost = atoi(f[20]);
      g_rtCoordLqi = atoi(f[21]);
      g_rtScore = atoi(f[22]);
    }
    g_lastHb = g_rtLastZ = millis();
  } else if (t == 'V' && n >= 9) {
    // V,short,ieee,tipo,rel,lqi,rssi,custo,idade
    RtNbr v;
    v.sa = strtoul(f[1], nullptr, 16);
    v.ieee = strtoull(f[2], nullptr, 16);
    v.type = f[3][0];
    v.rel = f[4][0];
    v.lqi = atoi(f[5]);
    v.rssi = atoi(f[6]);
    v.cost = atoi(f[7]);
    v.age = atoi(f[8]);
    v.seen = millis();
    for (auto &x : g_rtNbr) if (x.sa == v.sa) { x = v; return; }
    if (g_rtNbr.size() < 64) g_rtNbr.push_back(v);
  } else if (t == 'S' && n >= 2) {
    if (!strcmp(f[1], "end")) {
      g_surveyBusy = false;
      g_surveyHave = true;
    } else if (!strcmp(f[1], "scan_end")) {
      g_scanBusy = false;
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
  // teste A/B no cabo: o ESP-NOW so e contado (no callback), o texto e descartado
  if (g_enowOn && g_enowRx) {
    uint8_t tmp[256];
    int guard = 16;
    while (guard-- && xStreamBufferReceive(g_enowRx, tmp, sizeof(tmp), 0) > 0) {}
  }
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

enum Screen { SCR_LIVE, SCR_WALK, SCR_PONTOS, SCR_SURVEY, SCR_LINK, SCR_ROUTER, SCR_SIST, SCR_MENU, SCR_N };
static Screen g_scr = SCR_MENU;

// cores da interface
static const uint16_t UI_BAR = 0x10A2;      // fundo das barras
static const uint16_t UI_ACCENT = 0x05FF;   // ciano
static const uint16_t UI_SEL = 0x1A6B;      // fundo do item escolhido

static int g_batt = -1;
static uint32_t g_battT = 0;

static void drawHeader(const char *title) {
  if (!g_battT || millis() - g_battT > 10000) {
    g_battT = millis();
    g_batt = M5.Power.getBatteryLevel();
  }
  canvas.fillRect(0, 0, 240, 13, UI_BAR);
  canvas.drawFastHLine(0, 13, 240, UI_ACCENT);
  canvas.setTextColor(UI_ACCENT);
  canvas.setCursor(4, 3);
  canvas.print(title);
  if (g_rawLog) {
    canvas.setTextColor(TFT_RED);
    canvas.setCursor(110, 3);
    canvas.print("REC");
  }
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(134, 3);
  canvas.printf("ch%d", g_channel);
  // link com o C6: bolinha + texto
  bool alive = millis() - g_lastHb < 2500;
  canvas.fillCircle(164, 6, 3, alive ? TFT_GREEN : TFT_RED);
  canvas.setTextColor(alive ? TFT_WHITE : TFT_DARKGREY);
  canvas.setCursor(170, 3);
  if (!alive) canvas.print("--");
  else if (g_transport == T_ENOW) canvas.printf("EN%d", g_enowCh);
  else canvas.print("cabo");
  canvas.setTextColor(g_sdOk ? TFT_DARKGREY : TFT_RED);
  canvas.setCursor(198, 3);
  canvas.print(g_sdOk ? "SD" : "!SD");
  // bateria
  int bx = 218, by = 3;
  canvas.drawRect(bx, by, 17, 8, TFT_LIGHTGREY);
  canvas.fillRect(bx + 17, by + 2, 2, 4, TFT_LIGHTGREY);
  if (g_batt >= 0) {
    uint16_t bc = g_batt > 40 ? TFT_GREEN : g_batt > 15 ? TFT_YELLOW : TFT_RED;
    canvas.fillRect(bx + 2, by + 2, (13 * std::min(g_batt, 100)) / 100, 4, bc);
  }
}

static void drawFooter(const char *txt) {
  canvas.fillRect(0, 124, 240, 11, UI_BAR);
  canvas.drawFastHLine(0, 123, 240, 0x2945);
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
  drawHeader("AO VIVO");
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
  canvas.printf("%dd %dr %luf/s ar%lu%%", (int)idx.size(), routers, (unsigned long)g_fps,
                (unsigned long)(g_airUs / 10000));
  canvas.setCursor(132, 15);
  if (g_wifiMonOn) {
    canvas.setTextColor(g_wifiPps > 300 ? TFT_ORANGE : TFT_MAGENTA);
    canvas.printf("WiFi%d %lup/s %d", g_wifiMonCh, (unsigned long)g_wifiPps, g_wifiMaxRssi);
  } else {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.print(g_monUserOff ? "WiFi: off (w)" : g_monDisabled ? "WiFi: conflito" : "WiFi mon: off");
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
  drawFooter("b beacon l log r zera w wifi  ` volta");
}

// ---------------------------------------------------------------- walk
// Ponto fixo (points.txt) ou nome digitado. 30 s parado medindo:
//  - nota de cobertura (routers ouvidos, igual a v0.3)
//  - airtime: quem transmite no ar (MAC) e quem gera o trafego (origem NWK);
//    os sensores mmWave (label com "mmW") sao marcados
//  - interferencia: energia no canal (ED pelo C6) + Wi-Fi sobreposto (S3)
enum WalkState { W_INPUT, W_CAPTURE, W_RESULT };
static WalkState g_ws = W_INPUT;
static String g_loc = "";
static int g_sel = 0;
static String g_note = "";
static int g_resPage = 0;
static uint32_t g_wStart = 0, g_wFrames0 = 0;
static int g_beaconsSent = 0, g_edSent = 0;
static uint32_t g_wkFrames = 0, g_wkAir = 0, g_wkH = 0;
static long g_wkLastUp = -1;                    // up_s do ultimo H contado (sonda >= 0.9.9)
static int g_wkEdN = 0, g_wkEdP50Sum = 0, g_wkEdMax = -128, g_wkEdBusySum = 0;
static int g_wkBadCh = 0;                      // heartbeats com o C6 em outro canal
static uint32_t g_wkPk0 = 0, g_wkLost0 = 0;    // ESP-NOW no inicio do ponto

struct WalkRes {
  int score, heardN, routersHeard, routersOk, routersGood;
  int best, second, coord;
  char bestLab[24], secondLab[24];
  int topIdx[6], topMed[6], topN;
  uint32_t frames;
  int wifiPps, wifiMax, wifiCh;
  int secs;
  float fps, airPct, mmwOrgPct, mmwTxPct;
  int edP50, edMax, edBusy;   // -128/-1 = sem leitura
  int interf;                 // 0-100, -1 = sem dado
  uint32_t orgTotal;
  int talkIdx[8], talkN;      // quem mais gera trafego (origem)
  int quality;                // Q_*; invalida = score -1
  char why[32];
};
static WalkRes g_res;

// v0.9.9: conta segundos distintos (up_s da sonda; repetido nao conta) e
// segundo com o C6 em outro canal nao entra em quadros/airtime
static void walkOnHeartbeat(uint32_t fps, uint32_t airUs, int ch, long upS) {
  if (!g_walking) return;
  if (upS >= 0) {
    if (upS == g_wkLastUp) return;
    g_wkLastUp = upS;
  }
  if (ch >= 11 && ch != g_channel) { g_wkBadCh++; return; }
  g_wkFrames += fps;
  g_wkAir += airUs;
  g_wkH++;
}

// Qualidade da captura (v0.9; mesmas regras do core do Dial, zp_walk_quality):
// invalida (sem nota) = link presente em menos de 20 dos 30 s ou C6 fora do
// canal por 3 s ou mais; parcial (nota, marcada) = 20-26 s de link, ESP-NOW
// perdeu mais de 10% ou menos de 3 das 4 leituras de ED. Link caido nao vira
// "ponto morto".
enum { Q_OK = 0, Q_PARCIAL = 1, Q_INVALIDA = 2 };
static int walkQuality(int secs, int badCh, int edN, uint32_t rx, uint32_t lost, char *why, size_t n) {
  uint32_t tot = rx + lost;
  int loss = tot ? (int)(100 * lost / tot) : 0;
  if (badCh >= 3) { snprintf(why, n, "C6 fora do canal %d s", badCh); return Q_INVALIDA; }
  if (secs < 20) { snprintf(why, n, "link %d/30 s", secs); return Q_INVALIDA; }
  if (secs < 27) { snprintf(why, n, "link %d/30 s", secs); return Q_PARCIAL; }
  if (loss > 10) { snprintf(why, n, "ESP-NOW perdeu %d%%", loss); return Q_PARCIAL; }
  if (edN < 3) { snprintf(why, n, "ED %d/4", edN); return Q_PARCIAL; }
  why[0] = 0;
  return Q_OK;
}
static const char *qualityText(int q) { return q == Q_INVALIDA ? "invalida" : q == Q_PARCIAL ? "parcial" : "ok"; }
// leitura de ED so vale no canal medido e com 20+ amostras
static void walkOnEd(int ch, int n, int p50, int mx, int busy) {
  if (!g_walking || ch != g_channel || n < 20) return;
  g_wkEdN++;
  g_wkEdP50Sum += p50;
  g_wkEdMax = std::max(g_wkEdMax, mx);
  g_wkEdBusySum += busy;
}

// Interferencia 0-100 (maior = pior), o pior de dois sinais:
//  ED: mediana da energia no canal Zigbee, -95 dBm = 0 ... -70 dBm = 100
//  Wi-Fi: sinal mais forte no canal sobreposto (-85 = 0 ... -50 = 100),
//         pesado pelo volume (100 pacotes/s ou mais = peso cheio)
static int interfScore(int edP50, int wifiMax, int wifiPps, bool wifiOn) {
  int ed = edP50 > -128 ? constrain((edP50 + 95) * 100 / 25, 0, 100) : -1;
  int wf = -1;
  if (wifiOn) {
    int sig = constrain((wifiMax + 85) * 100 / 35, 0, 100);
    wf = sig * std::min(wifiPps, 100) / 100;
  }
  return std::max(ed, wf);
}
static const char *interfText(int v) {
  if (v < 0) return "?";
  if (v < 25) return "baixa";
  if (v < 50) return "media";
  return "ALTA";
}
static uint16_t interfColor(int v) {
  if (v < 0) return TFT_DARKGREY;
  if (v < 25) return TFT_GREEN;
  if (v < 50) return TFT_YELLOW;
  return TFT_RED;
}

// ---------------------------------------------------- pontos: antes x depois
struct PtRow {
  String loc;
  int bScore = -1, bInterf = -1, bMmw = -1;
  int aScore = -1, aInterf = -1, aMmw = -1;
  bool bPart = false, aPart = false;   // captura parcial
  char bTr = 0, aTr = 0;               // 'c' cabo, 'e' ESP-NOW, 'd' Dial
};
static std::vector<PtRow> g_pt;
static int g_ptSel = 0;

static PtRow *ptFind(const String &loc) {
  for (auto &r : g_pt) if (r.loc.equalsIgnoreCase(loc)) return &r;
  return nullptr;
}

static int colOf(const String &hdr, const char *name) {
  int idx = 0, start = 0;
  while (true) {
    int c = hdr.indexOf(',', start);
    String f = c < 0 ? hdr.substring(start) : hdr.substring(start, c);
    f.trim();
    if (f == name) return idx;
    if (c < 0) return -1;
    start = c + 1;
    idx++;
  }
}

static void loadPontos() {
  g_pt.clear();
  for (auto &p : g_points) { PtRow r; r.loc = p; g_pt.push_back(r); }
  if (!g_sdOk) return;
  File f = SD.open("/zigbee/walk_summary.csv");
  if (!f) return;
  String hdr = f.readStringUntil('\n');
  int cLoc = colOf(hdr, "location"), cPh = colOf(hdr, "phase"), cSc = colOf(hdr, "score");
  int cIn = colOf(hdr, "interf"), cMm = colOf(hdr, "mmw_orig_pct");
  int cQ = colOf(hdr, "quality"), cTr = colOf(hdr, "transport");
  if (cLoc < 0 || cSc < 0) { f.close(); return; }
  char buf[400];
  char *fl[40];
  while (f.available()) {
    int n = f.readBytesUntil('\n', buf, sizeof(buf) - 1);
    buf[n] = 0;
    if (n && buf[n - 1] == '\r') buf[n - 1] = 0;
    int nf = splitCsv(buf, fl, 40);
    if (nf <= cLoc || nf <= cSc) continue;
    String loc = fl[cLoc];
    PtRow *r = ptFind(loc);
    if (!r) { PtRow nr; nr.loc = loc; g_pt.push_back(nr); r = &g_pt.back(); }
    bool base = cPh < 0 || nf <= cPh || strcmp(fl[cPh], "depois") != 0;
    int sc = fl[cSc][0] ? atoi(fl[cSc]) : -1;
    int in = (cIn >= 0 && nf > cIn) ? atoi(fl[cIn]) : -1;
    int mm = (cMm >= 0 && nf > cMm) ? (int)atof(fl[cMm]) : -1;
    const char *q = (cQ >= 0 && nf > cQ) ? fl[cQ] : "";
    if (sc < 0 || !strcmp(q, "invalida")) continue;   // captura invalida nunca substitui medicao
    bool part = !strcmp(q, "parcial");
    char tr = (cTr >= 0 && nf > cTr) ? fl[cTr][0] : 0;
    if (base) { r->bScore = sc; r->bInterf = in; r->bMmw = mm; r->bPart = part; r->bTr = tr; }
    else { r->aScore = sc; r->aInterf = in; r->aMmw = mm; r->aPart = part; r->aTr = tr; }
  }
  f.close();
}

// ---------------------------------------------------------------- entrada
// lista filtrada pelo texto digitado; no fim, "+ novo" com o texto digitado
static void walkChoices(std::vector<String> &out) {
  out.clear();
  String q = g_loc;
  q.toLowerCase();
  bool exact = false;
  for (auto &p : g_points) {
    String l = p;
    l.toLowerCase();
    if (!q.length() || l.indexOf(q) >= 0) out.push_back(p);
    if (l == q) exact = true;
  }
  if (g_loc.length() && !exact) out.push_back("+ " + g_loc);
}

static void walkStart(const String &loc) {
  g_loc = loc;
  for (int i = 0; i < g_nh; i++) { g_h[i].wn = 0; g_h[i].wTx = g_h[i].wTxB = g_h[i].wOrg = 0; }
  g_walking = true;
  g_wStart = millis();
  g_wFrames0 = g_framesTotal;
  g_beaconsSent = g_edSent = 0;
  g_wkFrames = g_wkAir = g_wkH = 0;
  g_wkLastUp = -1;
  g_wkEdN = g_wkEdP50Sum = g_wkEdBusySum = 0;
  g_wkEdMax = -128;
  g_wkBadCh = 0;
  g_wkPk0 = g_enowPk;
  g_wkLost0 = g_enowLost;
  g_wifiAccPps = g_wifiAccN = 0;
  g_wifiAccMax = -127;
  g_note = "";
  g_resPage = 0;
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
  r.secs = g_wkH;
  r.fps = g_wkH ? (float)g_wkFrames / g_wkH : 0;
  r.airPct = g_wkH ? g_wkAir / (g_wkH * 10000.0f) : 0;
  r.edP50 = g_wkEdN ? g_wkEdP50Sum / g_wkEdN : -128;
  r.edMax = g_wkEdN ? g_wkEdMax : -128;
  r.edBusy = g_wkEdN ? g_wkEdBusySum / g_wkEdN : -1;
  r.interf = interfScore(r.edP50, r.wifiMax, r.wifiPps, g_wifiAccN > 0);
  char buf[24];
  std::vector<std::pair<int, int>> rt;  // (mediana, idx)
  std::vector<std::pair<uint32_t, int>> tk;  // (origem, idx)
  uint32_t txTot = 0, txMmw = 0, orgMmw = 0;
  for (int i = 0; i < g_nh; i++) {
    Heard &h = g_h[i];
    txTot += h.wTx;
    r.orgTotal += h.wOrg;
    if (isMmw(h)) { txMmw += h.wTx; orgMmw += h.wOrg; }
    if (h.wOrg) tk.push_back({h.wOrg, i});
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
  r.mmwOrgPct = r.orgTotal ? 100.0f * orgMmw / r.orgTotal : 0;
  r.mmwTxPct = txTot ? 100.0f * txMmw / txTot : 0;
  std::sort(rt.begin(), rt.end(), [](const std::pair<int, int> &a, const std::pair<int, int> &b) { return a.first > b.first; });
  std::sort(tk.begin(), tk.end(), [](const std::pair<uint32_t, int> &a, const std::pair<uint32_t, int> &b) { return a.first > b.first; });
  if (rt.size() > 0) { r.best = rt[0].first; strcpy(r.bestLab, heardLabel(g_h[rt[0].second], buf)); }
  if (rt.size() > 1) { r.second = rt[1].first; strcpy(r.secondLab, heardLabel(g_h[rt[1].second], buf)); }
  r.topN = std::min<int>(6, rt.size());
  for (int k = 0; k < r.topN; k++) { r.topIdx[k] = rt[k].second; r.topMed[k] = rt[k].first; }
  r.talkN = std::min<int>(8, tk.size());
  for (int k = 0; k < r.talkN; k++) r.talkIdx[k] = tk[k].second;

  // nota: 60% qualidade do melhor link, 40% redundancia (routers >= -80)
  int linkPart = constrain((r.best + 95) * 60 / 45, 0, 60);
  int redPart = std::min(r.routersOk, 4) * 10;
  r.score = linkPart + redPart;
  uint32_t rx = 0, lost = 0;
  if (g_transport == T_ENOW) { rx = g_enowPk - g_wkPk0; lost = g_enowLost - g_wkLost0; }
  r.quality = walkQuality(r.secs, g_wkBadCh, g_wkEdN, rx, lost, r.why, sizeof(r.why));
  if (r.quality == Q_INVALIDA) r.score = -1;
  // sem monitor Wi-Fi a interferencia e so a do ED: registra, nao muda a qualidade
  if (g_wifiAccN == 0 && r.quality != Q_INVALIDA) {
    size_t l = strlen(r.why);
    snprintf(r.why + l, sizeof(r.why) - l, "%ssem Wi-Fi", l ? "; " : "");
  }

  if (g_sdOk) {
    String s = String(g_session) + "," + g_point + "," + g_loc + "," + millis() + "," +
               (g_baseline ? "baseline" : "depois") + "," + (g_transport == T_ENOW ? "enow" : "cabo") + "," +
               r.score + "," + r.routersHeard + "," + r.routersOk + "," + r.routersGood + "," +
               r.best + "," + r.bestLab + "," + r.second + "," + r.secondLab + "," +
               r.coord + "," + r.frames + "," + r.secs + "," + String(r.fps, 1) + "," +
               String(r.airPct, 1) + "," + String(r.mmwOrgPct, 1) + "," + String(r.mmwTxPct, 1) + "," +
               r.edP50 + "," + r.edMax + "," + r.edBusy + "," +
               r.wifiCh + "," + r.wifiPps + "," + r.wifiMax + "," + r.interf + "," +
               qualityText(r.quality) + "," + r.why;
    appendLine("/zigbee/walk_summary.csv",
               "session,point,location,ms,phase,transport,score,routers_heard,routers_ok,routers_good,"
               "best_rssi,best,second_rssi,second,coord_rssi,frames,secs,fps,air_pct,mmw_orig_pct,mmw_tx_pct,"
               "ed_p50,ed_max,ed_busy,wifi_ch,wifi_pps,wifi_max_rssi,interf,quality,quality_why",
               s);
    for (int i = 0; i < g_nh; i++) {
      Heard &h = g_h[i];
      if (!h.wn && !h.wOrg && !h.wTx) continue;
      int8_t mx = -127;
      for (int k = 0; k < h.wn; k++) mx = std::max(mx, h.w[k]);
      String d = String(g_session) + "," + g_point + "," + g_loc + "," + String(h.a, HEX) + "," +
                 heardLabel(h, buf) + "," + heardType(h) + "," + (h.wn ? medianOf(h.w, h.wn) : -127) + "," +
                 mx + "," + h.wn + "," + h.wTx + "," + h.wTxB + "," + h.wOrg + "," + (isMmw(h) ? 1 : 0);
      appendLine("/zigbee/walk_detail.csv",
                 "session,point,location,nwk,label,type,median,max,count,tx_frames,tx_bytes,orig_frames,mmw", d);
    }
  }
  loadPontos();
  g_ws = W_RESULT;
  if (r.quality != Q_INVALIDA && r.score >= 50) { beep(2400, 80); delay(90); beep(3000, 120); }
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
  drawHeader(g_baseline ? "WALK base" : "WALK dep.");
  if (g_ws == W_INPUT) {
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 15);
    canvas.printf("Sessao %lu ponto %lu  fase: %s", (unsigned long)g_session, (unsigned long)g_point + 1,
                  g_baseline ? "BASELINE" : "DEPOIS");
    canvas.drawRect(3, 25, 234, 13, TFT_CYAN);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(6, 28);
    canvas.print(g_loc);
    if ((millis() / 500) % 2) canvas.print("_");
    std::vector<String> ch;
    walkChoices(ch);
    if (g_sel >= (int)ch.size()) g_sel = std::max(0, (int)ch.size() - 1);
    int first = std::max(0, std::min(g_sel - 3, (int)ch.size() - 8));
    int y = 41;
    for (int k = first; k < (int)ch.size() && y < 120; k++, y += 10) {
      bool sel = k == g_sel;
      if (sel) canvas.fillRect(0, y - 1, 240, 10, 0x2124);
      canvas.setTextColor(sel ? TFT_CYAN : TFT_LIGHTGREY);
      canvas.setCursor(4, y);
      canvas.print(ch[k]);
      PtRow *r = ptFind(ch[k]);
      if (r) {
        int sc = g_baseline ? r->bScore : (r->aScore >= 0 ? r->aScore : r->bScore);
        if (sc >= 0) {
          canvas.setTextColor(scoreColor(sc));
          canvas.setCursor(200, y);
          canvas.printf("%3d", sc);
        }
        if (r->bScore >= 0 && g_baseline) {
          canvas.setTextColor(TFT_DARKGREY);
          canvas.setCursor(222, y);
          canvas.print("ok");
        }
      }
    }
    if (ch.empty()) {
      canvas.setTextColor(TFT_DARKGREY);
      canvas.setCursor(4, 44);
      canvas.print("sem points.txt: digite o nome");
    }
    drawFooter("; . escolhe  ENTER mede 30s  ` volta");
  } else if (g_ws == W_CAPTURE) {
    uint32_t el = millis() - g_wStart;
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 16);
    canvas.printf("Medindo: %s", g_loc.c_str());
    int left = (WALK_MS - std::min(el, WALK_MS)) / 1000;
    canvas.setTextSize(3);
    canvas.setTextColor(TFT_CYAN);
    canvas.setCursor(90, 28);
    canvas.printf("%2d", left);
    canvas.setTextSize(1);
    canvas.drawRect(10, 55, 220, 8, TFT_DARKGREY);
    canvas.fillRect(11, 56, 218 * std::min(el, WALK_MS) / WALK_MS, 6, TFT_CYAN);
    int rh = 0, n = 0;
    uint32_t org = 0, orgM = 0;
    for (int i = 0; i < g_nh; i++) {
      if (g_h[i].wn) { n++; if (isRouterish(g_h[i])) rh++; }
      org += g_h[i].wOrg;
      if (isMmw(g_h[i])) orgM += g_h[i].wOrg;
    }
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 68);
    canvas.printf("dispositivos: %d  routers: %d\n", n, rh);
    canvas.printf("ar: %.1f%%  mmW geram %d%% do trafego\n", g_wkH ? g_wkAir / (g_wkH * 10000.0f) : 0.0f,
                  org ? (int)(100 * orgM / org) : 0);
    canvas.printf("ED: %s dBm  beacons %d\n", g_wkEdN ? String(g_wkEdP50Sum / g_wkEdN).c_str() : "--", g_beaconsSent);
    canvas.printf("Wi-Fi ch%d: %lu pac/s, max %d dBm", g_wifiMonCh, (unsigned long)g_wifiPps, g_wifiMaxRssi);
    drawFooter("nao se mexa...   DEL cancela");
  } else {
    WalkRes &r = g_res;
    char buf[24];
    if (g_resPage == 0) {
      canvas.setTextColor(TFT_WHITE);
      canvas.setCursor(3, 15);
      canvas.print(g_loc);
      canvas.setTextSize(2);
      canvas.setCursor(3, 25);
      if (r.quality == Q_INVALIDA) {
        canvas.setTextColor(TFT_ORANGE);
        canvas.print("INVALIDA");
      } else {
        canvas.setTextColor(scoreColor(r.score));
        canvas.printf("%d %s", r.score, scoreText(r.score));
      }
      canvas.setTextSize(1);
      if (r.quality == Q_INVALIDA) {
        canvas.setTextColor(TFT_ORANGE);
        canvas.setCursor(3, 44);
        canvas.printf("captura invalida: %s", r.why);
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.setCursor(3, 56);
        canvas.print("sem nota (link caido nao e ponto morto)");
        canvas.setCursor(3, 66);
        canvas.print("ENTER volta e meca este ponto de novo");
        drawFooter("ENTER volta ao ponto");
        return;
      }
      if (r.quality == Q_PARCIAL) {
        canvas.setTextColor(TFT_ORANGE);
        canvas.setCursor(3, 97);
        canvas.printf("parcial: %s", r.why);
      }
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.setCursor(130, 25);
      canvas.printf("routers %d", r.routersHeard);
      canvas.setCursor(130, 34);
      canvas.printf(">=-80: %d >=-70: %d", r.routersOk, r.routersGood);
      canvas.setCursor(3, 44);
      canvas.printf("coord %s", r.coord > -127 ? String(r.coord).c_str() : "--");
      canvas.setCursor(80, 44);
      canvas.setTextColor(interfColor(r.interf));
      if (r.interf >= 0) canvas.printf("interf %d %s", r.interf, interfText(r.interf));
      else canvas.print("interf ? (sem ED/Wi-Fi)");
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.setCursor(3, 54);
      canvas.printf("ar %.1f%%  mmW geram %.0f%% do trafego", r.airPct, r.mmwOrgPct);
      canvas.setCursor(3, 64);
      PtRow *pr = ptFind(g_loc);
      if (!g_baseline && pr && pr->bScore >= 0) {
        int d = r.score - pr->bScore;
        canvas.setTextColor(d >= 0 ? TFT_GREEN : TFT_RED);
        canvas.printf("antes %d -> agora %d (%+d)", pr->bScore, r.score, d);
        if (pr->bMmw >= 0) canvas.printf(" mmW %d%%", pr->bMmw);
        // cabo = mediana por quadro; ESP-NOW/Dial = mediana de resumos de 1 s
        bool nowCabo = g_transport != T_ENOW;
        if (pr->bTr && (pr->bTr == 'c') != nowCabo) {
          canvas.setTextColor(TFT_ORANGE);
          canvas.print(nowCabo ? " !antes s/ cabo" : " !antes cabo");
        }
      } else {
        canvas.setTextColor(TFT_DARKGREY);
        canvas.print(g_baseline ? "gravado como baseline" : "sem baseline deste ponto");
      }
      int y = 75;
      for (int k = 0; k < r.topN && y < (r.quality == Q_PARCIAL ? 96 : 106); k++, y += 10) {
        canvas.setTextColor(rssiColor(r.topMed[k]));
        canvas.setCursor(3, y);
        canvas.printf("%4d", r.topMed[k]);
        canvas.setTextColor(TFT_WHITE);
        canvas.setCursor(32, y);
        canvas.print(heardLabel(g_h[r.topIdx[k]], buf));
      }
    } else {
      canvas.setTextColor(TFT_WHITE);
      canvas.setCursor(3, 15);
      canvas.printf("Quem gera trafego (%lu quadros)", (unsigned long)r.orgTotal);
      int y = 26;
      for (int k = 0; k < r.talkN && y < 106; k++, y += 10) {
        Heard &h = g_h[r.talkIdx[k]];
        float ps = r.secs ? (float)h.wOrg / r.secs : 0;
        canvas.setTextColor(isMmw(h) ? TFT_ORANGE : TFT_LIGHTGREY);
        canvas.setCursor(3, y);
        canvas.printf("%4.1f/s %3d%%", ps, r.orgTotal ? (int)(100 * h.wOrg / r.orgTotal) : 0);
        canvas.setCursor(78, y);
        canvas.print(heardLabel(h, buf));
      }
      if (!r.talkN) {
        canvas.setTextColor(TFT_DARKGREY);
        canvas.setCursor(3, 30);
        canvas.print("nenhum quadro de dados decodificado");
      }
    }
    // nota digitada
    canvas.setTextColor(TFT_CYAN);
    canvas.setCursor(3, 112);
    canvas.print("nota: ");
    canvas.setTextColor(TFT_WHITE);
    canvas.print(g_note);
    if ((millis() / 500) % 2) canvas.print("_");
    drawFooter(g_sdOk ? "/ pagina  ENTER salva e proximo" : "SEM SD!  / pagina  ENTER proximo");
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
  // energia no canal em 4s, 11s, 18s, 25s (o C6 para de escutar ~0,2 s)
  static const uint32_t edMarks[] = {4000, 11000, 18000, 25000};
  if (g_edSent < 4 && el >= edMarks[g_edSent]) {
    linkSend("ED 40");
    g_edSent++;
  }
  // espera a resposta do ultimo ED (no ESP-NOW pode levar ~2 s)
  if (el >= WALK_MS && (g_wkEdN >= 4 || el >= WALK_MS + 3000)) walkFinish();
}

static void walkSaveNote() {
  if (g_note.length() && g_sdOk)
    appendLine("/zigbee/notes.csv", "session,point,location,ms,note",
               String(g_session) + "," + g_point + "," + g_loc + "," + millis() + "," + g_note);
}

// ------------------------------------------------------------ tela PONTOS
static int g_phaseConfirm = 0;
static uint32_t g_phaseConfirmT = 0;
static void drawPontos() {
  drawHeader("MEDIR PONTO");
  canvas.setTextColor(g_baseline ? TFT_ORANGE : TFT_GREEN);
  canvas.setCursor(3, 15);
  canvas.printf("fase: %s", g_baseline ? "BASELINE (antes)" : "DEPOIS");
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(150, 15);
  canvas.print("antes depois");
  if (g_ptSel >= (int)g_pt.size()) g_ptSel = std::max(0, (int)g_pt.size() - 1);
  int first = std::max(0, std::min(g_ptSel - 3, (int)g_pt.size() - 8));
  int y = 26;
  for (int k = first; k < (int)g_pt.size() && y < 106; k++, y += 10) {
    PtRow &r = g_pt[k];
    bool sel = k == g_ptSel;
    if (sel) canvas.fillRect(0, y - 1, 240, 10, 0x2124);
    canvas.setTextColor(sel ? TFT_CYAN : TFT_LIGHTGREY);
    canvas.setCursor(3, y);
    canvas.print(r.loc.substring(0, 24));
    if (r.bScore >= 0) { canvas.setTextColor(scoreColor(r.bScore)); canvas.setCursor(156, y); canvas.printf("%3d%s", r.bScore, r.bPart ? "~" : ""); }
    if (r.aScore >= 0) { canvas.setTextColor(scoreColor(r.aScore)); canvas.setCursor(186, y); canvas.printf("%3d%s", r.aScore, r.aPart ? "~" : ""); }
    if (r.bScore >= 0 && r.aScore >= 0) {
      int d = r.aScore - r.bScore;
      canvas.setTextColor(d >= 0 ? TFT_GREEN : TFT_RED);
      canvas.setCursor(214, y);
      canvas.printf("%+d", d);
    }
  }
  if (g_pt.empty()) {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 30);
    canvas.print("nenhum ponto (points.txt ou walk)");
  } else {
    PtRow &r = g_pt[g_ptSel];
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 108);
    canvas.printf("interf %s>%s  mmW %s>%s%%",
                  r.bInterf >= 0 ? String(r.bInterf).c_str() : "-", r.aInterf >= 0 ? String(r.aInterf).c_str() : "-",
                  r.bMmw >= 0 ? String(r.bMmw).c_str() : "-", r.aMmw >= 0 ? String(r.aMmw).c_str() : "-");
  }
  if (g_phaseConfirm && millis() - g_phaseConfirmT < 3000)
    drawFooter(g_baseline ? "b de novo: mudar para DEPOIS" : "b de novo: voltar p/ BASELINE");
  else {
    g_phaseConfirm = 0;
    drawFooter("ENTER mede  n novo  b fase  ` volta");
  }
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
  if (g_enowOn) enowSetCh(g_enowCh);
  if (!g_noProbe) wifiMonStart();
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
  while (g_surveyBusy && millis() - t0 < 12000) {   // no ESP-NOW o comando espera a janela do C6
    enowCmdTick();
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
  drawHeader("INTERFERENCIA");
  if (!g_surveyHave) {
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 30);
    canvas.print("ENTER: mede energia nos canais\nZigbee 11-26 (C6) e depois as\nredes Wi-Fi por canal (S3).\n\nLeva ~6 s. O Cardputer fica\nparado durante a medicao.");
    drawFooter("ENTER mede os canais  ` volta");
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

// ------------------------------------------------- ESP-NOW: canal e link
// Depois do encontro no canal 1 o Cardputer pede WCH <canal monitorado>.
// Se o C6 sumir, alterna 1 <-> canal de trabalho ate ouvir de novo.
// Duas falhas seguidas de migracao: fica no canal 1 (sem monitor Wi-Fi).
enum EnState { EN_HUNT, EN_MIG, EN_VERIFY, EN_OK, EN_STAY1 };
static EnState g_enState = EN_HUNT;
static uint32_t g_enT = 0, g_enHop = 0;
static int g_migFails = 0;

static const char *enStateName() {
  switch (g_enState) {
    case EN_HUNT: return "procurando";
    case EN_MIG: return "pedindo canal";
    case EN_VERIFY: return "conferindo";
    case EN_OK: return "ok";
    default: return "preso no canal 1";
  }
}

static bool hbSince(uint32_t t) { return (int32_t)(g_lastHb - t) > 0; }

static void enowLinkTick() {
  if (g_transport != T_ENOW) return;
  uint32_t now = millis();
  static uint32_t sw = 0;
  if (g_c6Switch != sw) {
    sw = g_c6Switch;
    char m[48];
    snprintf(m, sizeof(m), "outra sonda: %02X:%02X:%02X", g_c6mac[3], g_c6mac[4], g_c6mac[5]);
    setStatus(m, 5000);
  }
  int target = wifiChForZigbee(g_channel);
  switch (g_enState) {
    case EN_OK:
    case EN_STAY1:
      if (g_enState == EN_OK && g_enowCh != target) {   // canal Zigbee mudou (SCAN)
        wifiMonStop();
        g_migFails = 0;
        g_enState = EN_HUNT;
        g_enT = g_enHop = g_lastHb - 1;
        break;
      }
      if (now - g_lastHb > 6000) {
        // perdeu o C6 logo depois de ligar o monitor: provavel conflito promiscuo x ESP-NOW
        if (g_wifiMonOn && now - g_monStartT < 15000 && ++g_monConflicts >= 2) {
          g_monDisabled = true;
          setStatus("monitor Wi-Fi desligado (conflito c/ ESP-NOW)", 5000);
        } else {
          setStatus("C6 sumiu, procurando...", 3000);
        }
        wifiMonStop();
        g_enState = EN_HUNT;
        g_enT = g_enHop = now;
      }
      break;
    case EN_HUNT:
      if (hbSince(g_enT)) {
        if (g_enowCh == target) {
          g_enState = EN_OK;
          wifiMonStart();
        } else if (g_migFails >= 2) {
          g_enState = EN_STAY1;
        } else {
          g_wchDone = false;
          char c[12];
          snprintf(c, sizeof(c), "WCH %d", target);
          linkSend(c);
          g_enState = EN_MIG;
          g_enT = now;
        }
      } else if (now - g_enHop > 2000) {
        enowSetCh(g_enowCh == ENOW_MEET_CH ? target : ENOW_MEET_CH);
        g_enT = g_enHop = now;
      }
      break;
    case EN_MIG:
      // confirmado (ou desistiu de esperar a confirmacao): vai para o canal novo e confere
      if (g_wchDone || now - g_enT > 6000) {
        enowSetCh(target);
        g_enState = EN_VERIFY;
        g_enT = now;
      }
      break;
    case EN_VERIFY:
      if (hbSince(g_enT)) {
        g_enState = EN_OK;
        g_migFails = 0;
        wifiMonStart();
        setStatus(String("ESP-NOW no canal ") + target, 2500);
      } else if (now - g_enT > 5000) {
        g_migFails++;
        enowSetCh(ENOW_MEET_CH);
        g_enState = EN_HUNT;
        g_enT = g_enHop = now;
        setStatus("C6 nao veio p/ o canal novo", 3000);
      }
      break;
  }
}

// ------------------------------------------------- teste A/B cabo x ESP-NOW
// Com o cabo ligado: A = ESP-NOW desligado no C6 (referencia), B = ESP-NOW
// ligado com a janela escolhida. A,B,A,B de 12 s, mede os ultimos 9 s de cada.
//   captura: quadros Zigbee/s que o C6 conta em B comparado com A
//   ESP-NOW: pacotes que faltaram na sequencia recebida pelo Cardputer
static const struct { int i, w; const char *name; } WIN_PRESETS[] = {
  {2000, 150, "2000/150 (padrao)"}, {1000, 100, "1000/100"}, {0, 0, "sempre acordado"}};
static int g_winPreset = 0;
static const uint32_t AB_PHASE_MS = 12000, AB_SETTLE_MS = 3000;
struct AbTest {
  bool active, have;
  int phase;
  uint32_t t0;
  uint32_t fpsSum[2], fpsN[2];
  uint32_t pk0, lost0, enRx, enLost;
  bool measuring, acked;
  float cap, enLoss, tot;     // -1 = indeterminado (fase sem dado ou sem confirmacao)
};
static AbTest g_ab;

static void abOnHeartbeat(uint32_t fps) {
  if (!g_ab.active || !g_ab.measuring) return;
  int k = g_ab.phase % 2;
  g_ab.fpsSum[k] += fps;
  g_ab.fpsN[k]++;
}

// a fase so mede depois que a sonda confirmou o ENOW ON/OFF
static void abOnOk(const char *txt) {
  if (!g_ab.active || g_ab.acked) return;
  if (g_ab.phase % 2 ? !strncasecmp(txt, "ENOW ON", 7) : !strcmp(txt, "ENOW OFF")) {
    g_ab.acked = true;
    g_ab.t0 = millis();
  }
}

static void abPhase(int k) {
  g_ab.phase = k;
  g_ab.t0 = millis();
  g_ab.measuring = false;
  g_ab.acked = false;
  linkSend(k % 2 ? "ENOW ON" : "ENOW OFF");
}

static void abStart() {
  if (g_transport != T_UART) { setStatus("A/B so com o cabo ligado"); return; }
  int target = wifiChForZigbee(g_channel);
  if (!enowStart(target)) { setStatus("ESP-NOW nao iniciou"); return; }
  memset(&g_ab, 0, sizeof(g_ab));
  g_ab.active = true;
  char c[24];
  snprintf(c, sizeof(c), "WCH %d", target);
  linkSend(c);
  snprintf(c, sizeof(c), "ENOW WIN %d %d", WIN_PRESETS[g_winPreset].i, WIN_PRESETS[g_winPreset].w);
  linkSend(c);
  abPhase(0);
  beep(1800, 60);
}

static String pctOrBlank(float v) { return v < 0 ? String("") : String(v * 100, 1); }

static void abStop(bool done) {
  g_ab.active = false;
  linkSend("ENOW OFF");
  enowStop();
  if (!done) { setStatus("A/B cancelado"); return; }
  float fa = g_ab.fpsN[0] ? (float)g_ab.fpsSum[0] / g_ab.fpsN[0] : 0;
  float fb = g_ab.fpsN[1] ? (float)g_ab.fpsSum[1] / g_ab.fpsN[1] : 0;
  // falta de dado = indeterminado, nunca 0% (perfeito)
  g_ab.cap = (fa > 0 && g_ab.fpsN[1]) ? std::max(0.0f, 1.0f - fb / fa) : -1;
  uint32_t tot = g_ab.enRx + g_ab.enLost;
  g_ab.enLoss = tot ? (float)g_ab.enLost / tot : (g_ab.fpsN[1] ? 1.0f : -1);
  g_ab.tot = (g_ab.cap < 0 || g_ab.enLoss < 0) ? -1 : 1.0f - (1.0f - g_ab.cap) * (1.0f - g_ab.enLoss);
  g_ab.have = true;
  if (g_sdOk) {
    appendLine("/zigbee/ab_test.csv",
               "session,ms,zb_ch,wifi_ch,win_int,win_len,fps_cabo,fps_enow,perda_captura,"
               "enow_rx,enow_perdidos,perda_enow,perda_total",
               String(g_session) + "," + millis() + "," + g_channel + "," + g_enowCh + "," +
                   WIN_PRESETS[g_winPreset].i + "," + WIN_PRESETS[g_winPreset].w + "," +
                   String(fa, 1) + "," + String(fb, 1) + "," + pctOrBlank(g_ab.cap) + "," +
                   g_ab.enRx + "," + g_ab.enLost + "," + pctOrBlank(g_ab.enLoss) + "," +
                   pctOrBlank(g_ab.tot));
  }
  if (g_ab.tot >= 0 && g_ab.tot < 0.05f) { beep(2400, 80); delay(90); beep(3000, 120); }
  else beep(700, 300);
}

static void abTick() {
  if (!g_ab.active) return;
  uint32_t el = millis() - g_ab.t0;
  bool b = g_ab.phase % 2;
  if (!g_ab.measuring && g_ab.acked && el >= AB_SETTLE_MS) {
    g_ab.measuring = true;
    if (b) { g_enowSeqReset = true; g_ab.pk0 = g_enowPk; g_ab.lost0 = g_enowLost; }
  }
  if (el >= AB_PHASE_MS) {
    if (b) { g_ab.enRx += g_enowPk - g_ab.pk0; g_ab.enLost += g_enowLost - g_ab.lost0; }
    if (g_ab.phase >= 3) abStop(true);
    else abPhase(g_ab.phase + 1);
  }
}

static void drawLink() {
  drawHeader("LINK E TESTE A/B");
  int target = wifiChForZigbee(g_channel);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(3, 15);
  if (g_transport == T_ENOW)
    canvas.printf("ESP-NOW canal %d: %s", g_enowCh, enStateName());
  else
    canvas.printf("Cabo RX=G%d TX=G%d", g_linkRx, g_linkTx);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 25);
  canvas.printf("C6 v%s  Zigbee ch%d  WiFi ch%d", g_probeVer.c_str(), g_channel, g_c6Wch);
  canvas.setCursor(3, 35);
  canvas.printf("C6 enow %s tx %lu err %lu", g_nState.c_str(), (unsigned long)g_nTx, (unsigned long)g_nTxErr);
  uint32_t tot = g_enowPk + g_enowLost;
  canvas.setCursor(3, 45);
  canvas.printf("rx %lu perd %lu (%.1f%%) cheio %lu", (unsigned long)g_enowPk, (unsigned long)g_enowLost,
                tot ? 100.0f * g_enowLost / tot : 0.0f, (unsigned long)g_enowOvf);
  canvas.setCursor(3, 55);
  canvas.printf("cmds ok %lu falha %lu %lums ck! %lu", (unsigned long)g_cmdOk, (unsigned long)g_cmdFail,
                (unsigned long)g_cmdRtt, (unsigned long)g_ckBad);
  canvas.setCursor(3, 65);
  canvas.printf("monitor WiFi%d %s  pac. do C6: %lu", target,
                g_wifiMonOn ? "on" : g_monUserOff ? "off(w)" : g_monDisabled ? "conflito" : "off",
                (unsigned long)g_wOwn);
  canvas.setCursor(3, 75);
  canvas.setTextColor(TFT_CYAN);
  canvas.printf("janela C6: %s", WIN_PRESETS[g_winPreset].name);
  if (g_nWinInt >= 0) {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.printf(" [%d/%d]", g_nWinInt, g_nWinLen);
  }

  canvas.setCursor(3, 88);
  if (g_ab.active) {
    uint32_t el = millis() - g_ab.t0;
    canvas.setTextColor(TFT_YELLOW);
    canvas.printf("A/B fase %d/4: %s  %lus", g_ab.phase + 1, g_ab.phase % 2 ? "ESP-NOW" : "so cabo",
                  (unsigned long)((AB_PHASE_MS - std::min(el, AB_PHASE_MS)) / 1000));
    canvas.setCursor(3, 98);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.printf("quadros/s agora: %lu", (unsigned long)g_fps);
    drawFooter("teste A/B... DEL cancela");
    return;
  }
  if (g_ab.have) {
    float fa = g_ab.fpsN[0] ? (float)g_ab.fpsSum[0] / g_ab.fpsN[0] : 0;
    float fb = g_ab.fpsN[1] ? (float)g_ab.fpsSum[1] / g_ab.fpsN[1] : 0;
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.printf("A/B: %.1f q/s cabo x %.1f q/s ENOW", fa, fb);
    canvas.setCursor(3, 98);
    char c1[12], c2[12];
    if (g_ab.cap < 0) strcpy(c1, "?"); else snprintf(c1, sizeof(c1), "-%.1f%%", g_ab.cap * 100);
    if (g_ab.enLoss < 0) strcpy(c2, "?"); else snprintf(c2, sizeof(c2), "-%.1f%%", g_ab.enLoss * 100);
    canvas.printf("captura %s  ESP-NOW %s", c1, c2);
    canvas.setCursor(3, 108);
    if (g_ab.tot < 0) {
      canvas.setTextColor(TFT_ORANGE);
      canvas.print("indeterminado: sonda nao confirmou");
    } else {
      canvas.setTextColor(g_ab.tot < 0.05f ? TFT_GREEN : TFT_ORANGE);
      canvas.printf("perda total %.1f%% %s", g_ab.tot * 100, g_ab.tot < 0.05f ? "OK (meta <5%)" : "ACIMA DA META");
    }
  } else {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.print("Teste A/B: com o cabo ligado, ENTER.\nCompara cabo x ESP-NOW (48 s).");
  }
  drawFooter(g_transport == T_UART ? "ENTER A/B j janela w wifi s scan" : "j janela  w wifi  s procura rede");
}

static void sendWinPreset() {
  char c[24];
  snprintf(c, sizeof(c), "ENOW WIN %d %d", WIN_PRESETS[g_winPreset].i, WIN_PRESETS[g_winPreset].w);
  if (g_transport == T_ENOW) linkSend(c);
}

static void toggleMon() {
  g_monUserOff = !g_monUserOff;
  if (g_monUserOff) { wifiMonStop(); setStatus("monitor Wi-Fi desligado"); }
  else { g_monDisabled = false; g_monConflicts = 0; wifiMonStart(); setStatus("monitor Wi-Fi ligado"); }
}

// ------------------------------------------------- deteccao da rede (SCAN)
// O C6 manda beacon request em 11..26. Fica com o PAN do config.txt (se
// houver) ou com a rede que mais respondeu.
static void applyChannel(int ch) {
  g_channel = ch;
  char c[12];
  snprintf(c, sizeof(c), "CH %d", ch);
  linkSend(c);
  if (g_transport == T_UART) { wifiMonStop(); wifiMonStart(); }
  // no ESP-NOW o enowLinkTick ve o canal novo e migra junto com o C6
}

static void runScan() {
  g_scanNets.clear();
  g_scanBusy = true;
  linkSend("SCAN");
  uint32_t t0 = millis();
  while (g_scanBusy && millis() - t0 < 16000) {
    enowCmdTick();
    pollLink();
    if ((millis() / 100) % 3 == 0) {
      canvas.fillSprite(TFT_BLACK);
      canvas.setTextColor(TFT_CYAN);
      canvas.setCursor(4, 4);
      canvas.printf("TH ZIGBEE FIELD %s\n\n", APP_VER);
      canvas.setTextColor(TFT_WHITE);
      canvas.printf(" Procurando a rede Zigbee\n (beacon request nos canais 11-26)\n\n");
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.printf(" %lus  redes: %d\n", (unsigned long)((millis() - t0) / 1000), (int)g_scanNets.size());
      if (g_panSet) canvas.printf(" procurando PAN %04x\n", g_pan);
      canvas.pushSprite(0, 0);
    }
    delay(5);
  }
  g_scanBusy = false;
  int best = -1;
  for (int i = 0; i < (int)g_scanNets.size(); i++) {
    ScanNet &n = g_scanNets[i];
    if (g_panSet && n.pan != g_pan) continue;
    if (best < 0 || n.n > g_scanNets[best].n || (n.n == g_scanNets[best].n && n.rssi > g_scanNets[best].rssi)) best = i;
  }
  if (best >= 0) {
    g_pan = g_scanNets[best].pan;
    applyChannel(g_scanNets[best].ch);
    char m[48];
    snprintf(m, sizeof(m), "rede: canal %d PAN %04x (%d beacons)", g_channel, g_pan, g_scanNets[best].n);
    setStatus(m, 5000);
  } else {
    applyChannel(g_channel);
    setStatus(String("rede nao achada, usando canal ") + g_channel, 6000);
  }
}

// ------------------------------------------------------------ tela SIST
// Atualizacao sem computador:
//   n  rede Wi-Fi (lista, senha digitada; fica em /zigbee/wifi.txt)
//   u  procura a ultima release no GitHub
//   d  baixa: Cardputer -> /firmwares, C6 -> /zigbee/c6 (confere SHA-256)
//   c  grava a sonda no C6 pelo cabo (imagem completa em 0x0)
//   t  grava o ZigRouter no slot do router (0x1A0000)
//   a  troca o app do C6 (sonda <-> router)
//   ENTER depois de baixar o Cardputer: reinicia para instalar pelo Launcher
static const char *C6_PROBE_FILE = "/zigbee/c6/zigprobe-completo-0x0.bin";
static const char *C6_ROUTER_FILE = "/zigbee/c6/zigrouter-0x1A0000.bin";
static const char *ASSET_CARD = "CARDPUTER-zigbee-field.bin";
static const char *ASSET_C6 = "C6-zigprobe-gravar-pelo-Mac-0x0.bin";
static const char *ASSET_ROUTER = "C6-zigrouter-0x1A0000.bin";
static const uint32_t C6_ROUTER_OFFSET = 0x1A0000;

enum SistState { SI_MENU, SI_WIFI_LIST, SI_WIFI_PASS, SI_BUSY, SI_C6_BOOT };
static SistState g_si = SI_MENU;
static String g_wSsid, g_wPass;
static std::vector<String> g_wList;
static int g_wSel = 0;
static String g_siMsg = "";
static uint16_t g_siMsgColor = TFT_LIGHTGREY;
static ghupdate::Release g_rel;
static bool g_relOk = false;
static String g_cardFile = "";       // Cardputer baixado, esperando o Launcher
static char g_c6Kind = 'p';           // p = gravar sonda, t = ZigRouter

static void siMsg(const String &m, uint16_t c = TFT_LIGHTGREY) { g_siMsg = m; g_siMsgColor = c; }

static void loadWifi() {
  File f = SD.open("/zigbee/wifi.txt");
  if (!f) return;
  while (f.available()) {
    String l = f.readStringUntil('\n');
    l.trim();
    if (l.startsWith("ssid=")) g_wSsid = l.substring(5);
    else if (l.startsWith("pass=")) g_wPass = l.substring(5);
  }
  f.close();
}
static void saveWifi() {
  File f = SD.open("/zigbee/wifi.txt", FILE_WRITE);
  if (!f) return;
  f.println("ssid=" + g_wSsid);
  f.println("pass=" + g_wPass);
  f.close();
}

// barra de progresso desenhada direto (as operacoes bloqueiam o loop)
static const char *g_progTitle = "";
static void drawProgress(const char *stage, uint32_t done, uint32_t total) {
  static uint32_t lastDraw = 0;
  if (done < total && millis() - lastDraw < 150) return;
  lastDraw = millis();
  canvas.fillSprite(TFT_BLACK);
  drawHeader("ATUALIZAR / GRAVAR C6");
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(3, 22);
  canvas.print(g_progTitle);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(3, 40);
  canvas.printf("%s  %lu / %lu KB", stage, (unsigned long)(done / 1024), (unsigned long)(total / 1024));
  canvas.drawRect(10, 58, 220, 10, TFT_DARKGREY);
  if (total) canvas.fillRect(11, 59, (uint32_t)(218ULL * std::min(done, total) / total), 8, TFT_CYAN);
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, 80);
  canvas.print("nao desligue nada");
  canvas.pushSprite(0, 0);
}

// Wi-Fi do roteador: o monitor e o ESP-NOW param enquanto estiver conectado
static bool wifiConnect() {
  if (!g_wSsid.length()) { siMsg("configure a rede (n)", TFT_ORANGE); return false; }
  wifiMonStop();
  WiFi.mode(WIFI_STA);
  WiFi.begin(g_wSsid.c_str(), g_wPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    drawProgress("conectando", millis() - t0, 15000);
    delay(100);
  }
  if (WiFi.status() != WL_CONNECTED) {
    siMsg("nao conectou em " + g_wSsid, TFT_RED);
    WiFi.disconnect();
    return false;
  }
  return true;
}
static void wifiRelease() {
  WiFi.disconnect();
  if (g_enowOn) enowSetCh(g_enowCh);
  if (!g_noProbe) wifiMonStart();
}

static void checkUpdate() {
  g_progTitle = "Procurando atualizacao no GitHub";
  if (!wifiConnect()) return;
  drawProgress("consultando", 0, 1);
  String err;
  g_relOk = ghupdate::fetchLatest(g_rel, err);
  wifiRelease();
  if (!g_relOk) { siMsg("erro: " + err, TFT_RED); return; }
  if (g_rel.version == APP_VER) siMsg("ja esta na ultima: v" + g_rel.version, TFT_GREEN);
  else siMsg("nova: v" + g_rel.version + " (atual v" APP_VER ")  d baixa", TFT_YELLOW);
}

static void downloadAll() {
  if (!g_relOk) { siMsg("procure antes (u)", TFT_ORANGE); return; }
  if (!g_sdOk) { siMsg("sem SD", TFT_RED); return; }
  const ghupdate::Asset *sums = ghupdate::findAsset(g_rel, "SHA256SUMS.txt");
  if (!sums) { siMsg("release sem SHA256SUMS.txt", TFT_RED); return; }
  g_progTitle = "Baixando a release";
  if (!wifiConnect()) return;
  String err, sumsTxt;
  if (!ghupdate::fetchText(sums->url, sumsTxt, err)) { wifiRelease(); siMsg("SHA256SUMS: " + err, TFT_RED); return; }
  SD.mkdir("/firmwares");
  SD.mkdir("/zigbee/c6");
  struct Item { const char *asset; String path; const char *title; } items[] = {
    {ASSET_C6, C6_PROBE_FILE, "C6 sonda (completo)"},
    {ASSET_ROUTER, C6_ROUTER_FILE, "C6 ZigRouter"},
    {ASSET_CARD, "/firmwares/zigbee-field-v" + g_rel.version + ".bin", "Cardputer"},
  };
  // v0.9.7: conjunto inteiro ou nada. Falta arquivo ou hash = nem comeca;
  // baixa tudo em .part e so troca os arquivos quando os tres conferem.
  String fails;
  for (auto &it : items) {
    if (!ghupdate::findAsset(g_rel, it.asset)) fails += String(it.title) + ": falta na release; ";
    else if (!ghupdate::sumFor(sumsTxt, it.asset).length()) fails += String(it.title) + ": sem hash; ";
  }
  int ok = 0, n = sizeof(items) / sizeof(items[0]);
  if (!fails.length()) {
    for (auto &it : items) {
      g_progTitle = it.title;
      String e;
      if (!ghupdate::download(*ghupdate::findAsset(g_rel, it.asset), it.path.c_str(),
                              ghupdate::sumFor(sumsTxt, it.asset), drawProgress, e, false)) {
        fails += String(it.title) + ": " + e + "; ";
        break;
      }
      ok++;
    }
  }
  if (ok == n) {
    for (auto &it : items)
      if (!ghupdate::commitPart(it.path.c_str())) { fails += String("nao trocou ") + it.path + "; "; ok = 0; }
    if (ok) g_cardFile = items[2].path;
  } else {
    for (auto &it : items) SD.remove(it.path + ".part");
    ok = 0;
  }
  wifiRelease();
  if (ok == n) {
    siMsg(g_cardFile.length() ? "baixado e conferido. ENTER reinicia p/ o Launcher" : "baixado e conferido", TFT_GREEN);
    beep(2400, 80);
  } else {
    siMsg("nada trocado. " + fails, TFT_RED);
    beep(700, 300);
  }
}

// procura a ROM do C6 nos 4 pares de pinos (ou so no par que ja funciona)
static bool c6Sync(espflash::Flasher &fl, uint32_t ms) {
  const int pairs[][2] = {{15, 13}, {13, 15}, {1, 2}, {2, 1}};
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    for (auto &p : pairs) {
      if (g_linkRx >= 0 && (p[0] != g_linkRx || p[1] != g_linkTx)) continue;
      Link.end();
      Link.setRxBufferSize(2048);
      Link.begin(115200, SERIAL_8N1, p[0], p[1]);
      drawProgress("procurando a ROM", millis() - t0, ms);
      if (fl.sync(1200)) { g_linkRx = p[0]; g_linkTx = p[1]; return true; }
      M5Cardputer.update();
      if (M5Cardputer.Keyboard.isPressed() && M5Cardputer.Keyboard.keysState().del) return false;
    }
  }
  return false;
}

// ---- v0.9.1: grava o slot do router (ota_1) sem cabo. A sonda recebe a
// imagem pelo ESP-NOW e grava com esp_ota_*; esp_ota_end confere checksum e
// SHA-256 antes de aceitar. Pacote "ZF2" 'F' op off32 dados (ver c6-probe).
static void fwSend(uint8_t op, uint32_t off, const uint8_t *d, int n) {
  uint8_t b[9 + 240];
  memcpy(b, ENOW_MAGIC, 3);
  b[3] = 'F'; b[4] = op;
  b[5] = off; b[6] = off >> 8; b[7] = off >> 16; b[8] = off >> 24;
  if (n > 0) memcpy(b + 9, d, n);
  esp_now_send(ENOW_BCAST, b, 9 + std::max(n, 0));
}

// manda e espera a resposta do mesmo op (reenvia a cada 'every' ms)
static bool fwXfer(uint8_t op, uint32_t off, const uint8_t *d, int n, uint32_t every, uint32_t total) {
  uint32_t seen = g_fwAckN, t0 = millis(), tx = 0;
  bool first = true;
  while (millis() - t0 < total) {
    if (g_fwAckN != seen) {
      seen = g_fwAckN;
      if (g_fwAckOp == op) return true;
    }
    if (first || millis() - tx >= every) { fwSend(op, off, d, n); tx = millis(); first = false; }
    delay(1);
  }
  return false;
}

static bool flashRouterEnow(File &f) {
  uint32_t size = f.size();
  g_progTitle = "ZigRouter sem fio (ESP-NOW)";
  uint32_t t1 = millis();
  while ((g_cmdBusy || !g_cmdQ.empty()) && millis() - t1 < 4000) { enowCmdTick(); delay(5); }
  String err;
  uint32_t t0 = millis();
  drawProgress("a sonda apaga o slot do router", 0, 1);
  bool ok = fwXfer('B', size, nullptr, 0, 150, 45000);
  if (!ok) err = "C6 nao respondeu (sonda precisa ser 0.9.6+)";
  else if (g_fwAckSt == 5) { ok = false; err = "sonda ocupada por outro controlador"; }
  else if (g_fwAckSt) { ok = false; err = "C6 sem slot do router (grave o C6 completo)"; }
  static uint8_t buf[240];
  uint32_t off = 0, k = 0;
  int stall = 0;
  while (ok && off < size) {
    f.seek(off);
    int n = f.read(buf, std::min<uint32_t>(sizeof(buf), size - off));
    if (n <= 0) { ok = false; err = "erro lendo o SD"; break; }
    if (!fwXfer('D', off, buf, n, 40, 4000)) { ok = false; err = "C6 parou de responder em " + String(off); break; }
    if (g_fwAckSt == 5) { ok = false; err = "sonda ocupada por outro controlador"; break; }
    if (g_fwAckSt) { ok = false; err = "C6: erro gravando (" + String(g_fwAckSt) + ")"; break; }
    uint32_t nx = g_fwAckOff;
    if (nx == off || nx > size) {
      if (++stall > 60) { ok = false; err = "C6 nao avanca em " + String(off); }
      continue;
    }
    stall = 0;
    off = nx;
    if (++k % 16 == 0 || off == size) {
      drawProgress("enviando", off, size);
      M5Cardputer.update();
      if (M5Cardputer.Keyboard.isPressed() && M5Cardputer.Keyboard.keysState().del) { ok = false; err = "cancelado"; }
    }
  }
  if (ok) {
    drawProgress("a sonda confere a imagem", size, size);
    ok = fwXfer('E', size, nullptr, 0, 300, 15000);
    if (!ok) err = "C6 nao confirmou o fim";
    else if (g_fwAckSt) { ok = false; err = g_fwAckSt == 4 ? "imagem recusada pelo C6 (SHA/checksum)" : "C6 status " + String(g_fwAckSt); }
  }
  if (!ok) fwSend('X', 0, nullptr, 0);
  if (ok) {
    siMsg(String("router gravado e conferido em ") + (millis() - t0) / 1000 + " s. a = liga o router", TFT_GREEN);
    linkSend("APP");   // atualiza "app do C6" com a versao do slot do router
    beep(2400, 80); delay(90); beep(3000, 120);
  } else {
    siMsg("falhou: " + err, TFT_RED);
    beep(700, 300);
  }
  return ok;
}

static void flashC6(char kind) {
  const char *path = kind == 't' ? C6_ROUTER_FILE : C6_PROBE_FILE;
  uint32_t off = kind == 't' ? C6_ROUTER_OFFSET : 0;
  File f = SD.open(path);
  if (!f) { siMsg(String("falta ") + path + " (d baixa)", TFT_RED); g_si = SI_MENU; return; }
  if (kind == 't' && g_transport == T_ENOW) {   // sem cabo: a sonda grava o slot
    flashRouterEnow(f);
    f.close();
    g_si = SI_MENU;
    return;
  }
  g_progTitle = kind == 't' ? "Gravando o ZigRouter no C6" : "Gravando a sonda no C6";
  // C6 rodando sonda/router v0.5+ pelo cabo: reinicia sozinho no bootloader
  if (g_transport != T_NONE && millis() - g_lastHb < 5000) {
    linkSend("DL");
    uint32_t t1 = millis();   // no ESP-NOW o comando espera a janela do C6
    while (g_transport == T_ENOW && (g_cmdBusy || !g_cmdQ.empty()) && millis() - t1 < 4000) { enowCmdTick(); delay(5); }
    delay(400);
  }
  espflash::Flasher fl(Link);
  uint32_t t0 = millis();
  bool ok = c6Sync(fl, 20000);
  if (ok) ok = fl.changeBaud(460800);
  if (ok) ok = fl.attach();
  if (ok) ok = fl.setParams(4 * 1024 * 1024);
  if (ok) ok = fl.flashFile(f, off, drawProgress);
  f.close();
  if (ok) fl.reboot();
  Link.end();
  if (ok) {
    siMsg(String("C6 gravado em ") + (millis() - t0) / 1000 + " s. ENTER reinicia o Cardputer", TFT_GREEN);
    beep(2400, 80); delay(90); beep(3000, 120);
  } else {
    siMsg("falhou: " + fl.err + ". ENTER reinicia", TFT_RED);
    beep(700, 300);
  }
  g_cardFile = "";
  g_si = SI_MENU;
  g_c6Kind = 'r';   // depois de gravar, ENTER reinicia o Cardputer
}

static void sistOpenWifiList() {
  g_progTitle = "Procurando redes Wi-Fi";
  drawProgress("varrendo", 0, 1);
  wifiMonStop();
  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks();
  g_wList.clear();
  for (int i = 0; i < n && g_wList.size() < 20; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;
    bool dup = false;
    for (auto &x : g_wList) if (x == s) dup = true;
    if (!dup) g_wList.push_back(s);
  }
  WiFi.scanDelete();
  wifiRelease();
  g_wSel = 0;
  g_si = SI_WIFI_LIST;
}

static void drawSist() {
  drawHeader("ATUALIZAR / GRAVAR C6");
  canvas.setTextColor(TFT_LIGHTGREY);
  if (g_si == SI_WIFI_LIST) {
    canvas.setCursor(3, 15);
    canvas.print("Rede Wi-Fi (; . escolhe, ENTER):");
    int first = std::max(0, std::min(g_wSel - 4, (int)g_wList.size() - 9));
    int y = 26;
    for (int k = first; k < (int)g_wList.size() && y < 120; k++, y += 10) {
      if (k == g_wSel) canvas.fillRect(0, y - 1, 240, 10, 0x2124);
      canvas.setTextColor(k == g_wSel ? TFT_CYAN : TFT_LIGHTGREY);
      canvas.setCursor(4, y);
      canvas.print(g_wList[k]);
    }
    if (g_wList.empty()) { canvas.setCursor(4, 30); canvas.print("nenhuma rede achada"); }
    drawFooter("ENTER escolhe  DEL volta");
    return;
  }
  if (g_si == SI_WIFI_PASS) {
    canvas.setCursor(3, 18);
    canvas.printf("Senha de %s:", g_wSsid.c_str());
    canvas.drawRect(3, 30, 234, 14, TFT_CYAN);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(6, 33);
    canvas.print(g_wPass);
    if ((millis() / 500) % 2) canvas.print("_");
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 52);
    canvas.print("Fica gravada em /zigbee/wifi.txt\n(so no SD do Cardputer).");
    drawFooter("ENTER salva  DEL apaga");
    return;
  }
  if (g_si == SI_C6_BOOT) {
    canvas.setTextColor(TFT_YELLOW);
    canvas.setCursor(3, 16);
    canvas.print(g_c6Kind == 't' ? "Gravar ZIGROUTER no C6" : "Gravar SONDA no C6");
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 30);
    if (g_c6Kind == 't' && g_transport == T_ENOW) {
      int vM = 0, vm = 0, vp = 0;
      sscanf(g_probeVer.c_str(), "%d.%d.%d", &vM, &vm, &vp);
      if (vM * 10000 + vm * 100 + vp < 906) {   // sonda sem gravacao pelo ar com dono (0.9.6)
        canvas.setTextColor(TFT_RED);
        canvas.printf("A sonda no C6 e v%s: ela nao\nrecebe o router pelo ar (so 0.9.6+).\n\n", g_probeVer.c_str());
        canvas.setTextColor(TFT_WHITE);
        canvas.print("Grave a SONDA nova 1 vez: Chrome\n(C6-zigrouter-completo-0x0.bin)\nou cabo D6/D7 + tecla c.");
        drawFooter("DEL volta");
        return;
      }
      canvas.print("Sem cabo, pelo ESP-NOW: a sonda grava\no slot do router e confere (~1 min).\n");
      canvas.print("A sonda continua no C6; depois\n'a' liga o router.\n");
      canvas.setTextColor(TFT_DARKGREY);
      canvas.printf("\nSonda %02X:%02X:%02X v%s", g_c6mac[3], g_c6mac[4], g_c6mac[5], g_probeVer.c_str());
      drawFooter("ENTER grava  DEL volta");
      return;
    }
    canvas.print("Precisa do cabo (D6/D7/GND).\n\n");
    if (g_transport != T_NONE && millis() - g_lastHb < 5000) {
      canvas.print("O C6 esta respondendo: ele entra\nsozinho no modo de gravacao.\n");
      canvas.setTextColor(TFT_DARKGREY);
      canvas.print("\nSe falhar: segure BOOT no C6, aperte\nRESET, solte BOOT e tente de novo.");
    } else {
      canvas.print("1a vez ou C6 sem resposta:\n segure BOOT no C6,\n aperte e solte RESET,\n solte BOOT.");
    }
    drawFooter("ENTER grava (~40 s)  DEL volta");
    return;
  }
  // menu
  canvas.setCursor(3, 15);
  canvas.printf("Cardputer v%s   C6 %s%s", APP_VER, g_isRouter ? "" : "sonda ", g_probeVer.c_str());
  canvas.setCursor(3, 25);
  canvas.printf("app do C6: %s", g_c6App.c_str());
  canvas.setCursor(3, 35);
  canvas.printf("Wi-Fi: %s", g_wSsid.length() ? g_wSsid.c_str() : "(nao configurado)");
  canvas.setCursor(3, 45);
  if (g_relOk) canvas.printf("GitHub: v%s (%d arquivos)", g_rel.version.c_str(), (int)g_rel.assets.size());
  else canvas.print("GitHub: -");
  canvas.setCursor(3, 55);
  canvas.printf("SD c6: sonda %s  router %s", SD.exists(C6_PROBE_FILE) ? "ok" : "--", SD.exists(C6_ROUTER_FILE) ? "ok" : "--");
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(3, 68);
  canvas.print("n rede  u procura  d baixa\nc grava sonda  t grava ZigRouter\na troca app do C6 (sonda/router)");
  canvas.setTextColor(g_siMsgColor);
  canvas.setCursor(3, 100);
  canvas.print(g_siMsg);
  drawFooter("` volta");
}

static void sistKeys(Keyboard_Class::KeysState &ks) {
  if (g_si == SI_WIFI_LIST) {
    for (char c : ks.word) {
      if (c == ';') g_wSel = std::max(0, g_wSel - 1);
      else if (c == '.') g_wSel = std::min(g_wSel + 1, std::max(0, (int)g_wList.size() - 1));
    }
    if (ks.del) g_si = SI_MENU;
    if (ks.enter && !g_wList.empty()) { g_wSsid = g_wList[g_wSel]; g_wPass = ""; g_si = SI_WIFI_PASS; }
    return;
  }
  if (g_si == SI_WIFI_PASS) {
    for (char c : ks.word) if (g_wPass.length() < 63) g_wPass += c;
    if (ks.del && g_wPass.length()) g_wPass.remove(g_wPass.length() - 1);
    if (ks.enter) {
      g_progTitle = "Testando a rede";
      if (wifiConnect()) { wifiRelease(); saveWifi(); siMsg("Wi-Fi ok e salvo", TFT_GREEN); }
      g_si = SI_MENU;
    }
    return;
  }
  if (g_si == SI_C6_BOOT) {
    if (ks.del) { g_si = SI_MENU; return; }
    if (ks.enter) {
      int vM = 0, vm = 0, vp = 0;
      sscanf(g_probeVer.c_str(), "%d.%d.%d", &vM, &vm, &vp);
      if (g_c6Kind == 't' && g_transport == T_ENOW && vM * 10000 + vm * 100 + vp < 906) return;
      flashC6(g_c6Kind);
    }
    return;
  }
  if (ks.enter) {
    if (g_c6Kind == 'r' || g_cardFile.length()) {
      // reinicia: o Launcher instala o arquivo de /firmwares
      canvas.fillSprite(TFT_BLACK);
      canvas.setTextColor(TFT_WHITE);
      canvas.setCursor(4, 40);
      if (g_cardFile.length()) canvas.printf("No Launcher, instale pelo SD:\n %s", g_cardFile.c_str());
      else canvas.print("Reiniciando...");
      canvas.pushSprite(0, 0);
      delay(2500);
      ESP.restart();
    }
    return;
  }
  for (char c : ks.word) {
    if (c == 'n') sistOpenWifiList();
    else if (c == 'u') checkUpdate();
    else if (c == 'd') downloadAll();
    else if (c == 'c' || c == 't') { g_c6Kind = c == 't' ? 't' : 'p'; g_si = SI_C6_BOOT; }
    else if (c == 'a') {
      if (g_transport == T_NONE) { siMsg("C6 nao conectado", TFT_RED); continue; }
      bool router = g_c6App.startsWith("router");
      linkSend(router ? "APP PROBE" : "APP ROUTER");
      siMsg(router ? "pedindo: voltar para a sonda" : "pedindo: trocar para o router", TFT_YELLOW);
    }
  }
}

// ------------------------------------------------------------ tela ROUTER
static int g_rtTop = 0;

static String rtLabel(const RtNbr &v) {
  int r = v.ieee ? regByIeee(v.ieee) : -1;
  if (r < 0) r = regByNwk(v.sa);
  if (r >= 0) return String(g_reg[r].label);
  char b[8];
  snprintf(b, sizeof(b), "%04x", v.sa);
  return String(b);
}

// vizinhos vivos: routers/coordenador primeiro, depois por LQI
static void rtSorted(std::vector<RtNbr> &out) {
  uint32_t now = millis();
  g_rtNbr.erase(std::remove_if(g_rtNbr.begin(), g_rtNbr.end(),
                               [&](const RtNbr &v) { return now - v.seen > 35000; }), g_rtNbr.end());
  out = g_rtNbr;
  std::sort(out.begin(), out.end(), [](const RtNbr &a, const RtNbr &b) {
    bool ra = a.type != 'E', rb = b.type != 'E';
    if (ra != rb) return ra;
    return a.lqi > b.lqi;
  });
}

static const char *rtScoreName(int s) { return s >= 75 ? "OTIMO" : s >= 50 ? "BOM" : s >= 30 ? "FRACO" : "RUIM"; }

static void drawRouter() {
  drawHeader("ROUTER");
  if (!g_isRouter) {
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 20);
    canvas.print("Este C6 esta no app da sonda.\n\nPara virar router: Sistema > Atualizar,\ntecla a (troca o app) ou t (grava).\n\nO router fala pelo cabo (D6/D7).");
    drawFooter("` volta");
    return;
  }
  bool alive = millis() - g_rtLastZ < 6000;
  uint16_t sc = !alive ? TFT_RED : g_rtState == "rede" ? TFT_GREEN : TFT_YELLOW;
  canvas.setTextColor(sc);
  canvas.setCursor(3, 15);
  if (!alive) canvas.print("sem sinal do router");
  else if (g_rtState == "rede") canvas.printf("NA REDE ch%d pan %04x end %04x", g_rtCh, g_rtPan, g_rtShort);
  else if (g_rtState == "busca") canvas.print("PROCURANDO: Permit join no Z2M");
  else canvas.print("iniciando...");
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 25);
  canvas.printf("TX %+d dBm ant %s  %d.%dC  up %luh%02lu", g_rtTx, g_rtAnt.c_str(), g_rtTemp / 10,
                abs(g_rtTemp % 10), (unsigned long)(g_rtUp / 3600), (unsigned long)(g_rtUp / 60 % 60));
  canvas.setCursor(3, 35);
  canvas.setTextColor(g_rtBest >= 150 ? TFT_GREEN : g_rtBest >= 90 ? TFT_YELLOW : TFT_RED);
  canvas.printf("melhor LQI %d", g_rtBest);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.printf("  routers %d filhos %d nlme %lu", g_rtRouters, g_rtKids, (unsigned long)g_rtNlme);
  // v0.8: nota do ponto, ping e proximo salto
  canvas.setCursor(3, 45);
  if (g_rtScore >= 0 && g_rtState == "rede") {
    canvas.setTextColor(scoreColor(g_rtScore));
    canvas.printf("NOTA %d %s", g_rtScore, rtScoreName(g_rtScore));
    canvas.setTextColor(TFT_LIGHTGREY);
    if (g_rtPingN < 3) canvas.print(" (aguarde pings)");
    else canvas.printf(" ping %d%% %dms", g_rtPingOk, g_rtPingMs);
  } else {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.print(g_rtScore < 0 ? "nota: router v0.8+ mostra aqui" : "nota: depois de entrar na rede");
  }
  canvas.setCursor(3, 55);
  canvas.setTextColor(TFT_LIGHTGREY);
  if (g_rtNextHop == 0xffff) canvas.print("ate o coord: sem rota ainda");
  else if (g_rtNextHop == 0) canvas.printf("ate o coord: direto (LQI %d)", g_rtCoordLqi);
  else {
    RtNbr tmp = {};
    tmp.sa = g_rtNextHop;
    for (auto &x : g_rtNbr) if (x.sa == g_rtNextHop) tmp = x;
    String l = rtLabel(tmp);
    if (l.length() > 18) l = l.substring(0, 18);
    canvas.printf("via %s custo %d", l.c_str(), g_rtCost);
  }
  std::vector<RtNbr> v;
  rtSorted(v);
  g_rtTop = std::max(0, std::min(g_rtTop, (int)v.size() - 5));
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, 66);
  canvas.print("vizinho          t r  LQI rssi c");
  int y = 76;
  for (int k = g_rtTop; k < (int)v.size() && y < 122; k++, y += 10) {
    const RtNbr &x = v[k];
    canvas.setTextColor(x.lqi >= 150 ? TFT_GREEN : x.lqi >= 90 ? TFT_YELLOW : TFT_RED);
    canvas.setCursor(3, y);
    String l = rtLabel(x);
    if (l.length() > 16) l = l.substring(0, 16);
    canvas.printf("%-16s %c %c %4u %4d %u", l.c_str(), x.type, x.rel, x.lqi, x.rssi, x.cost);
  }
  if (v.empty()) {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 78);
    canvas.print("(vizinhos chegam a cada 10 s)");
  }
  drawFooter("ENTER grava  n viz  e antena  ;. rola");
}

static void rtSave() {
  if (!g_sdOk) { setStatus("sem SD"); return; }
  std::vector<RtNbr> v;
  rtSorted(v);
  g_rtSnap++;
  String pt = g_pt.empty() ? String("") : g_pt[std::min(g_ptSel, (int)g_pt.size() - 1)].loc;
  pt.replace(",", " ");
  const char *hdr = "session,snap,ms,point,router,state,ch,tx,ant,best_lqi,routers,children,nlme,"
                    "score,ping_n,ping_ok,ping_ms,next_hop,next_hop_cost,coord_lqi,"
                    "nbr,ieee,label,type,rel,lqi,rssi,cost,age";
  String base = String(g_session) + "," + g_rtSnap + "," + millis() + "," + pt + "," + String(g_rtShort, HEX) + "," +
                g_rtState + "," + g_rtCh + "," + g_rtTx + "," + g_rtAnt + "," + g_rtBest + "," + g_rtRouters + "," +
                g_rtKids + "," + g_rtNlme + "," + g_rtScore + "," + g_rtPingN + "," + g_rtPingOk + "," + g_rtPingMs + "," +
                String(g_rtNextHop, HEX) + "," + g_rtCost + "," + g_rtCoordLqi;
  if (v.empty()) appendLine("/zigbee/router_nbr.csv", hdr, base + ",,,,,,,,,");
  for (auto &x : v) {
    char ie[20];
    snprintf(ie, sizeof(ie), "%016llx", (unsigned long long)x.ieee);
    String lab = rtLabel(x);
    lab.replace(",", " ");
    appendLine("/zigbee/router_nbr.csv", hdr,
               base + "," + String(x.sa, HEX) + "," + ie + "," + lab + "," + x.type + "," + x.rel + "," + (int)x.lqi + "," +
                   (int)x.rssi + "," + (int)x.cost + "," + (int)x.age);
  }
  setStatus(String("retrato ") + g_rtSnap + " gravado" + (pt.length() ? " (" + pt + ")" : ""));
  beep(2400, 60);
}

static void routerKeys(Keyboard_Class::KeysState &ks) {
  for (char c : ks.word) {
    if (c == ';') g_rtTop = std::max(0, g_rtTop - 1);
    else if (c == '.') g_rtTop++;
    else if (c == 'n') { linkSend("NBR"); setStatus("pedindo vizinhos"); }
    else if (c == 'e') {
      bool ext = g_rtAnt == "EXT";
      linkSend(ext ? "ANT INT" : "ANT EXT");
      setStatus(ext ? "antena: ceramica" : "antena: externa (U.FL)");
    }
  }
  if (ks.enter && g_isRouter) rtSave();
}

static void toggleRaw();

// ------------------------------------------------------------- menu (v0.7)
// Lista vertical: ; . escolhem, ENTER ou / abre, numero abre direto,
// ` (ESC), DEL, TAB ou , voltam.
enum MenuId { MENU_MAIN, MENU_SYS };
static MenuId g_menu = MENU_MAIN;
static int g_menuSel[2] = {0, 0};
static int g_menuTop[2] = {0, 0};
static const int MENU_ROWS = 5, MENU_H = 21, MENU_Y = 17;

struct MenuRow { char icon; const char *title; String sub; uint16_t subColor; };

static int liveCount() {
  int n = 0;
  uint32_t now = millis();
  for (int i = 0; i < g_nh; i++) if (now - g_h[i].last < 60000 && g_h[i].rn) n++;
  return n;
}

static void menuRows(std::vector<MenuRow> &r) {
  r.clear();
  if (g_menu == MENU_MAIN) {
    int done = 0;
    for (auto &p : g_pt) if ((g_baseline ? p.bScore : p.aScore) >= 0) done++;
    r.push_back({'m', "Medir ponto", String(done) + "/" + g_pt.size() + (g_baseline ? " antes" : " depois"),
                 g_baseline ? (uint16_t)TFT_ORANGE : (uint16_t)TFT_GREEN});
    r.push_back({'l', "Ao vivo", String(liveCount()) + " disp", TFT_LIGHTGREY});
    if (!g_isRouter) r.push_back({'r', "Router", "C6 e sonda", TFT_DARKGREY});
    else if (g_rtState == "rede")
      r.push_back({'r', "Router", g_rtScore >= 0 ? String("nota ") + g_rtScore + " LQI " + g_rtBest : String("rede LQI ") + g_rtBest,
                   g_rtBest >= 150 ? (uint16_t)TFT_GREEN : g_rtBest >= 90 ? (uint16_t)TFT_YELLOW : (uint16_t)TFT_RED});
    else r.push_back({'r', "Router", g_rtState, TFT_YELLOW});
    r.push_back({'i', "Interferencia", g_edLastP50 > -128 ? String("ED ") + g_edLastP50 + " dBm" : String("canais 11-26"),
                 TFT_LIGHTGREY});
    bool newer = g_relOk && g_rel.version != APP_VER;
    r.push_back({'s', "Sistema", newer ? String("nova v") + g_rel.version : String("v" APP_VER),
                 newer ? (uint16_t)TFT_YELLOW : (uint16_t)TFT_DARKGREY});
  } else {
    r.push_back({'u', "Atualizar / gravar C6", g_c6App.startsWith("router") ? "C6 router" : "C6 sonda", TFT_DARKGREY});
    r.push_back({'k', "Link e teste A/B", g_transport == T_ENOW ? String("ESP-NOW ") + g_enowCh
                                          : g_transport == T_UART ? String("cabo") : String("sem C6"), TFT_DARKGREY});
    r.push_back({'w', "Monitor Wi-Fi", g_wifiMonOn ? "ligado" : g_monUserOff ? "desligado" : "parado",
                 g_wifiMonOn ? (uint16_t)TFT_GREEN : (uint16_t)TFT_DARKGREY});
    r.push_back({'e', "Log bruto no SD", g_rawLog ? "gravando" : "desligado", g_rawLog ? (uint16_t)TFT_RED : (uint16_t)TFT_DARKGREY});
    r.push_back({'f', "Fase", g_baseline ? "BASELINE" : "DEPOIS", g_baseline ? (uint16_t)TFT_ORANGE : (uint16_t)TFT_GREEN});
    char nb[24];
    snprintf(nb, sizeof(nb), "ch%d pan %04x", g_channel, g_pan);
    r.push_back({'p', "Procurar rede", nb, TFT_DARKGREY});
    r.push_back({'x', "Reiniciar", "", TFT_DARKGREY});
  }
}

// icones simples (14x14) desenhados com primitivas
static void drawIcon(char k, int cx, int cy, uint16_t c) {
  switch (k) {
    case 'm':   // alvo
      canvas.drawCircle(cx, cy, 6, c); canvas.drawCircle(cx, cy, 3, c); canvas.fillCircle(cx, cy, 1, c); break;
    case 'l':   // barras de sinal
      for (int i = 0; i < 4; i++) canvas.fillRect(cx - 6 + i * 4, cy + 5 - i * 3, 3, 2 + i * 3, c);
      break;
    case 'r':   // router com antenas
      canvas.fillRoundRect(cx - 6, cy + 1, 13, 5, 1, c);
      canvas.drawLine(cx - 4, cy + 1, cx - 6, cy - 6, c); canvas.drawLine(cx + 4, cy + 1, cx + 6, cy - 6, c);
      canvas.fillCircle(cx - 6, cy - 6, 1, c); canvas.fillCircle(cx + 6, cy - 6, 1, c);
      break;
    case 'i':   // raio
      canvas.drawLine(cx + 2, cy - 7, cx - 3, cy, c); canvas.drawLine(cx - 3, cy, cx + 3, cy, c);
      canvas.drawLine(cx + 3, cy, cx - 2, cy + 7, c); canvas.drawLine(cx + 3, cy - 7, cx - 2, cy, c);
      break;
    case 's':   // engrenagem
      for (int a = 0; a < 8; a++) {
        float t = a * 0.7854f;
        canvas.fillCircle(cx + (int)roundf(6 * cosf(t)), cy + (int)roundf(6 * sinf(t)), 1, c);
      }
      canvas.drawCircle(cx, cy, 4, c); canvas.fillCircle(cx, cy, 1, c);
      break;
    case 'u':   // seta para baixo + bandeja
      canvas.drawLine(cx, cy - 6, cx, cy + 2, c);
      canvas.drawLine(cx - 3, cy - 1, cx, cy + 2, c); canvas.drawLine(cx + 3, cy - 1, cx, cy + 2, c);
      canvas.drawLine(cx - 6, cy + 2, cx - 6, cy + 6, c); canvas.drawLine(cx - 6, cy + 6, cx + 6, cy + 6, c);
      canvas.drawLine(cx + 6, cy + 6, cx + 6, cy + 2, c);
      break;
    case 'k':   // dois elos
      canvas.drawRoundRect(cx - 7, cy - 3, 9, 6, 3, c); canvas.drawRoundRect(cx - 1, cy - 3, 9, 6, 3, c); break;
    case 'w':   // wi-fi
      canvas.drawArc(cx, cy + 5, 11, 10, 225, 315, c); canvas.drawArc(cx, cy + 5, 7, 6, 225, 315, c);
      canvas.fillCircle(cx, cy + 4, 1, c);
      break;
    case 'e':   // gravando
      canvas.drawCircle(cx, cy, 6, c); canvas.fillCircle(cx, cy, 3, c); break;
    case 'f':   // bandeira
      canvas.drawFastVLine(cx - 5, cy - 6, 13, c); canvas.fillTriangle(cx - 4, cy - 6, cx + 6, cy - 3, cx - 4, cy, c); break;
    case 'p':   // lupa
      canvas.drawCircle(cx - 2, cy - 2, 4, c); canvas.drawLine(cx + 1, cy + 1, cx + 6, cy + 6, c);
      canvas.drawLine(cx + 2, cy + 1, cx + 6, cy + 5, c);
      break;
    case 'x':   // reiniciar
      canvas.drawArc(cx, cy, 6, 5, 40, 320, c); canvas.fillTriangle(cx + 3, cy - 7, cx + 7, cy - 3, cx + 2, cy - 2, c); break;
  }
}

static void drawMenu() {
  drawHeader(g_menu == MENU_MAIN ? "ZIGBEE FIELD" : "SISTEMA");
  std::vector<MenuRow> rows;
  menuRows(rows);
  int &sel = g_menuSel[g_menu], &top = g_menuTop[g_menu];
  sel = std::max(0, std::min(sel, (int)rows.size() - 1));
  if (sel < top) top = sel;
  if (sel >= top + MENU_ROWS) top = sel - MENU_ROWS + 1;
  for (int k = 0; k < MENU_ROWS && top + k < (int)rows.size(); k++) {
    int i = top + k;
    const MenuRow &r = rows[i];
    int y = MENU_Y + k * MENU_H;
    bool on = i == sel;
    if (on) {
      canvas.fillRoundRect(2, y, 236, MENU_H - 2, 4, UI_SEL);
      canvas.fillRoundRect(2, y + 3, 3, MENU_H - 8, 1, UI_ACCENT);
    }
    drawIcon(r.icon, 17, y + (MENU_H - 2) / 2, on ? UI_ACCENT : (uint16_t)TFT_DARKGREY);
    canvas.setFont(&fonts::FreeSans9pt7b);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(on ? TFT_WHITE : TFT_LIGHTGREY);
    canvas.drawString(r.title, 30, y + (MENU_H - 2) / 2);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(r.subColor);
    canvas.drawString(r.sub, 232, y + (MENU_H - 2) / 2);
    canvas.setTextDatum(top_left);
  }
  // barra de rolagem
  if ((int)rows.size() > MENU_ROWS) {
    int h = MENU_ROWS * MENU_H;
    int bh = h * MENU_ROWS / rows.size();
    int by = MENU_Y + (h - bh) * top / ((int)rows.size() - MENU_ROWS);
    canvas.fillRect(238, by, 2, bh, TFT_DARKGREY);
  }
  if (g_menu == MENU_SYS && g_phaseConfirm && millis() - g_phaseConfirmT < 3000)
    drawFooter(g_baseline ? "ENTER de novo: mudar para DEPOIS" : "ENTER de novo: voltar p/ BASELINE");
  else
    drawFooter(g_menu == MENU_MAIN ? "; . escolhe  ENTER abre  1-5 atalho" : "; . escolhe  ENTER abre  ` volta");
}

static void menuOpen(int i) {
  beep(1800, 15);
  if (g_menu == MENU_MAIN) {
    switch (i) {
      case 0: loadPontos(); g_scr = SCR_PONTOS; break;
      case 1: g_scr = SCR_LIVE; break;
      case 2: g_scr = SCR_ROUTER; if (g_isRouter) linkSend("NBR"); break;
      case 3: g_scr = SCR_SURVEY; break;
      case 4: g_menu = MENU_SYS; break;
    }
    return;
  }
  switch (i) {
    case 0: g_scr = SCR_SIST; break;
    case 1: g_scr = SCR_LINK; break;
    case 2: toggleMon(); break;
    case 3: toggleRaw(); break;
    case 4:
      if (g_phaseConfirm && millis() - g_phaseConfirmT < 3000) {
        g_baseline = !g_baseline;
        savePhase();
        g_phaseConfirm = 0;
        setStatus(g_baseline ? "fase: BASELINE" : "fase: DEPOIS");
        beep(2200, 60);
      } else {
        g_phaseConfirm = 1;
        g_phaseConfirmT = millis();
      }
      break;
    case 5:
      if (g_transport == T_NONE || g_isRouter) setStatus("precisa da sonda conectada");
      else runScan();
      break;
    case 6:
      canvas.fillSprite(TFT_BLACK);
      canvas.pushSprite(0, 0);
      ESP.restart();
      break;
  }
}

static void menuKeys(Keyboard_Class::KeysState &ks) {
  std::vector<MenuRow> rows;
  menuRows(rows);
  int n = rows.size();
  int &sel = g_menuSel[g_menu];
  for (char c : ks.word) {
    if (c == ';') sel = (sel + n - 1) % n;
    else if (c == '.') sel = (sel + 1) % n;
    else if (c == '/') { menuOpen(sel); return; }
    else if (c >= '1' && c <= '9' && c - '1' < n) { sel = c - '1'; menuOpen(sel); return; }
  }
  if (ks.enter) menuOpen(sel);
}

// volta um nivel (tela -> menu que a abriu, submenu -> menu principal)
static void goBack() {
  switch (g_scr) {
    case SCR_MENU:
      if (g_menu == MENU_SYS) g_menu = MENU_MAIN;
      return;
    case SCR_WALK:
      if (g_ws == W_CAPTURE) { g_walking = false; setStatus("cancelado"); }
      else if (g_ws == W_RESULT) { walkSaveNote(); g_note = ""; }
      g_ws = W_INPUT;
      g_loc = "";
      g_sel = 0;
      loadPontos();
      g_scr = SCR_PONTOS;
      return;
    case SCR_LINK:
      if (g_ab.active) { abStop(false); return; }
      break;
    case SCR_SIST:
      if (g_si != SI_MENU) { g_si = SI_MENU; return; }
      break;
    default:
      break;
  }
  g_scr = SCR_MENU;
  beep(1200, 15);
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
  // voltar: ` (ESC) e TAB sempre; DEL onde nao ha texto sendo digitado; , no menu
  bool esc = ks.tab;
  for (char c : ks.word) if (c == '`') esc = true;
  bool typing = (g_scr == SCR_WALK && g_ws != W_CAPTURE) || (g_scr == SCR_SIST && g_si != SI_MENU);
  if (g_scr == SCR_MENU) for (char c : ks.word) if (c == ',') esc = true;
  if (esc || (ks.del && !typing)) { goBack(); return; }
  if (g_scr == SCR_MENU) { menuKeys(ks); return; }
  if (g_scr == SCR_WALK) {
    if (g_ws == W_INPUT) {
      // ; e . (setas do Cardputer) escolhem na lista; o resto digita/filtra
      for (char c : ks.word) {
        if (c == ';') g_sel = std::max(0, g_sel - 1);
        else if (c == '.') g_sel++;
        else if (c != ',' && g_loc.length() < 30) { g_loc += c; g_sel = 0; }
      }
      if (ks.del && g_loc.length()) { g_loc.remove(g_loc.length() - 1); g_sel = 0; }
      if (ks.enter) {
        std::vector<String> ch;
        walkChoices(ch);
        if (!ch.empty()) {
          String pick = ch[std::min(g_sel, (int)ch.size() - 1)];
          if (pick.startsWith("+ ")) pick = pick.substring(2);
          pick.trim();
          if (pick.length()) walkStart(pick);
        }
      }
    } else if (g_ws == W_RESULT) {
      for (char c : ks.word) {
        if (c == '/' || c == ',') g_resPage ^= 1;
        else if (g_note.length() < 60) g_note += c;
      }
      if (ks.del && g_note.length()) g_note.remove(g_note.length() - 1);
      if (ks.enter) {
        walkSaveNote();
        if (g_note.length()) setStatus("nota salva");
        String done = g_loc;
        g_loc = "";
        g_sel = 0;
        g_ws = W_INPUT;
        loadPontos();
        int step = g_res.quality == Q_INVALIDA ? 0 : 1;   // invalida: fica no mesmo ponto
        for (int i = 0; i < (int)g_pt.size(); i++)   // ja deixa o proximo ponto escolhido
          if (g_pt[i].loc.equalsIgnoreCase(done)) { g_ptSel = std::min(i + step, (int)g_pt.size() - 1); break; }
        g_scr = SCR_PONTOS;
      }
    }
    return;
  }
  if (g_scr == SCR_SIST) { sistKeys(ks); return; }
  if (g_scr == SCR_ROUTER) { routerKeys(ks); return; }
  if (g_scr == SCR_PONTOS) {
    for (char c : ks.word) {
      if (c == ';') g_ptSel = std::max(0, g_ptSel - 1);
      else if (c == '.') g_ptSel = std::min(g_ptSel + 1, std::max(0, (int)g_pt.size() - 1));
      else if (c == 'b') {
        if (g_phaseConfirm && millis() - g_phaseConfirmT < 3000) {
          g_baseline = !g_baseline;
          savePhase();
          g_phaseConfirm = 0;
          setStatus(g_baseline ? "fase: BASELINE" : "fase: DEPOIS");
          beep(2200, 60);
        } else {
          g_phaseConfirm = 1;
          g_phaseConfirmT = millis();
        }
      }
    }
    for (char c : ks.word)
      if (c == 'n') { g_scr = SCR_WALK; g_ws = W_INPUT; g_loc = ""; g_sel = 0; return; }   // ponto novo
    if (ks.enter && !g_pt.empty()) {   // mede este ponto agora
      g_scr = SCR_WALK;
      walkStart(g_pt[g_ptSel].loc);
    }
    return;
  }
  if (g_scr == SCR_SURVEY) {
    if (ks.enter && !g_surveyBusy) runSurvey();
    return;
  }
  if (g_scr == SCR_LINK) {
    if (g_ab.active) return;
    if (ks.enter) abStart();
    for (char c : ks.word) {
      if (c == 'j') {
        g_winPreset = (g_winPreset + 1) % 3;
        sendWinPreset();
        setStatus(String("janela ") + WIN_PRESETS[g_winPreset].name);
      } else if (c == 'w') toggleMon();
      else if (c == 's') runScan();
    }
    return;
  }
  for (char c : ks.word) {
    if (c == 'b') { linkSend("BEACON"); setStatus("beacon request enviado"); }
    else if (c == 'l') toggleRaw();
    else if (c == 'r') { g_nh = 0; setStatus("lista zerada"); }
    else if (c == 'w') toggleMon();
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
    loadPoints();
    loadPhase();
    loadWifi();
  }
  if (g_rotation >= 0 && g_rotation <= 3) fixRotation(g_rotation);  // rotation= no config.txt
  for (int c = 0; c < 27; c++) g_ed[c] = g_edAvg[c] = -128;
  bd_mark(5, "procurando C6");
  g_cmdSeq = esp_random();        // o C6 descarta seq repetido (Cardputer pode ter reiniciado)
  findProbe();
  if (g_transport == T_ENOW) {
    g_enState = EN_HUNT;          // ja ouviu o C6: pede o canal de trabalho
    g_enT = g_enHop = g_lastHb - 1;
    sendWinPreset();
  }
  if (g_noProbe) {
    g_menu = MENU_SYS;            // voltar da tela de gravacao cai no menu Sistema
    g_scr = SCR_SIST;
  } else if (g_isRouter) {
    g_scr = SCR_ROUTER;           // C6 no app do router: nada de SCAN
    linkSend("APP");
  } else {
    if (g_chAuto) {
      bd_mark(7, "procurando a rede");
      runScan();
    }
    linkSend("APP");
  }
  loadPontos();
  bd_mark(6, "monitor Wi-Fi");
  if (!g_noProbe) wifiMonStart();
  bd_mark(100, "setup ok");
}

void loop() {
  M5Cardputer.update();
  pollLink();
  handleKeys();
  walkTick();
  wifiMonTick();
  enowCmdTick();
  enowLinkTick();
  abTick();
  static uint32_t lastKa = 0;
  if (millis() - lastKa > 3000) { lastKa = millis(); linkSend("KA"); }

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 120) {
    lastDraw = millis();
    canvas.fillSprite(TFT_BLACK);
    canvas.setTextSize(1);
    if (g_scr == SCR_LIVE) drawLive();
    else if (g_scr == SCR_WALK) drawWalk();
    else if (g_scr == SCR_PONTOS) drawPontos();
    else if (g_scr == SCR_SURVEY) drawSurvey();
    else if (g_scr == SCR_SIST) drawSist();
    else if (g_scr == SCR_ROUTER) drawRouter();
    else if (g_scr == SCR_MENU) drawMenu();
    else drawLink();
    canvas.pushSprite(0, 0);
  }
  if (g_rawLog && g_rawFile) {
    static uint32_t lastFlush = 0;
    if (millis() - lastFlush > 2000) { g_rawFile.flush(); lastFlush = millis(); }
  }
}
