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
#include <Update.h>
#include <esp_ota_ops.h>
#include <esp_app_desc.h>
#include <esp_mac.h>
#include "zp_core.h"   // core comum com o Dial (core/ deste repo)

#define APP_VER "0.11.2"

// ---------------------------------------------------------------- config
// Analise (linhas da sonda, quem foi ouvido, ponto, nota, CSV) no core comum
// com o Dial: core/ (zp_core). Canal, PAN e estado do ponto moram nele.
static zp_core_t g_z;
#define g_channel g_z.channel
#define g_pan     g_z.pan
#define g_walking g_z.walking
static bool     g_chAuto = true;     // sem channel= no config.txt: SCAN no boot
// Redes A x B (v0.11): rede B = pan2=/channel2= no config.txt ou a outra rede do SCAN
static int      g_ch2 = 0;           // 0 = desconhecido
static uint16_t g_pan2 = 0xffff;     // 0xffff = desconhecido (a 1a outra PAN ouvida no canal B)
static bool     g_ch2Set = false, g_pan2Set = false;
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
#define g_reg g_z.reg
static int regByNwk(uint16_t a) { return zp_reg_by_nwk(&g_z, a); }
static int regByIeee(uint64_t x) { return zp_reg_by_ieee(&g_z, x); }

// ------------------------------------------------------- quem foi ouvido
typedef zp_heard_t Heard;
#define g_h  g_z.h
#define g_nh g_z.nh
static int medianOf(const int8_t *v, int n) { return zp_median(v, n); }
static int heardMedian(const Heard &h) { return zp_heard_median(&h); }
static char heardType(const Heard &h) { return zp_type(&g_z, &h); }
static const char *heardLabel(const Heard &h, char *buf) { return zp_label(&g_z, &h, buf); }
static bool isMmw(const Heard &h) { return zp_is_mmw(&g_z, &h); }
static bool isRouterish(const Heard &h) { return zp_is_routerish(&g_z, &h); }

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
  if (g_walking && g_wifiMonOn) zp_walk_wifi(&g_z, g_wifiPps, g_wifiMaxRssi);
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
    else if (l.startsWith("channel2=")) {
      int c = l.substring(9).toInt();
      if (c >= 11 && c <= 26) { g_ch2 = c; g_ch2Set = true; }
    } else if (l.startsWith("pan2=")) { g_pan2 = strtoul(l.substring(5).c_str(), nullptr, 16); g_pan2Set = true; }
  }
  f.close();
}

static void loadRegistry() {
  // devices.csv = rede A; devices_b.csv (opcional, mesmo formato, do Z2M da rede B) = rede B
  const char *files[2] = {"/zigbee/devices.csv", "/zigbee/devices_b.csv"};
  for (int net = 0; net < 2; net++) {
    File f = SD.open(files[net]);
    if (!f) continue;
    f.readStringUntil('\n');  // cabecalho
    while (f.available()) {
      String l = f.readStringUntil('\n');
      l.trim();
      if (l.length()) zp_reg_add_csv_net(&g_z, l.c_str(), net);
    }
    f.close();
  }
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
// Cabecalho que so ganhou colunas no fim (v0.9: quality,quality_why; v0.9.10:
// esquema 2, linha antiga fica com "schema" vazio = legado): copia o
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
  String pad;
  for (int k = 0; k < extra; k++) pad += ',';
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

static bool appendLine(const char *path, const char *header, const String &line) {
  if (header) checkHeader(path, header);
  bool exists = SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (!f) return false;
  if (!exists && header) f.println(header);
  bool ok = f.println(line) == line.length() + 2;
  f.close();
  return ok;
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
  g_z.ck_seen = false;   // outra sonda pode ser antiga (sem checksum)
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
      canvas.printf("\n SD: %s  devices: %d", g_sdOk ? "ok" : "SEM SD", g_z.nreg);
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
static void abOnOk(const char *txt);
struct ScanNet { int ch; uint16_t pan; uint64_t ext; int n, rssi; };
static std::vector<ScanNet> g_scanNets;
static bool g_scanBusy = false;
static uint32_t g_airUs = 0;
static int g_edLastP50 = -128, g_edLastBusy = -1;
#define g_ckBad g_z.ck_bad

// O core le a linha (checksum, quem foi ouvido, ponto); o Cardputer le a mesma
// linha (copia) para o que e so dele: tela, router Z/V, A/B, SURVEY, SCAN.
static void handleLine(char *line) {
  if (!zp_ck_accept(&g_z, line)) return;
  if (g_rawLog && g_rawFile) {
    g_rawFile.print(millis());
    g_rawFile.print(',');
    g_rawFile.println(line);
  }
  {
    char cp[200];
    strlcpy(cp, line, sizeof(cp));
    zp_parse(&g_z, cp, millis());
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
  } else if (t == 'N' && n >= 5) {
    g_nState = f[1];
    g_nTx = strtoul(f[2], nullptr, 10);
    g_nTxErr = strtoul(f[3], nullptr, 10);
    if (n >= 8) { g_nWinInt = atoi(f[6]); g_nWinLen = atoi(f[7]); }
  } else if (t == 'I' && n >= 8) {
    if (atoi(f[2]) <= 0) return;
    g_edLastP50 = atoi(f[4]);
    g_edLastBusy = atoi(f[7]);
  } else if (t == 'P' && n >= 6) {
    ScanNet sn = {atoi(f[1]), (uint16_t)strtoul(f[2], nullptr, 16), strtoull(f[3], nullptr, 16),
                  atoi(f[4]), atoi(f[5])};
    if (g_scanNets.size() < 16) g_scanNets.push_back(sn);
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

enum Screen { SCR_LIVE, SCR_WALK, SCR_PONTOS, SCR_SURVEY, SCR_LINK, SCR_ROUTER, SCR_SIST, SCR_MENU, SCR_REDES, SCR_N };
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
    if (now - g_h[i].last_ms < 60000 && g_h[i].rn) {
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
    canvas.printf("%2lus", (unsigned long)((now - h.last_ms) / 1000));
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
static uint32_t g_wStart = 0;
static int g_beaconsSent = 0, g_edSent = 0;
static uint32_t g_wkPk0 = 0, g_wkLost0 = 0;    // ESP-NOW no inicio do ponto

// Resultado do ponto, qualidade da captura (invalida = sem nota; parcial =
// nota marcada) e interferencia: regras do core (zp_walk_finish), iguais no Dial.
typedef zp_result_t WalkRes;
#define Q_OK       ZP_Q_OK
#define Q_PARCIAL  ZP_Q_PARTIAL
#define Q_INVALIDA ZP_Q_INVALID
static WalkRes g_res;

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
  zp_walk_start(&g_z, millis());
  g_wStart = millis();
  g_beaconsSent = g_edSent = 0;
  g_wkPk0 = g_enowPk;
  g_wkLost0 = g_enowLost;
  g_note = "";
  g_resPage = 0;
  g_ws = W_CAPTURE;
  beep(1800, 80);
}

static void csvDetailRow(const char *row, void *) {
  appendLine("/zigbee/walk_detail.csv", ZP_DETAIL_HDR, String(row));
}

static String g_hostId;   // "cardputer-a1b2c3" (fim do MAC do S3)
static void walkFinish() {
  g_point++;
  WalkRes &r = g_res;
  g_z.wifi_ch = g_wifiMonCh;
  uint32_t rx = 0, lost = 0;
  if (g_transport == T_ENOW) { rx = g_enowPk - g_wkPk0; lost = g_enowLost - g_wkLost0; }
  zp_walk_link(&g_z, g_transport == T_ENOW ? ZP_LINK_ESPNOW : ZP_LINK_WIRED, rx, lost);
  bool wifiUsed = g_z.wifi_acc_n > 0;
  zp_walk_finish(&g_z, &r);

  if (g_sdOk) {
    if (!g_hostId.length()) {
      uint8_t mac[6];
      esp_read_mac(mac, ESP_MAC_WIFI_STA);
      char b[24];
      snprintf(b, sizeof(b), "cardputer-%02x%02x%02x", mac[3], mac[4], mac[5]);
      g_hostId = b;
    }
    char cap[20], probe[12] = "";
    snprintf(cap, sizeof(cap), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
    if (g_transport == T_ENOW && g_c6macOk)
      snprintf(probe, sizeof(probe), "%02x%02x%02x", g_c6mac[3], g_c6mac[4], g_c6mac[5]);
    zp_meta_t m = {g_session, g_point, g_loc.c_str(), millis(), g_baseline,
                   g_transport == T_ENOW ? "enow" : "cabo", cap, g_hostId.c_str(), APP_VER, probe,
                   wifiUsed ? "host" : ""};
    char row[600];
    zp_summary_csv(&g_z, &r, &m, row, sizeof(row));
    if (!appendLine("/zigbee/walk_summary.csv", ZP_SUMMARY_HDR, String(row)))
      setStatus("ERRO gravando walk_summary.csv (SD cheio/solto?)", 6000);
    zp_detail_csv(&g_z, &m, csvDetailRow, nullptr);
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
      org += g_h[i].worg;
      if (isMmw(g_h[i])) orgM += g_h[i].worg;
    }
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 68);
    canvas.printf("dispositivos: %d  routers: %d\n", n, rh);
    canvas.printf("ar: %.1f%%  mmW geram %d%% do trafego\n", g_z.wk_h ? g_z.wk_air / (g_z.wk_h * 10000.0f) : 0.0f,
                  org ? (int)(100 * orgM / org) : 0);
    canvas.printf("ED: %s dBm  beacons %d\n", g_z.wk_ed_n ? String(g_z.wk_ed_p50_sum / g_z.wk_ed_n).c_str() : "--", g_beaconsSent);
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
      canvas.printf("routers %d", r.routers_heard);
      canvas.setCursor(130, 34);
      canvas.printf(">=-80: %d >=-70: %d", r.routers_ok, r.routers_good);
      canvas.setCursor(3, 44);
      canvas.printf("coord %s", r.coord > -127 ? String(r.coord).c_str() : "--");
      canvas.setCursor(80, 44);
      canvas.setTextColor(interfColor(r.interf));
      if (r.interf >= 0) canvas.printf("interf %d %s", r.interf, interfText(r.interf));
      else canvas.print("interf ? (sem ED/Wi-Fi)");
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.setCursor(3, 54);
      canvas.printf("ar %.1f%%  mmW geram %.0f%% do trafego", r.air_pct, r.mmw_org_pct);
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
      for (int k = 0; k < r.top_n && y < (r.quality == Q_PARCIAL ? 96 : 106); k++, y += 10) {
        canvas.setTextColor(rssiColor(r.top_med[k]));
        canvas.setCursor(3, y);
        canvas.printf("%4d", r.top_med[k]);
        canvas.setTextColor(TFT_WHITE);
        canvas.setCursor(32, y);
        canvas.print(heardLabel(g_h[r.top_idx[k]], buf));
      }
    } else {
      canvas.setTextColor(TFT_WHITE);
      canvas.setCursor(3, 15);
      canvas.printf("Quem gera trafego (%lu quadros)", (unsigned long)r.org_total);
      int y = 26;
      for (int k = 0; k < r.talk_n && y < 106; k++, y += 10) {
        Heard &h = g_h[r.talk_idx[k]];
        float ps = r.secs ? (float)h.worg / r.secs : 0;
        canvas.setTextColor(isMmw(h) ? TFT_ORANGE : TFT_LIGHTGREY);
        canvas.setCursor(3, y);
        canvas.printf("%4.1f/s %3d%%", ps, r.org_total ? (int)(100 * h.worg / r.org_total) : 0);
        canvas.setCursor(78, y);
        canvas.print(heardLabel(h, buf));
      }
      if (!r.talk_n) {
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
  if (el >= WALK_MS && (g_z.wk_ed_n >= 4 || el >= WALK_MS + 3000)) walkFinish();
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
  // rede B (Redes A x B): a outra PAN com mais beacons, se o config.txt nao fixou
  {
    uint16_t pa = best >= 0 ? g_scanNets[best].pan : g_pan;
    int ob = -1;
    for (int i = 0; i < (int)g_scanNets.size(); i++) {
      ScanNet &n = g_scanNets[i];
      if (n.pan == pa || (g_pan2Set && n.pan != g_pan2)) continue;
      if (ob < 0 || n.n > g_scanNets[ob].n || (n.n == g_scanNets[ob].n && n.rssi > g_scanNets[ob].rssi)) ob = i;
    }
    if (ob >= 0 && !g_ch2Set) g_ch2 = g_scanNets[ob].ch;
    if (ob >= 0 && !g_pan2Set) g_pan2 = g_scanNets[ob].pan;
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
// Atualizacao sem computador (v0.9.11):
//   ENTER  atualiza tudo: procura a release, baixa o que mudou (confere
//          SHA-256), grava o C6 (sonda + router juntos) e por ultimo o
//          proprio Cardputer, que reinicia na versao nova
//   u      so procura    c  so o C6    n  rede Wi-Fi    a  sonda <-> router
// C6 pelo cabo: ROM do C6, sonda (imagem com bootloader, 0x0) + router (0x1A0000).
// C6 sem fio (ESP-NOW): a sonda grava a sonda nova no outro slot, liga nela, e a
// sonda nova grava o router no slot que sobrou (os dois trocam de lugar; sonda e
// router se acham pelo nome do projeto desde a 0.9.11).
// Cardputer: grava o outro slot de app (Update) e reinicia. Sob o M5Launcher nao
// ha outro slot: ai baixa para /firmwares e instala pelo Launcher (ou grava 1 vez
// a imagem completa pelo esptool em 0x0 e dai em diante ele se atualiza sozinho).
static const char *C6_PROBE_FILE = "/zigbee/c6/zigprobe-completo-0x0.bin";
static const char *C6_PROBE_APP_FILE = "/zigbee/c6/zigprobe-app.bin";
static const char *C6_ROUTER_FILE = "/zigbee/c6/zigrouter-0x1A0000.bin";
static const char *CARD_FILE = "/firmwares/zigbee-field.bin";
static const char *ASSET_CARD = "CARDPUTER-zigbee-field.bin";
static const char *ASSET_C6 = "C6-zigprobe-gravar-pelo-Mac-0x0.bin";
static const char *ASSET_C6_APP = "C6-zigprobe-app.bin";
static const char *ASSET_ROUTER = "C6-zigrouter-0x1A0000.bin";
static const uint32_t C6_ROUTER_OFFSET = 0x1A0000;

enum SistState { SI_MENU, SI_WIFI_LIST, SI_WIFI_PASS };
static SistState g_si = SI_MENU;
static String g_wSsid, g_wPass;
static std::vector<String> g_wList;
static int g_wSel = 0;
static String g_siMsg = "";
static uint16_t g_siMsgColor = TFT_LIGHTGREY;
static ghupdate::Release g_rel;
static bool g_relOk = false;
static bool g_siChecked = false;     // ja procurou nesta sessao (ao abrir a tela)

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

static int verNum(const String &v) {
  int a = 0, b = 0, c = 0;
  sscanf(v.c_str(), "%d.%d.%d", &a, &b, &c);
  return a * 10000 + b * 100 + c;
}
// versao do router que a sonda informou ("sonda X / router Y"); "" = nao sabe
static String c6RouterVer() {
  int i = g_c6App.indexOf("router ");
  if (i < 0) return "";
  String v = g_c6App.substring(i + 7);
  int sp = v.indexOf(' ');
  if (sp > 0) v = v.substring(0, sp);
  return v == "vazio" ? String("") : v;
}
static String c6ProbeVer() { return g_isRouter ? String("") : g_probeVer; }

// barra de progresso desenhada direto (as operacoes bloqueiam o loop); DEL cancela
static const char *g_progTitle = "";
static String g_progStep = "";
// v0.11.2: durante a internet o sprite da tela (240x135x2 = 63 KB, o maior
// bloco do heap) e liberado para o TLS; o progresso vai direto no display.
static bool g_netMode = false, g_netFresh = false;
static void drawProgressDirect(const char *stage, uint32_t done, uint32_t total) {
  auto &d = M5.Display;
  if (g_netFresh) { d.fillScreen(TFT_BLACK); g_netFresh = false; }
  d.setTextSize(1);
  d.setTextColor(UI_ACCENT, UI_BAR);
  d.fillRect(0, 0, 240, 13, UI_BAR);
  d.setCursor(4, 3);
  d.print("ATUALIZAR");
  d.setTextColor(TFT_YELLOW, TFT_BLACK);
  d.fillRect(0, 16, 240, 40, TFT_BLACK);
  d.setCursor(3, 18);
  d.print(g_progStep);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setCursor(3, 32);
  d.print(g_progTitle);
  d.setTextColor(TFT_CYAN, TFT_BLACK);
  d.setCursor(3, 46);
  if (total > 4096) d.printf("%s  %lu / %lu KB", stage, (unsigned long)(done / 1024), (unsigned long)(total / 1024));
  else d.print(stage);
  d.drawRect(10, 62, 220, 10, TFT_DARKGREY);
  uint32_t w = total ? (uint32_t)(218ULL * std::min(done, total) / total) : 0;
  d.fillRect(11, 63, w, 8, TFT_CYAN);
  d.fillRect(11 + w, 63, 218 - w, 8, TFT_BLACK);
  d.fillRect(0, 76, 240, 24, TFT_BLACK);
  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.setCursor(3, 76);
  if (WiFi.status() == WL_CONNECTED) d.printf("Wi-Fi %d dBm  ", (int)WiFi.RSSI());
  d.print(ghupdate::memStr());
  d.setTextColor(TFT_DARKGREY, TFT_BLACK);
  d.setCursor(3, 90);
  d.print(ghupdate::cancel ? "cancelando...                 " : "nao desligue nada   DEL cancela");
}

static void drawProgress(const char *stage, uint32_t done, uint32_t total) {
  static uint32_t lastDraw = 0;
  if (done < total && millis() - lastDraw < 150) return;
  lastDraw = millis();
  M5Cardputer.update();
  if (M5Cardputer.Keyboard.isPressed() && M5Cardputer.Keyboard.keysState().del) ghupdate::cancel = true;
  if (g_netMode) { drawProgressDirect(stage, done, total); return; }
  canvas.fillSprite(TFT_BLACK);
  drawHeader("ATUALIZAR");
  canvas.setTextColor(TFT_YELLOW);
  canvas.setCursor(3, 18);
  canvas.print(g_progStep);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(3, 32);
  canvas.print(g_progTitle);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(3, 48);
  if (total > 4096) canvas.printf("%s  %lu / %lu KB", stage, (unsigned long)(done / 1024), (unsigned long)(total / 1024));
  else canvas.print(stage);
  canvas.drawRect(10, 62, 220, 10, TFT_DARKGREY);
  if (total) canvas.fillRect(11, 63, (uint32_t)(218ULL * std::min(done, total) / total), 8, TFT_CYAN);
  // velocidade (media dos ultimos ~2 s) e sinal do Wi-Fi
  static uint32_t spT = 0, spD = 0, spKbs = 0;
  if (!strcmp(stage, "baixando")) {
    if (done < spD || millis() - spT > 5000) { spT = millis(); spD = done; spKbs = 0; }
    else if (millis() - spT >= 2000) { spKbs = (done - spD) / (millis() - spT); spT = millis(); spD = done; }
  } else {
    spT = 0;
  }
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(3, 76);
  if (WiFi.status() == WL_CONNECTED) {
    int rs = WiFi.RSSI();
    canvas.printf("Wi-Fi %d dBm%s", rs, rs < -75 ? " (fraco)" : "");
    if (spKbs) canvas.printf("  %lu KB/s", (unsigned long)spKbs);
    if (g_relOk && g_rel.from.length()) canvas.printf("  %s", g_rel.from.c_str());
  }
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, 90);
  canvas.print(ghupdate::cancel ? "cancelando..." : "nao desligue nada   DEL cancela");
  canvas.pushSprite(0, 0);
}

// Wi-Fi do roteador: o monitor e o ESP-NOW param enquanto estiver conectado
// v0.11.1: o ESP-NOW e o monitor param durante a internet (memoria para o TLS
// e o radio livre para o AP); 2 tentativas de associar; Wi-Fi sem economia.
static bool g_enowPaused = false;
static void wifiRelease();
static void netEnter() {
  if (g_netMode) return;
  canvas.deleteSprite();
  g_netMode = true;
  g_netFresh = true;
}
static void netLeave() {
  if (!g_netMode) return;
  g_netMode = false;
  canvas.setColorDepth(16);
  if (!canvas.createSprite(240, 135)) {   // heap picado: 8 bits (32 KB) ainda funciona
    canvas.setColorDepth(8);
    canvas.createSprite(240, 135);
  }
  canvas.setTextSize(1);
}
static bool wifiConnect() {
  if (!g_wSsid.length()) { siMsg("configure a rede (n)", TFT_ORANGE); return false; }
  wifiMonStop();
  netEnter();
  g_enowPaused = g_enowOn;
  if (g_enowOn) enowStop();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  for (int k = 0; k < 2 && WiFi.status() != WL_CONNECTED && !ghupdate::cancel; k++) {
    if (k) { WiFi.disconnect(); delay(500); }
    WiFi.begin(g_wSsid.c_str(), g_wPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000 && !ghupdate::cancel) {
      drawProgress(k ? "conectando no Wi-Fi (2a vez)" : "conectando no Wi-Fi", millis() - t0, 15000);
      delay(100);
    }
  }
  if (WiFi.status() != WL_CONNECTED) {
    int st = WiFi.status();
    siMsg("nao conectou em " + g_wSsid + (st == WL_NO_SSID_AVAIL ? " (rede nao achada)" :
                                          st == WL_CONNECT_FAILED ? " (senha?)" : ""), TFT_RED);
    wifiRelease();
    return false;
  }
  WiFi.setSleep(false);
  return true;
}
static void wifiRelease() {
  WiFi.disconnect();
  netLeave();
  if (g_enowPaused) { g_enowPaused = false; enowStart(g_enowCh); }
  else if (g_enowOn) enowSetCh(g_enowCh);
  if (!g_noProbe) wifiMonStart();
}

static bool checkUpdateConnected() {
  drawProgress("consultando o GitHub", 0, 1);
  String err;
  g_relOk = ghupdate::fetchLatest(g_rel, err);
  if (!g_relOk) siMsg("GitHub: " + err + " (Wi-Fi " + WiFi.RSSI() + " dBm)", TFT_RED);
  return g_relOk;
}

static void checkUpdate() {
  ghupdate::cancel = false;
  g_progStep = "Procurando atualizacao";
  g_progTitle = "";
  if (!wifiConnect()) return;
  bool ok = checkUpdateConnected();
  wifiRelease();
  if (!ok) return;
  if (g_rel.version == APP_VER) siMsg("ja esta na ultima: v" + g_rel.version, TFT_GREEN);
  else siMsg("nova: v" + g_rel.version + "  ENTER atualiza tudo", TFT_YELLOW);
}

// baixa os arquivos que faltam ou mudaram (o que ja esta no SD com o hash certo fica)
static bool fetchFiles(bool card, String &err) {
  SD.mkdir("/firmwares");
  SD.mkdir("/zigbee/c6");
  struct Item { const char *asset; const char *path; const char *title; } items[] = {
    {ASSET_C6, C6_PROBE_FILE, "C6 sonda (cabo)"},
    {ASSET_C6_APP, C6_PROBE_APP_FILE, "C6 sonda (sem fio)"},
    {ASSET_ROUTER, C6_ROUTER_FILE, "C6 ZigRouter"},
    {ASSET_CARD, CARD_FILE, "Cardputer"},
  };
  for (auto &it : items) {
    if (!card && it.path == CARD_FILE) continue;
    const ghupdate::Asset *a = ghupdate::findAsset(g_rel, it.asset);
    if (!a || !a->sha.length()) { err = String(it.title) + ": falta na release"; return false; }
    const String &want = a->sha;
    g_progTitle = it.title;
    if (SD.exists(it.path) && ghupdate::fileSha(it.path, drawProgress) == want) continue;   // ja baixado
    String e;
    if (!ghupdate::download(*a, it.path, drawProgress, e)) { err = String(it.title) + ": " + e; return false; }
  }
  return true;
}

// procura a ROM do C6 nos 4 pares de pinos (ou so no par que ja funciona)
static bool c6Sync(espflash::Flasher &fl, uint32_t ms) {
  const int pairs[][2] = {{15, 13}, {13, 15}, {1, 2}, {2, 1}};
  uint32_t t0 = millis();
  while (millis() - t0 < ms && !ghupdate::cancel) {
    for (auto &p : pairs) {
      if (g_linkRx >= 0 && (p[0] != g_linkRx || p[1] != g_linkTx)) continue;
      Link.end();
      Link.setRxBufferSize(2048);
      Link.begin(115200, SERIAL_8N1, p[0], p[1]);
      drawProgress("procurando a ROM do C6", millis() - t0, ms);
      if (fl.sync(1200)) { g_linkRx = p[0]; g_linkTx = p[1]; return true; }
    }
  }
  return false;
}

// O C6 pelo ESP-NOW: pacote "ZF2" 'F' op off32 dados (ver c6-probe).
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

// mantem o link vivo enquanto uma operacao longa espera (ESP-NOW, KA)
static void pumpLink() {
  pollLink();
  enowCmdTick();
  enowLinkTick();
  static uint32_t ka = 0;
  if (millis() - ka > 3000) { ka = millis(); linkSend("KA"); }
}
static void waitCmds(uint32_t ms) {
  uint32_t t = millis();
  while ((g_cmdBusy || !g_cmdQ.empty()) && millis() - t < ms) { enowCmdTick(); delay(5); }
}

// manda uma imagem de app para o outro slot da sonda (ela confere no fim)
static bool sendAppEnow(const char *path, String &err) {
  File f = SD.open(path);
  if (!f) { err = String("falta ") + path; return false; }
  uint32_t size = f.size();
  waitCmds(4000);
  drawProgress("a sonda apaga o outro slot", 0, 1);
  bool ok = fwXfer('B', size, nullptr, 0, 150, 45000);
  if (!ok) err = "C6 nao respondeu";
  else if (g_fwAckSt == 5) { ok = false; err = "sonda ocupada por outro controlador"; }
  else if (g_fwAckSt) { ok = false; err = "C6 sem o outro slot (grave pelo cabo)"; }
  static uint8_t buf[240];
  uint32_t off = 0, k = 0;
  int stall = 0;
  while (ok && off < size) {
    if (ghupdate::cancel) { ok = false; err = "cancelado"; break; }
    f.seek(off);
    int n = f.read(buf, std::min<uint32_t>(sizeof(buf), size - off));
    if (n <= 0) { ok = false; err = "erro lendo o SD"; break; }
    if (!fwXfer('D', off, buf, n, 40, 4000)) { ok = false; err = "C6 parou de responder em " + String(off / 1024) + " KB"; break; }
    if (g_fwAckSt == 5) { ok = false; err = "sonda ocupada por outro controlador"; break; }
    if (g_fwAckSt) { ok = false; err = "C6: erro gravando (" + String(g_fwAckSt) + ")"; break; }
    uint32_t nx = g_fwAckOff;
    if (nx == off || nx > size) {
      if (++stall > 60) { ok = false; err = "C6 nao avanca em " + String(off / 1024) + " KB"; }
      continue;
    }
    stall = 0;
    off = nx;
    if (++k % 16 == 0 || off == size) drawProgress("enviando pelo ar", off, size);
  }
  f.close();
  if (ok) {
    drawProgress("o C6 confere a imagem", size, size);
    ok = fwXfer('E', size, nullptr, 0, 300, 15000);
    if (!ok) err = "C6 nao confirmou o fim";
    else if (g_fwAckSt) { ok = false; err = g_fwAckSt == 4 ? "imagem recusada pelo C6" : "C6 status " + String(g_fwAckSt); }
  }
  if (!ok) fwSend('X', 0, nullptr, 0);
  return ok;
}

// espera a sonda voltar (depois de reiniciar) numa versao
static bool waitProbe(const String &ver, uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms && !ghupdate::cancel) {
    pumpLink();
    if (!g_isRouter && g_probeVer == ver && millis() - g_lastHb < 3000) return true;
    drawProgress("esperando o C6 reiniciar", millis() - t0, ms);
    delay(20);
  }
  return false;
}

// Sonda e router juntos. Retorna true se gravou (ou ja estava em dia).
static bool installC6(String &err) {
  String nv = g_rel.version;
  if (g_transport == T_ENOW) {
    if (verNum(g_probeVer) < 906) { err = "sonda v" + g_probeVer + " antiga: grave 1 vez pelo cabo ou Chrome"; return false; }
    if (c6ProbeVer() != nv) {
      g_progTitle = "1/2 sonda nova (sem fio)";
      if (!sendAppEnow(C6_PROBE_APP_FILE, err)) { err = "sonda: " + err; return false; }
      linkSend(verNum(g_probeVer) >= 911 ? "APP NEXT" : "APP ROUTER");   // liga o slot recem-gravado
      waitCmds(4000);
      if (!waitProbe(nv, 60000)) { err = "a sonda nova nao voltou (veja o LED do C6)"; return false; }
    }
    g_progTitle = "2/2 ZigRouter (sem fio)";
    if (!sendAppEnow(C6_ROUTER_FILE, err)) { err = "router: " + err; return false; }
    linkSend("APP");
    return true;
  }
  // cabo: pela ROM do C6
  File fp = SD.open(C6_PROBE_FILE), fr = SD.open(C6_ROUTER_FILE);
  if (!fp || !fr) { err = "falta o arquivo do C6 no SD"; return false; }
  if (g_transport != T_NONE && millis() - g_lastHb < 5000) { linkSend("DL"); delay(400); }
  espflash::Flasher fl(Link);
  g_progTitle = "C6 pelo cabo";
  bool ok = c6Sync(fl, 20000);
  if (ok) ok = fl.changeBaud(460800);
  if (ok) ok = fl.attach();
  if (ok) ok = fl.setParams(4 * 1024 * 1024);
  if (ok) { g_progTitle = "1/2 sonda (cabo)"; ok = fl.flashFile(fp, 0, drawProgress); }
  if (ok) { g_progTitle = "2/2 ZigRouter (cabo)"; ok = fl.flashFile(fr, C6_ROUTER_OFFSET, drawProgress); }
  fp.close();
  fr.close();
  if (ok) fl.reboot();
  if (!ok) err = ghupdate::cancel ? String("cancelado") : fl.err.length() ? fl.err : String("C6 nao entrou na gravacao");
  Link.end();
  g_linkOk = false;   // o Cardputer procura o C6 de novo
  return ok;
}

// o outro slot de app esta livre para o proprio Cardputer? (nao apaga o Launcher)
static bool selfSlot(const esp_partition_t **out, String &why) {
  const esp_partition_t *run = esp_ota_get_running_partition();
  const esp_partition_t *nx = esp_ota_get_next_update_partition(NULL);
  if (!nx || nx == run) { why = "sem 2o slot (rodando pelo Launcher)"; return false; }
  esp_app_desc_t d;
  if (esp_ota_get_partition_description(nx, &d) == ESP_OK &&
      strcmp(d.project_name, esp_app_get_description()->project_name) != 0) {
    why = String("o outro slot tem '") + d.project_name + "'";
    return false;
  }
  *out = nx;
  return true;
}

static bool selfUpdate(String &err) {
  File f = SD.open(CARD_FILE);
  if (!f) { err = "falta o arquivo"; return false; }
  uint32_t size = f.size();
  g_progTitle = "Cardputer";
  if (!Update.begin(size, U_FLASH)) { err = String("Update: ") + Update.errorString(); f.close(); return false; }
  static uint8_t buf[4096];
  uint32_t done = 0;
  int n;
  while ((n = f.read(buf, sizeof(buf))) > 0) {
    if (Update.write(buf, n) != (size_t)n) { err = String("gravando: ") + Update.errorString(); break; }
    done += n;
    drawProgress("gravando o app novo", done, size);
  }
  f.close();
  if (done != size) { Update.abort(); if (!err.length()) err = "erro lendo o SD"; return false; }
  if (!Update.end(true)) { err = String("conferindo: ") + Update.errorString(); return false; }
  return true;
}

// ENTER: tudo de uma vez. c: so o C6.
static void updateAll(bool onlyC6) {
  ghupdate::cancel = false;
  if (!g_sdOk) { siMsg("sem SD", TFT_RED); return; }
  g_progStep = onlyC6 ? "Atualizando o C6" : "Atualizando tudo";
  g_progTitle = "";
  String err;
  if (!wifiConnect()) return;
  bool ok = checkUpdateConnected();
  String nv = g_rel.version;
  bool c6On = g_transport != T_NONE && millis() - g_lastHb < 5000;
  bool cardNew = !onlyC6 && ok && nv != APP_VER;
  bool c6New = ok && (!c6On || c6ProbeVer() != nv || c6RouterVer() != nv);
  if (ok) ok = fetchFiles(cardNew, err);
  wifiRelease();
  if (!ok) { if (err.length()) siMsg(err, TFT_RED); beep(700, 300); return; }

  String done;
  // C6 primeiro (o Cardputer reinicia no fim)
  if (c6New) {
    if (c6On || onlyC6) {
      if (!installC6(err)) {
        siMsg("C6 falhou: " + err, TFT_RED);
        beep(700, 300);
        return;
      }
      done += "C6 ok. ";
    } else {
      done += "C6 nao conectado (c grava depois). ";
    }
  } else {
    done += "C6 em dia. ";
  }
  if (cardNew) {
    const esp_partition_t *slot;
    String why;
    if (!selfSlot(&slot, why)) {
      siMsg(done + "Cardputer: " + why + ". Instale /firmwares/zigbee-field.bin pelo Launcher", TFT_ORANGE);
      beep(700, 300);
      return;
    }
    g_progStep = "Atualizando o Cardputer";
    if (!selfUpdate(err)) { siMsg(done + "Cardputer falhou: " + err, TFT_RED); beep(700, 300); return; }
    beep(2400, 80); delay(90); beep(3000, 120);
    String fim = "pronto, reiniciando na v" + nv;
    drawProgress(fim.c_str(), 1, 1);
    delay(1500);
    ESP.restart();
  }
  siMsg(done + (onlyC6 ? "" : "Cardputer em dia."), TFT_GREEN);
  beep(2400, 80); delay(90); beep(3000, 120);
}

static void sistOpenWifiList() {
  g_progStep = "Procurando redes Wi-Fi";
  g_progTitle = "";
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
  drawHeader("ATUALIZAR");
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
  String nv = g_relOk ? g_rel.version : String("");
  auto line = [&](int y, const char *what, const String &cur) {
    canvas.setCursor(3, y);
    bool fresh = nv.length() && cur == nv;
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.print(what);
    canvas.setTextColor(!nv.length() ? TFT_LIGHTGREY : fresh ? TFT_GREEN : TFT_YELLOW);
    canvas.print(cur.length() ? cur : String("--"));
    if (nv.length() && !fresh) canvas.printf(" -> %s", nv.c_str());
  };
  line(15, "Cardputer  ", String(APP_VER));
  bool c6On = g_transport != T_NONE && millis() - g_lastHb < 5000;
  line(25, "C6 sonda   ", c6On ? c6ProbeVer() : String("(sem C6)"));
  line(35, "C6 router  ", c6On ? c6RouterVer() : String(""));
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, 46);
  canvas.printf("Wi-Fi %s  C6 por %s", g_wSsid.length() ? g_wSsid.c_str() : "(n configura)",
                g_transport == T_ENOW ? "ESP-NOW" : g_transport == T_UART ? "cabo" : "-");
  canvas.setTextColor(g_siMsgColor);
  canvas.setCursor(3, 60);
  canvas.print(g_siMsg);
  drawFooter("ENTER atualiza tudo  u procura  c C6  n rede  a app");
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
      ghupdate::cancel = false;
      g_progStep = "Testando a rede";
      g_progTitle = "";
      if (wifiConnect()) { wifiRelease(); saveWifi(); siMsg("Wi-Fi ok e salvo", TFT_GREEN); }
      g_si = SI_MENU;
    }
    return;
  }
  if (ks.enter) { updateAll(false); return; }
  for (char c : ks.word) {
    if (c == 'n') sistOpenWifiList();
    else if (c == 'u') checkUpdate();
    else if (c == 'c') updateAll(true);
    else if (c == 'a') {
      if (g_transport == T_NONE) { siMsg("C6 nao conectado", TFT_RED); continue; }
      bool router = g_c6App.startsWith("router") || g_isRouter;
      linkSend(router ? "APP PROBE" : "APP ROUTER");
      siMsg(router ? "pedindo: voltar para a sonda" : "pedindo: trocar para o router", TFT_YELLOW);
    }
  }
}

// abrir a tela procura a release uma vez por sessao (se o Wi-Fi esta configurado)
static void sistOnOpen() {
  if (g_siChecked || !g_wSsid.length()) return;
  g_siChecked = true;
  checkUpdate();
  if (g_transport != T_NONE) linkSend("APP");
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

// ------------------------------------------------------- Redes A x B (v0.11)
// Um 2o coordenador (rede B) vai dividir a rede de Araruama. Em cada ponto a
// sonda compara as duas redes do ponto de vista de quem esta ali: CMP a b =
// beacon request + ED em cada canal (~1,2 s fora do canal A), 8 rodadas a
// cada 3 s. O core da a nota de cada rede e o veredito (migra / fica /
// depois / sem B) para router (na tomada) e para bateria (precisa de pai com
// vaga). Grava redes.csv (1 linha por medicao) e redes_disp.csv (cada
// dispositivo da rede A do comodo do ponto, pelo "[Comodo]" do devices.csv).
enum RdState { RD_LIST, RD_CAP, RD_RES };
static RdState g_rd = RD_LIST;
static int g_rdSel = 0, g_rdPage = 0, g_rdSent = 0;
static uint32_t g_rdT0 = 0;
static String g_rdLoc;
static zp_dual_res_t g_rdRes;
struct RdLast { String loc; int sa, sb; String vr, ve; bool part; };
static std::vector<RdLast> g_rdLast;   // ultima medicao valida por ponto (redes.csv)
static const uint32_t RD_STEP_MS = 3000;

static RdLast *rdFind(const String &loc) {
  for (auto &r : g_rdLast) if (r.loc.equalsIgnoreCase(loc)) return &r;
  return nullptr;
}

static void loadRedes() {
  g_rdLast.clear();
  if (!g_sdOk) return;
  File f = SD.open("/zigbee/redes.csv");
  if (!f) return;
  String hdr = f.readStringUntil('\n');
  int cLoc = colOf(hdr, "location"), cQ = colOf(hdr, "quality"), cA = colOf(hdr, "score_a"),
      cB = colOf(hdr, "score_b"), cVr = colOf(hdr, "v_router"), cVe = colOf(hdr, "v_end");
  if (cLoc < 0 || cA < 0 || cB < 0 || cVr < 0 || cVe < 0) { f.close(); return; }
  char buf[400];
  char *fl[60];
  while (f.available()) {
    int n = f.readBytesUntil('\n', buf, sizeof(buf) - 1);
    buf[n] = 0;
    if (n && buf[n - 1] == '\r') buf[n - 1] = 0;
    int nf = splitCsv(buf, fl, 60);
    if (nf <= cVe || nf <= cLoc) continue;
    const char *q = cQ >= 0 && nf > cQ ? fl[cQ] : "";
    if (!strcmp(q, "invalida")) continue;
    RdLast *r = rdFind(fl[cLoc]);
    if (!r) { g_rdLast.push_back({String(fl[cLoc]), 0, 0, "", "", false}); r = &g_rdLast.back(); }
    r->sa = atoi(fl[cA]);
    r->sb = atoi(fl[cB]);
    r->vr = fl[cVr];
    r->ve = fl[cVe];
    r->part = !strcmp(q, "parcial");
  }
  f.close();
}

static uint16_t verdictColor(int v) {
  return v == ZP_V_MIGRATE ? (uint16_t)TFT_GREEN : v == ZP_V_STAY ? (uint16_t)TFT_LIGHTGREY
                           : v == ZP_V_LATER ? (uint16_t)TFT_YELLOW : (uint16_t)TFT_RED;
}
static uint16_t verdictColorS(const String &v) {
  return v == "migra" ? (uint16_t)TFT_GREEN : v == "fica" ? (uint16_t)TFT_LIGHTGREY
                      : v == "depois" ? (uint16_t)TFT_YELLOW : (uint16_t)TFT_RED;
}

static void rdOpen() {
  loadPontos();
  loadRedes();
  g_rd = RD_LIST;
}

static void rdStart(const String &loc) {
  if (g_transport == T_NONE || g_isRouter) { setStatus("precisa da sonda conectada"); return; }
  if (verNum(g_probeVer) < 1100) { setStatus("sonda < 0.11: atualize o C6", 4000); return; }
  if (g_ch2 < 11) { setStatus("rede B? s procura ou channel2= no config", 5000); return; }
  g_rdLoc = loc;
  zp_dual_start(&g_z, g_channel, g_pan, g_ch2, g_pan2);
  g_rdT0 = millis();
  g_rdSent = 0;
  g_rdPage = 0;
  g_rd = RD_CAP;
  beep(1800, 80);
}

static void rdDispRow(const char *row, void *) {
  appendLine("/zigbee/redes_disp.csv", ZP_REDES_DISP_HDR, String(row));
}

static void rdFinish() {
  zp_dual_finish(&g_z, &g_rdRes);
  if (!g_pan2Set && g_z.dual_pan[1] != 0xffff) g_pan2 = g_z.dual_pan[1];   // aprendeu a PAN de B
  g_point++;
  if (g_sdOk) {
    if (!g_hostId.length()) {
      uint8_t mac[6];
      esp_read_mac(mac, ESP_MAC_WIFI_STA);
      char b[24];
      snprintf(b, sizeof(b), "cardputer-%02x%02x%02x", mac[3], mac[4], mac[5]);
      g_hostId = b;
    }
    char cap[20], probe[12] = "";
    snprintf(cap, sizeof(cap), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
    if (g_transport == T_ENOW && g_c6macOk)
      snprintf(probe, sizeof(probe), "%02x%02x%02x", g_c6mac[3], g_c6mac[4], g_c6mac[5]);
    zp_meta_t m = {g_session, g_point, g_rdLoc.c_str(), millis(), g_baseline,
                   g_transport == T_ENOW ? "enow" : "cabo", cap, g_hostId.c_str(), APP_VER, probe, ""};
    char row[600];
    zp_redes_csv(&g_z, &g_rdRes, &m, row, sizeof(row));
    if (!appendLine("/zigbee/redes.csv", ZP_REDES_HDR, String(row)))
      setStatus("ERRO gravando redes.csv (SD cheio/solto?)", 6000);
    else if (g_rdRes.quality != ZP_Q_INVALID)
      zp_redes_disp_csv(&g_z, &g_rdRes, &m, rdDispRow, nullptr);
  }
  loadRedes();
  g_rd = RD_RES;
  if (g_rdRes.v_router == ZP_V_MIGRATE) { beep(2400, 80); delay(90); beep(3000, 120); }
  else beep(1500, 120);
}

static void redesTick() {
  if (g_scr != SCR_REDES || g_rd != RD_CAP) return;
  uint32_t el = millis() - g_rdT0;
  if (g_rdSent < ZP_DUAL_ROUNDS && el >= g_rdSent * RD_STEP_MS + 500) {
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "CMP %d %d", g_channel, g_ch2);
    linkSend(cmd);
    g_rdSent++;
  }
  uint32_t end = ZP_DUAL_ROUNDS * RD_STEP_MS;
  if (el >= end && (g_z.dual_rounds >= ZP_DUAL_ROUNDS || el >= end + 4000)) rdFinish();
}

static void rdNetCol(int x, int k, const zp_dual_net_t &t) {
  int y = 26;
  canvas.setTextColor(k ? TFT_CYAN : TFT_ORANGE);
  canvas.setCursor(x, y);
  canvas.printf("%s ch%d %04x", k ? "B" : "A", g_z.dual_ch[k], g_z.dual_pan[k]);
  y += 11;
  canvas.setTextColor(scoreColor(t.score));
  canvas.setCursor(x, y);
  canvas.printf("nota %d %s", t.score, t.routers ? scoreText(t.score) : "-");
  y += 10;
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(x, y);
  canvas.printf("routers %d (%d bons)", t.routers, t.good);
  y += 10;
  canvas.setCursor(x, y);
  if (t.best > -127) {
    char lb[24] = "";
    for (int i = 0; i < g_z.ndr; i++)
      if (g_z.dr[i].net == k && g_z.dr[i].src == t.best_src) {
        char tmp[24];
        snprintf(lb, sizeof(lb), "%s", zp_dual_label(&g_z, &g_z.dr[i], tmp));
      }
    canvas.setTextColor(rssiColor(t.best));
    canvas.printf("%d %.12s", t.best, lb);
  } else {
    canvas.print("nada ouvido");
  }
  y += 10;
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(x, y);
  if (t.coord > -127) canvas.printf("coord %d", t.coord);
  else canvas.print("coord -");
  if (t.best_depth >= 0) canvas.printf(" prof %d", t.best_depth);
  y += 10;
  canvas.setCursor(x, y);
  canvas.printf("vaga ED %d", t.edcap);
  y += 10;
  canvas.setCursor(x, y);
  if (t.ed_n) {
    canvas.setTextColor(t.interf >= 50 ? TFT_RED : t.interf >= 25 ? TFT_YELLOW : TFT_LIGHTGREY);
    canvas.printf("energia %d %s", t.ed_p50, zp_interf_text(t.interf));
  } else {
    canvas.print("energia ?");
  }
}

static void drawRedes() {
  drawHeader("REDES A x B");
  if (g_rd == RD_LIST) {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 15);
    if (g_ch2 >= 11) canvas.printf("A ch%d %04x  B ch%d %s", g_channel, g_pan, g_ch2,
                                   g_pan2 != 0xffff ? String((unsigned)g_pan2, HEX).c_str() : "?");
    else canvas.print("rede B desconhecida: s procura");
    canvas.setCursor(168, 15);
    canvas.print("A  B  rt");
    if (g_rdSel >= (int)g_pt.size()) g_rdSel = std::max(0, (int)g_pt.size() - 1);
    int first = std::max(0, std::min(g_rdSel - 3, (int)g_pt.size() - 9));
    int y = 26;
    for (int k = first; k < (int)g_pt.size() && y < 116; k++, y += 10) {
      bool sel = k == g_rdSel;
      if (sel) canvas.fillRect(0, y - 1, 240, 10, 0x2124);
      canvas.setTextColor(sel ? TFT_CYAN : TFT_LIGHTGREY);
      canvas.setCursor(3, y);
      canvas.print(g_pt[k].loc.substring(0, 26));
      RdLast *r = rdFind(g_pt[k].loc);
      if (!r) continue;
      canvas.setTextColor(scoreColor(r->sa));
      canvas.setCursor(162, y);
      canvas.printf("%3d", r->sa);
      canvas.setTextColor(scoreColor(r->sb));
      canvas.setCursor(182, y);
      canvas.printf("%3d%s", r->sb, r->part ? "~" : "");
      canvas.setTextColor(verdictColorS(r->vr));
      canvas.setCursor(206, y);
      canvas.print(r->vr.substring(0, 5));
    }
    if (g_pt.empty()) {
      canvas.setTextColor(TFT_DARKGREY);
      canvas.setCursor(3, 30);
      canvas.print("nenhum ponto (points.txt)");
    }
    drawFooter("ENTER mede  s acha B  ` volta");
    return;
  }
  if (g_rd == RD_CAP) {
    uint32_t el = millis() - g_rdT0, tot = ZP_DUAL_ROUNDS * RD_STEP_MS;
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(3, 18);
    canvas.printf("%s", g_rdLoc.substring(0, 36).c_str());
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, 32);
    canvas.printf("comparando A ch%d x B ch%d", g_channel, g_ch2);
    canvas.setCursor(3, 44);
    canvas.printf("rodadas %d/%d", g_z.dual_rounds, ZP_DUAL_ROUNDS);
    int na = 0, nb = 0;
    for (int i = 0; i < g_z.ndr; i++) (g_z.dr[i].net ? nb : na)++;
    canvas.setCursor(3, 56);
    canvas.printf("routers ouvidos A %d  B %d", na, nb);
    canvas.drawRect(3, 72, 234, 8, TFT_DARKGREY);
    canvas.fillRect(4, 73, (232 * std::min(el, tot)) / tot, 6, UI_ACCENT);
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, 88);
    canvas.print("fique parado, Cardputer na altura");
    canvas.setCursor(3, 98);
    canvas.print("do dispositivo");
    drawFooter("` cancela");
    return;
  }
  const zp_dual_res_t &r = g_rdRes;
  if (g_rdPage == 0) {
    rdNetCol(3, 0, r.net[0]);
    rdNetCol(122, 1, r.net[1]);
    canvas.drawFastVLine(119, 24, 74, 0x2945);
    canvas.setCursor(3, 100);
    if (r.quality == ZP_Q_INVALID) {
      canvas.setTextColor(TFT_RED);
      canvas.printf("INVALIDA (%s): mede de novo", r.why);
    } else {
      canvas.setTextColor(verdictColor(r.v_router));
      canvas.printf("router: %s", zp_verdict_text(r.v_router));
      canvas.setTextColor(verdictColor(r.v_end));
      canvas.printf("  bateria: %s", zp_verdict_text(r.v_end));
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.setCursor(3, 110);
      canvas.printf("%s%s%s", r.vwhy, r.quality == ZP_Q_PARTIAL ? " ~" : "",
                    r.a_thin && r.v_router == ZP_V_MIGRATE ? " | A fica fraca aqui" : "");
    }
    drawFooter("/ dispositivos e routers  ` volta");
    return;
  }
  // pagina 2: dispositivos da rede A neste comodo + routers ouvidos
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, 15);
  canvas.print("dispositivos do comodo (rede A)");
  int y = 25, nd = 0;
  for (int i = 0; i < g_z.nreg && y < 70; i++) {
    const zp_reg_t &d = g_reg[i];
    if (d.net || d.type == 'C' || !zp_room_in_point(d.room, g_rdLoc.c_str())) continue;
    int v = d.type == 'E' ? r.v_end : r.v_router;
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(3, y);
    canvas.printf("%c %.24s", d.type, d.label);
    canvas.setTextColor(verdictColor(v));
    canvas.setCursor(190, y);
    canvas.print(zp_verdict_text(v));
    y += 10;
    nd++;
  }
  if (!nd) {
    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(3, y);
    canvas.print("nenhum ([Comodo] no devices.csv)");
    y += 10;
  }
  // routers ouvidos, mais fortes primeiro
  int idx[ZP_DUAL_MAX], n = 0;
  for (int i = 0; i < g_z.ndr; i++) if (g_z.dr[i].n) idx[n++] = i;
  std::sort(idx, idx + n, [](int a, int b) {
    return g_z.dr[a].sum / g_z.dr[a].n > g_z.dr[b].sum / g_z.dr[b].n;
  });
  y = std::max(y + 2, 74);
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(3, y);
  canvas.print("routers ouvidos (rede, RSSI, prof)");
  y += 10;
  for (int k = 0; k < n && y < 122; k++, y += 10) {
    const zp_dual_r_t &d = g_z.dr[idx[k]];
    char tmp[24];
    int m = d.sum / d.n;
    canvas.setTextColor(d.net ? TFT_CYAN : TFT_ORANGE);
    canvas.setCursor(3, y);
    canvas.print(d.net ? "B" : "A");
    canvas.setTextColor(rssiColor(m));
    canvas.setCursor(14, y);
    canvas.printf("%4d", m);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(44, y);
    canvas.printf("%.20s p%d%s", zp_dual_label(&g_z, &d, tmp), d.depth, d.edcap ? "" : " cheio");
  }
  drawFooter("/ volta ao resumo  ` lista");
}

static void redesKeys(Keyboard_Class::KeysState &ks) {
  if (g_rd == RD_LIST) {
    for (char c : ks.word) {
      if (c == ';') g_rdSel = std::max(0, g_rdSel - 1);
      else if (c == '.') g_rdSel = std::min(g_rdSel + 1, std::max(0, (int)g_pt.size() - 1));
      else if (c == 's') {
        if (g_transport == T_NONE || g_isRouter) { setStatus("precisa da sonda conectada"); return; }
        runScan();
        if (g_ch2 >= 11) setStatus(String("rede B: canal ") + g_ch2 + " PAN " + String((unsigned)g_pan2, HEX), 5000);
        else setStatus("so achei uma rede (B ligada?)", 5000);
      }
    }
    if ((ks.enter || std::find(ks.word.begin(), ks.word.end(), '/') != ks.word.end()) && !g_pt.empty())
      rdStart(g_pt[g_rdSel].loc);
    return;
  }
  if (g_rd == RD_RES) {
    for (char c : ks.word) if (c == '/' || c == ',') g_rdPage ^= 1;
    if (ks.enter) {   // proximo ponto
      for (int i = 0; i < (int)g_pt.size(); i++)
        if (g_pt[i].loc.equalsIgnoreCase(g_rdLoc)) {
          g_rdSel = std::min(i + (g_rdRes.quality == ZP_Q_INVALID ? 0 : 1), (int)g_pt.size() - 1);
          break;
        }
      g_rd = RD_LIST;
    }
  }
}

enum MenuId { MENU_MAIN, MENU_SYS };
static MenuId g_menu = MENU_MAIN;
static int g_menuSel[2] = {0, 0};
static int g_menuTop[2] = {0, 0};
static const int MENU_ROWS = 5, MENU_H = 21, MENU_Y = 17;

struct MenuRow { char icon; const char *title; String sub; uint16_t subColor; };

static int liveCount() {
  int n = 0;
  uint32_t now = millis();
  for (int i = 0; i < g_nh; i++) if (now - g_h[i].last_ms < 60000 && g_h[i].rn) n++;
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
    r.push_back({'a', "Redes A x B", g_ch2 >= 11 ? String("B ch") + g_ch2 : String("B ?"), TFT_LIGHTGREY});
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
    case 'a':   // duas redes: dois circulos
      canvas.drawCircle(cx - 3, cy, 5, c); canvas.drawCircle(cx + 3, cy, 5, c); break;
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
    drawFooter(g_menu == MENU_MAIN ? "; . escolhe  ENTER abre  1-6 atalho" : "; . escolhe  ENTER abre  ` volta");
}

static void menuOpen(int i) {
  beep(1800, 15);
  if (g_menu == MENU_MAIN) {
    switch (i) {
      case 0: loadPontos(); g_scr = SCR_PONTOS; break;
      case 1: g_scr = SCR_LIVE; break;
      case 2: g_scr = SCR_ROUTER; if (g_isRouter) linkSend("NBR"); break;
      case 3: g_scr = SCR_SURVEY; break;
      case 4: g_scr = SCR_REDES; rdOpen(); break;
      case 5: g_menu = MENU_SYS; break;
    }
    return;
  }
  switch (i) {
    case 0: g_scr = SCR_SIST; sistOnOpen(); break;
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
    case SCR_REDES:
      if (g_rd == RD_CAP) { g_z.dual = false; g_rd = RD_LIST; setStatus("cancelado"); return; }
      if (g_rd == RD_RES) { g_rd = RD_LIST; return; }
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
  if (g_scr == SCR_REDES) { redesKeys(ks); return; }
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
  zp_init(&g_z, 0x238b, 25);   // antes do config.txt (canal/PAN moram no core)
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
  redesTick();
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
    else if (g_scr == SCR_REDES) drawRedes();
    else drawLink();
    canvas.pushSprite(0, 0);
  }
  if (g_rawLog && g_rawFile) {
    static uint32_t lastFlush = 0;
    if (millis() - lastFlush > 2000) { g_rawFile.flush(); lastFlush = millis(); }
  }
}
