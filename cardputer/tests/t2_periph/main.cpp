// TESTE 2: liga, um por um, tudo o que o Zigbee Field usa: canvas, SD, UART1
// nos pinos do header e da Grove, Wi-Fi promiscuo. Mostra cada etapa na tela.
#include <M5Cardputer.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include "esp_wifi.h"
#include "bootdiag.h"

static int y = 4;
static void line(uint16_t col, const char *fmt, ...) {
  char b[96];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  M5Cardputer.Display.setTextColor(col, TFT_BLACK);
  M5Cardputer.Display.setCursor(4, y);
  M5Cardputer.Display.print(b);
  y += 10;
  Serial.println(b);
}
static volatile uint32_t pk = 0;
static void IRAM_ATTR cb(void *buf, wifi_promiscuous_pkt_type_t t) { pk++; }
HardwareSerial Link(1);

void setup() {
  bd_init();
  bd_mark(1, "M5Cardputer.begin");
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  M5Cardputer.Display.setRotation(1);
  M5Cardputer.Display.fillScreen(TFT_BLACK);
  M5Cardputer.Display.setTextSize(1);
  line(TFT_CYAN, "TESTE 2  board=%d heap=%u", (int)M5.getBoard(), (unsigned)ESP.getFreeHeap());
  line(bd_wasCrash() ? TFT_RED : TFT_DARKGREY, "reset=%s  morreu antes no estagio %lu", bd_reasonName(bd_reason), (unsigned long)bd_prevStage);

  bd_mark(2, "canvas 240x135 16bit");
  M5Canvas *cv = new M5Canvas(&M5.Display);
  cv->setColorDepth(16);
  bool spr = cv->createSprite(240, 20) != nullptr;
  line(spr ? TFT_GREEN : TFT_RED, "2 canvas: %s  heap=%u", spr ? "ok" : "FALHOU", (unsigned)ESP.getFreeHeap());

  bd_mark(3, "SD");
  SPI.begin(40, 39, 14, 12);
  bool sd = SD.begin(12, SPI, 25000000);
  line(sd ? TFT_GREEN : TFT_YELLOW, "3 SD: %s", sd ? "ok" : "sem cartao (ok p/ teste)");

  bd_mark(4, "UART1 G15/G13");
  Link.setRxBufferSize(8192);
  Link.begin(460800, SERIAL_8N1, 15, 13);
  delay(50);
  Link.end();
  line(TFT_GREEN, "4 UART1 header G15/G13: ok");

  bd_mark(5, "UART1 G1/G2");
  Link.begin(460800, SERIAL_8N1, 1, 2);
  delay(50);
  Link.end();
  line(TFT_GREEN, "5 UART1 Grove G1/G2: ok");

  bd_mark(6, "WiFi promiscuo");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_promiscuous_filter_t f = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(cb);
  esp_err_t e = esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(13, WIFI_SECOND_CHAN_NONE);
  delay(1500);
  line(e == ESP_OK ? TFT_GREEN : TFT_RED, "6 WiFi promiscuo ch13: %s, %lu pacotes", e == ESP_OK ? "ok" : "ERRO", (unsigned long)pk);

  bd_mark(7, "speaker");
  M5Cardputer.Speaker.tone(2000, 80);
  line(TFT_GREEN, "7 speaker: ok");

  bd_mark(100, "setup ok");
  line(TFT_CYAN, "TESTE 2 COMPLETO. heap=%u", (unsigned)ESP.getFreeHeap());
}

void loop() {
  M5Cardputer.update();
  delay(10);
}
