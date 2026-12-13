// TESTE 1: o minimo absoluto. M5Cardputer + tela + teclado. Nada mais.
#include <M5Cardputer.h>
#include "bootdiag.h"

void setup() {
  bd_init();
  bd_mark(1, "M5Cardputer.begin");
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  bd_mark(2, "tela");
  auto &d = M5Cardputer.Display;
  d.setRotation(1);
  d.fillScreen(TFT_BLACK);
  d.setTextColor(TFT_GREEN, TFT_BLACK);
  d.setTextSize(2);
  d.setCursor(4, 4);
  d.println("TESTE 1 OK");
  d.setTextSize(1);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.printf("\nboard=%d  heap=%u\n", (int)M5.getBoard(), (unsigned)ESP.getFreeHeap());
  d.printf("reset=%s  boot anterior morreu no estagio %lu\n", bd_reasonName(bd_reason), (unsigned long)bd_prevStage);
  d.println("\nDigite algo no teclado:");
  bd_mark(100, "setup ok");
}

void loop() {
  M5Cardputer.update();
  if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) {
    auto ks = M5Cardputer.Keyboard.keysState();
    for (char c : ks.word) M5Cardputer.Display.print(c);
  }
  delay(10);
}
