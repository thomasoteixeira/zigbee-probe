// Diagnostico de boot: guarda o ultimo estagio em memoria RTC (sobrevive a
// panic/watchdog) e mostra na proxima inicializacao onde o boot anterior morreu.
#pragma once
#include <Arduino.h>
#include <esp_system.h>
#include <esp_attr.h>
#include <M5Unified.h>

// A M5GFX atual ja aplica a rotacao do Cardputer/ADV na rotacao 0.
// Versoes antigas nao: nelas a tela vem em retrato e precisa de setRotation(1).
static inline void fixRotation(int forced = -1) {
  auto &d = M5.Display;
  if (forced >= 0) { d.setRotation(forced); return; }
  if (d.width() < d.height()) d.setRotation((d.getRotation() + 1) % 4);
}

static RTC_NOINIT_ATTR uint32_t bd_magic;
static RTC_NOINIT_ATTR uint32_t bd_stage;
static RTC_NOINIT_ATTR uint32_t bd_crashes;
static uint32_t bd_prevStage = 0;
static esp_reset_reason_t bd_reason;

static const char *bd_reasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    default: return "outro";
  }
}
static bool bd_wasCrash() {
  return bd_reason == ESP_RST_PANIC || bd_reason == ESP_RST_INT_WDT ||
         bd_reason == ESP_RST_TASK_WDT || bd_reason == ESP_RST_WDT || bd_reason == ESP_RST_BROWNOUT;
}
static void bd_init() {
  bd_reason = esp_reset_reason();
  if (bd_magic != 0x5A1B0071) { bd_magic = 0x5A1B0071; bd_stage = 0; bd_crashes = 0; }
  bd_prevStage = bd_stage;
  if (bd_wasCrash()) bd_crashes++; else bd_crashes = 0;
  bd_stage = 0;
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n[BOOT] reset=%s estagio_anterior=%lu crashes_seguidos=%lu\n",
                bd_reasonName(bd_reason), (unsigned long)bd_prevStage, (unsigned long)bd_crashes);
}
static void bd_mark(uint32_t s, const char *what) {
  bd_stage = s;
  Serial.printf("[BOOT] estagio %lu: %s\n", (unsigned long)s, what);
  Serial.flush();
}
