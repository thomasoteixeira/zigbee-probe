// Varredura em fluxo do JSON de /releases/latest (v0.9.2): le byte a byte e
// guarda so tag_name e, de cada asset, name/size/browser_download_url. Nao
// monta o JSON inteiro na memoria (o S3 sem PSRAM falhava com ~20 KB de
// resposta + TLS e devolvia texto vazio -> "release sem tag").
// Sem Arduino: testavel no PC.
#pragma once
#include <string.h>
#include <stdint.h>

struct RelScan {
  typedef void (*AssetFn)(void *ctx, const char *name, uint32_t size, const char *url);
  AssetFn onAsset = nullptr;
  void *ctx = nullptr;
  char tag[48] = {0};
  uint32_t bytes = 0;

  void feed(const uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) put((char)p[i]); }

 private:
  enum { K_NONE, K_TAG, K_NAME, K_URL, K_SIZE };
  char tail[28] = {0};          // ultimos caracteres fora de valor
  int key = K_NONE;
  bool esc = false;
  char val[220];
  size_t vn = 0;
  char name[96] = {0};
  uint32_t size = 0;
  bool inAssets = false;

  bool ends(const char *k) {
    size_t l = strlen(k);
    return memcmp(tail + sizeof(tail) - 1 - l, k, l) == 0;
  }
  void push(char c) {
    memmove(tail, tail + 1, sizeof(tail) - 2);
    tail[sizeof(tail) - 2] = c;
    tail[sizeof(tail) - 1] = 0;
  }
  void done() {
    val[vn] = 0;
    if (key == K_TAG) { if (!tag[0]) { strncpy(tag, val, sizeof(tag) - 1); } }
    else if (key == K_NAME) { strncpy(name, val, sizeof(name) - 1); name[sizeof(name) - 1] = 0; }
    else if (key == K_SIZE) { size = (uint32_t)strtoul_(val); }
    else if (key == K_URL) { if (inAssets && name[0] && onAsset) onAsset(ctx, name, size, val); name[0] = 0; size = 0; }
    key = K_NONE; vn = 0; esc = false;
  }
  static unsigned long strtoul_(const char *s) { unsigned long v = 0; while (*s >= '0' && *s <= '9') v = v * 10 + (*s++ - '0'); return v; }
  void put(char c) {
    bytes++;
    if (key == K_SIZE) {
      if (c >= '0' && c <= '9') { if (vn < sizeof(val) - 1) val[vn++] = c; return; }
      done();                    // cai para tratar c normalmente
    } else if (key != K_NONE) {
      if (esc) { esc = false; if (vn < sizeof(val) - 1) val[vn++] = c; return; }
      if (c == '\\') { esc = true; return; }
      if (c == '"') { done(); push('"'); return; }
      if (vn < sizeof(val) - 1) val[vn++] = c;
      return;
    }
    push(c);
    if (ends("\"assets\":[")) inAssets = true;
    else if (ends("\"tag_name\":\"")) key = K_TAG;
    else if (inAssets && ends("\"name\":\"")) key = K_NAME;
    else if (inAssets && ends("\"size\":")) key = K_SIZE;
    else if (ends("\"browser_download_url\":\"")) key = K_URL;
  }
};
