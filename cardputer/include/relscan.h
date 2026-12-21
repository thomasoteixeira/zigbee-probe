// Varredura em fluxo do JSON de /releases/latest: le byte a byte e guarda so
// tag_name e, de cada asset, name/size/browser_download_url. Nao monta o JSON
// inteiro na memoria (o S3 sem PSRAM falhava com ~20 KB de resposta + TLS).
// v0.9.7: tokenizador de verdade (strings com escape, profundidade de
// objetos/arrays, espacos em qualquer lugar, campos em qualquer ordem) e
// 'complete' so quando o documento fecha: resposta cortada nao vale.
// Sem Arduino: testavel no PC (tools/relscan_test.cpp).
#pragma once
#include <string.h>
#include <stdint.h>

struct RelScan {
  typedef void (*AssetFn)(void *ctx, const char *name, uint32_t size, const char *url);
  AssetFn onAsset = nullptr;
  void *ctx = nullptr;
  char tag[48] = {0};
  uint32_t bytes = 0;
  uint16_t assets = 0;          // assets completos vistos (nome + url)
  bool complete = false;        // o objeto raiz fechou
  bool bad = false;             // JSON invalido (fecha sem abrir, lixo depois do fim)

  void feed(const uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) put((char)p[i]); }

 private:
  enum { MAXD = 16 };
  bool inStr = false, esc = false, isKey = false, wantVal = false;
  int depth = 0;
  int assetsDepth = -1;         // profundidade de dentro do array "assets"
  char key[32] = {0};
  char sbuf[220];
  size_t sn = 0;
  bool numOn = false;
  uint32_t num = 0;
  // asset em montagem
  char aName[96] = {0}, aUrl[220] = {0};
  uint32_t aSize = 0;
  char open_[MAXD];             // '{' ou '[' por nivel

  bool inAssetObj() const { return assetsDepth >= 0 && depth == assetsDepth + 1 && depth <= MAXD && open_[depth - 1] == '{'; }
  void endNum() {
    if (!numOn) return;
    numOn = false;
    if (inAssetObj() && !strcmp(key, "size")) aSize = num;
  }
  void strDone() {
    sbuf[sn] = 0;
    if (isKey) {
      strncpy(key, sbuf, sizeof(key) - 1);
      key[sizeof(key) - 1] = 0;
      return;
    }
    if (depth == 1 && !strcmp(key, "tag_name") && !tag[0]) { strncpy(tag, sbuf, sizeof(tag) - 1); }
    else if (inAssetObj()) {
      if (!strcmp(key, "name")) { strncpy(aName, sbuf, sizeof(aName) - 1); aName[sizeof(aName) - 1] = 0; }
      else if (!strcmp(key, "browser_download_url")) { strncpy(aUrl, sbuf, sizeof(aUrl) - 1); aUrl[sizeof(aUrl) - 1] = 0; }
    }
    wantVal = false;
  }
  void put(char c) {
    bytes++;
    if (inStr) {
      if (esc) { esc = false; if (sn < sizeof(sbuf) - 1) sbuf[sn++] = c; return; }
      if (c == '\\') { esc = true; return; }
      if (c == '"') { inStr = false; strDone(); return; }
      if (sn < sizeof(sbuf) - 1) sbuf[sn++] = c;
      return;
    }
    if (c == ' ' || c == '\n' || c == '\r' || c == '\t') { endNum(); return; }
    if (complete) { bad = true; return; }
    if (c >= '0' && c <= '9' && wantVal) {
      if (!numOn) { numOn = true; num = 0; }
      num = num * 10 + (uint32_t)(c - '0');
      return;
    }
    endNum();
    switch (c) {
      case '"':
        inStr = true; sn = 0;
        // dentro de objeto e sem ':' antes = chave; em array ou depois de ':' = valor
        isKey = !wantVal && depth > 0 && depth <= MAXD && open_[depth - 1] == '{';
        break;
      case ':': wantVal = true; break;
      case ',': wantVal = depth > 0 && depth <= MAXD && open_[depth - 1] == '['; break;
      case '{': case '[':
        if (c == '[' && depth == 1 && !strcmp(key, "assets")) assetsDepth = depth + 1;
        if (depth < MAXD) open_[depth] = c;
        depth++;
        if (assetsDepth >= 0 && depth == assetsDepth + 1 && c == '{') { aName[0] = aUrl[0] = 0; aSize = 0; }
        wantVal = (c == '[');
        if (c == '{') key[0] = 0;
        break;
      case '}': case ']':
        if (depth <= 0) { bad = true; break; }
        if (c == '}' && inAssetObj() && aName[0] && aUrl[0]) {
          assets++;
          if (onAsset) onAsset(ctx, aName, aSize, aUrl);
        }
        if (c == ']' && depth == assetsDepth) assetsDepth = -2;   // fechou "assets"
        depth--;
        wantVal = false;
        if (depth == 0) complete = true;
        break;
      default:   // true/false/null/sinal de numero: ignorados
        break;
    }
  }
};
