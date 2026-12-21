// Atualizacao pelo GitHub: le a ultima release do repositorio (publico) e
// baixa os binarios para o SD, conferindo o SHA-256 com o SHA256SUMS.txt
// publicado na mesma release.
//
// v0.9.7: TLS com verificacao (raizes em gh_roots.h). Se a GitHub mudar de
// cadeia e a verificacao falhar, "tls_insecure=1" no /zigbee/config.txt
// volta ao modo antigo (sem verificar) ate sair uma versao nova.
#pragma once
#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SD.h>
#include <vector>
#include "mbedtls/sha256.h"
#include "relscan.h"
#include "gh_roots.h"

namespace ghupdate {

static bool insecure = false;   // tls_insecure=1 no config.txt

static void tls(WiFiClientSecure &cli) {
  if (insecure) cli.setInsecure();
  else cli.setCACert(GH_ROOTS);
}

// texto de erro de TLS/conexao (codigo negativo do HTTPClient)
static String httpErr(int code) {
  if (code < 0) return String(HTTPClient::errorToString(code)) + (insecure ? "" : " (certificado? tls_insecure=1 no config.txt)");
  return String(code);
}

static const char *REPO = "thomasoteixeira/zigbee-probe";

struct Asset { String name, url; uint32_t size; };
struct Release { String tag, version; std::vector<Asset> assets; };

typedef void (*ProgressFn)(const char *stage, uint32_t done, uint32_t total);

static const Asset *findAsset(const Release &r, const String &name) {
  for (auto &a : r.assets) if (a.name == name) return &a;
  return nullptr;
}

// /releases/latest -> tag e assets (name, url, size). Le em fluxo (relscan.h):
// montar o JSON inteiro (~20 KB) numa String falhava sem PSRAM.
struct ScanStream : public Stream {
  RelScan scan;
  size_t write(uint8_t c) override { scan.feed(&c, 1); return 1; }
  size_t write(const uint8_t *b, size_t n) override { scan.feed(b, n); return n; }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
};

static void addAsset(void *ctx, const char *name, uint32_t size, const char *url) {
  Release *r = (Release *)ctx;
  if (r->assets.size() < 24) r->assets.push_back({String(name), String(url), size});
}

static bool fetchLatest(Release &r, String &err) {
  WiFiClientSecure cli;
  tls(cli);
  HTTPClient http;
  String url = String("https://api.github.com/repos/") + REPO + "/releases/latest";
  if (!http.begin(cli, url)) { err = "nao abriu a URL"; return false; }
  http.addHeader("Accept", "application/vnd.github+json");
  http.setTimeout(15000);
  int code = http.GET();
  if (code != 200) { err = "GitHub respondeu " + httpErr(code); http.end(); return false; }
  r.assets.clear();
  ScanStream ss;
  ss.scan.onAsset = addAsset;
  ss.scan.ctx = &r;
  int got = http.writeToStream(&ss);
  http.end();
  r.tag = ss.scan.tag;
  if (!r.tag.length()) {
    err = "release sem tag (" + String(ss.scan.bytes) + " B, ret " + String(got) +
          ", heap " + String(ESP.getMaxAllocHeap() / 1024) + " KB)";
    return false;
  }
  int v = r.tag.lastIndexOf('v');
  r.version = v >= 0 ? r.tag.substring(v + 1) : r.tag;
  if (!ss.scan.complete || ss.scan.bad) { err = "resposta cortada (" + String(ss.scan.bytes) + " B)"; return false; }
  if (r.assets.empty()) { err = "release sem arquivos (" + String(ss.scan.bytes) + " B)"; return false; }
  return true;
}

// arquivo pequeno (SHA256SUMS.txt) para a memoria
static bool fetchText(const String &url, String &out, String &err) {
  WiFiClientSecure cli;
  tls(cli);
  HTTPClient http;
  if (!http.begin(cli, url)) { err = "nao abriu a URL"; return false; }
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(15000);
  int code = http.GET();
  if (code != 200) { err = "download respondeu " + httpErr(code); http.end(); return false; }
  out = http.getString();
  http.end();
  return true;
}

// hash esperado de 'name' no SHA256SUMS.txt ("<hash>  <nome>")
static String sumFor(const String &sums, const String &name) {
  int i = 0;
  while (i < (int)sums.length()) {
    int e = sums.indexOf('\n', i);
    if (e < 0) e = sums.length();
    String l = sums.substring(i, e);
    l.trim();
    int sp = l.indexOf(' ');
    if (sp > 0) {
      String fn = l.substring(sp);
      fn.trim();
      if (fn.startsWith("*")) fn = fn.substring(1);
      if (fn == name) { String h = l.substring(0, sp); h.toLowerCase(); return h; }
    }
    i = e + 1;
  }
  return "";
}

// baixa para path+".part" e confere tamanho e SHA-256. Com commit=false deixa o
// .part pronto (o conjunto so e trocado quando todos conferem: commitPart).
static bool download(const Asset &a, const char *path, const String &wantSha, ProgressFn cb, String &err,
                     bool commit = true) {
  WiFiClientSecure cli;
  tls(cli);
  HTTPClient http;
  if (!http.begin(cli, a.url)) { err = "nao abriu a URL"; return false; }
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(20000);
  int code = http.GET();
  if (code != 200) { err = "download respondeu " + httpErr(code); http.end(); return false; }
  int len = http.getSize();
  String part = String(path) + ".part";
  SD.remove(part);
  File f = SD.open(part, FILE_WRITE);
  if (!f) { err = "nao criou " + part; http.end(); return false; }
  mbedtls_sha256_context sha;
  mbedtls_sha256_init(&sha);
  mbedtls_sha256_starts(&sha, 0);
  WiFiClient *st = http.getStreamPtr();
  static uint8_t buf[4096];
  uint32_t got = 0, last = millis(), total = len > 0 ? len : a.size;
  while (http.connected() && (len < 0 || got < (uint32_t)len)) {
    size_t av = st->available();
    if (!av) {
      if (millis() - last > 20000) { err = "download parou"; break; }
      delay(2);
      continue;
    }
    int n = st->readBytes(buf, std::min(av, sizeof(buf)));
    if (n <= 0) continue;
    if (f.write(buf, n) != (size_t)n) { err = "erro gravando no SD"; break; }
    mbedtls_sha256_update(&sha, buf, n);
    got += n;
    last = millis();
    if (cb) cb("baixando", got, total);
  }
  f.close();
  http.end();
  uint8_t h[32];
  mbedtls_sha256_finish(&sha, h);
  mbedtls_sha256_free(&sha);
  if (err.length()) { SD.remove(part); return false; }
  if ((len > 0 && got != (uint32_t)len) || (a.size && got != a.size)) {
    err = "tamanho errado (" + String(got) + ")";
    SD.remove(part);
    return false;
  }
  char hex[65];
  for (int i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02x", h[i]);
  if (wantSha.length() && wantSha != hex) { err = "SHA-256 nao confere"; SD.remove(part); return false; }
  if (!commit) return true;
  SD.remove(path);
  if (!SD.rename(part, path)) { err = "nao renomeou " + part; return false; }
  return true;
}

static bool commitPart(const char *path) {
  String part = String(path) + ".part";
  SD.remove(path);
  return SD.rename(part, path);
}

}  // namespace ghupdate
