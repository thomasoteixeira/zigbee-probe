// Atualizacao pelo GitHub: le a ultima release do repositorio (publico) e
// baixa os binarios para o SD, conferindo o SHA-256 com o SHA256SUMS.txt
// publicado na mesma release (o hash pega download cortado ou corrompido).
//
// v0.9.11: TLS sem verificar certificado (como ate a v0.9.6; a verificacao da
// v0.9.7 dava erro e nao fazia falta aqui). Download com retomada (Range),
// 4 tentativas, prazo por falta de dados e cancelamento (cancel = true).
#pragma once
#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SD.h>
#include <vector>
#include "mbedtls/sha256.h"
#include "relscan.h"

namespace ghupdate {

static volatile bool cancel = false;   // a tela liga com DEL

static void tls(WiFiClientSecure &cli) {
  cli.setInsecure();
  cli.setHandshakeTimeout(20);
}

static String httpErr(int code) {
  if (code < 0) return String(HTTPClient::errorToString(code));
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

static bool fetchLatestOnce(Release &r, String &err) {
  WiFiClientSecure cli;
  tls(cli);
  HTTPClient http;
  String url = String("https://api.github.com/repos/") + REPO + "/releases/latest";
  if (!http.begin(cli, url)) { err = "nao abriu a URL"; return false; }
  http.addHeader("Accept", "application/vnd.github+json");
  http.setConnectTimeout(10000);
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

static bool fetchLatest(Release &r, String &err) {
  for (int k = 0; k < 3 && !cancel; k++) {
    if (fetchLatestOnce(r, err)) return true;
    delay(1000);
  }
  return false;
}

// arquivo pequeno (SHA256SUMS.txt) para a memoria
static bool fetchTextOnce(const String &url, String &out, String &err) {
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
  if (!out.length()) { err = "resposta vazia"; return false; }
  return true;
}

static bool fetchText(const String &url, String &out, String &err) {
  for (int k = 0; k < 3 && !cancel; k++) {
    if (fetchTextOnce(url, out, err)) return true;
    delay(1000);
  }
  return false;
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

// SHA-256 de um arquivo do SD (hex minusculo); "" se nao abriu
static String fileSha(const char *path, ProgressFn cb = nullptr) {
  File f = SD.open(path);
  if (!f) return "";
  mbedtls_sha256_context sha;
  mbedtls_sha256_init(&sha);
  mbedtls_sha256_starts(&sha, 0);
  static uint8_t buf[4096];
  uint32_t done = 0, total = f.size();
  int n;
  while ((n = f.read(buf, sizeof(buf))) > 0) {
    mbedtls_sha256_update(&sha, buf, n);
    done += n;
    if (cb) cb("conferindo", done, total);
  }
  f.close();
  uint8_t h[32];
  mbedtls_sha256_finish(&sha, h);
  mbedtls_sha256_free(&sha);
  char hex[65];
  for (int i = 0; i < 32; i++) sprintf(hex + 2 * i, "%02x", h[i]);
  return String(hex);
}

// Uma tentativa: continua o .part de onde parou (Range) ou comeca do zero.
// Retorna true quando o arquivo chegou inteiro (tamanho do asset).
static bool fetchPart(const Asset &a, const String &part, ProgressFn cb, String &err) {
  uint32_t have = 0;
  if (SD.exists(part)) { File t = SD.open(part); if (t) { have = t.size(); t.close(); } }
  if (a.size && have >= a.size) { if (have == a.size) return true; SD.remove(part); have = 0; }
  WiFiClientSecure cli;
  tls(cli);
  HTTPClient http;
  if (!http.begin(cli, a.url)) { err = "nao abriu a URL"; return false; }
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setConnectTimeout(10000);
  http.setTimeout(15000);
  if (have) http.addHeader("Range", "bytes=" + String(have) + "-");
  int code = http.GET();
  if (code == 200 && have) { SD.remove(part); have = 0; }   // servidor ignorou o Range
  else if (code != 200 && code != 206) { err = "download respondeu " + httpErr(code); http.end(); return false; }
  File f = SD.open(part, have ? FILE_APPEND : FILE_WRITE);
  if (!f) { err = "nao criou " + part; http.end(); return false; }
  WiFiClient *st = http.getStreamPtr();
  static uint8_t buf[4096];
  uint32_t got = have, last = millis(), total = a.size ? a.size : (uint32_t)std::max(0, http.getSize());
  bool ok = true;
  while (!total || got < total) {
    if (cancel) { err = "cancelado"; ok = false; break; }
    size_t av = st->available();
    if (!av) {
      if (!http.connected()) { err = "conexao caiu em " + String(got / 1024) + " KB"; ok = false; break; }
      if (millis() - last > 12000) { err = "sem dados ha 12 s em " + String(got / 1024) + " KB"; ok = false; break; }
      delay(5);
      continue;
    }
    int n = st->read(buf, std::min(av, sizeof(buf)));
    if (n <= 0) continue;
    if (f.write(buf, n) != (size_t)n) { err = "erro gravando no SD"; ok = false; break; }
    got += n;
    last = millis();
    if (cb) cb("baixando", got, total);
  }
  f.close();
  http.end();
  return ok && (!total || got == total);
}

// Baixa para path+".part" (ate 4 tentativas, retomando), confere tamanho e
// SHA-256 e so entao troca o arquivo. O arquivo anterior fica se falhar.
static bool download(const Asset &a, const char *path, const String &wantSha, ProgressFn cb, String &err) {
  String part = String(path) + ".part";
  SD.remove(part);
  bool ok = false;
  for (int k = 0; k < 4 && !ok && !cancel; k++) {
    if (k) { if (cb) cb("tentando de novo", k, 4); delay(1500); }
    ok = fetchPart(a, part, cb, err);
  }
  if (!ok) { SD.remove(part); return false; }
  if (wantSha.length() && fileSha(part.c_str(), cb) != wantSha) {
    err = "SHA-256 nao confere";
    SD.remove(part);
    return false;
  }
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
