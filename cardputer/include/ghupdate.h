// Atualizacao pelo GitHub: le a ultima release do repositorio (publico) e
// baixa os binarios para o SD, conferindo o SHA-256 com o SHA256SUMS.txt
// publicado na mesma release (o hash pega download cortado ou corrompido).
//
// v0.11.1: manifest.txt + raw.githubusercontent.com (ver abaixo).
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

namespace ghupdate {

static volatile bool cancel = false;   // a tela liga com DEL

static const char *REPO = "thomasoteixeira/zigbee-probe";

// v0.11.1: sem a API do GitHub. O CI publica um manifest.txt pequeno (versao +
// SHA-256 + tamanho de cada arquivo) no branch "builds" e na release. Os
// arquivos vem do raw.githubusercontent.com (CDN, sem redirecionamento, aceita
// Range), numa pasta por versao (v0.11.1/...): nunca mistura versoes no cache.
// Se o raw falhar, cai no download da release (github.com, com redirecionamento).
static const char *RAW = "https://raw.githubusercontent.com/thomasoteixeira/zigbee-probe/builds/";

struct Asset { String name, sha, url, url2; uint32_t size; };
struct Release { String tag, version, dir, from; std::vector<Asset> assets; };

typedef void (*ProgressFn)(const char *stage, uint32_t done, uint32_t total);

static const Asset *findAsset(const Release &r, const String &name) {
  for (auto &a : r.assets) if (a.name == name) return &a;
  return nullptr;
}

// Wi-Fi caiu entre uma tentativa e outra: reconecta (ate 10 s)
static bool ensureWifi(String &err) {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.reconnect();
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000 && !cancel) delay(100);
  if (WiFi.status() == WL_CONNECTED) return true;
  err = "Wi-Fi caiu";
  return false;
}

static String hostOf(const String &url) {
  int a = url.indexOf("://");
  a = a < 0 ? 0 : a + 3;
  int b = url.indexOf('/', a);
  return url.substring(a, b < 0 ? url.length() : b);
}

// memoria agora: livre total / maior bloco (o TLS precisa de blocos de ~17 KB)
static String memStr() {
  return "mem " + String(ESP.getFreeHeap() / 1024) + "/" + String(ESP.getMaxAllocHeap() / 1024) + "K";
}

// erro legivel: o -1 do HTTPClient e DNS, TCP ou TLS; o mbedTLS diz qual
static String netErr(int code, const String &url, WiFiClientSecure &cli) {
  if (code > 0) return "HTTP " + String(code);
  String e = String(HTTPClient::errorToString(code));
  if (code == HTTPC_ERROR_CONNECTION_REFUSED) {
    IPAddress ip;
    if (!WiFi.hostByName(hostOf(url).c_str(), ip)) return "DNS falhou (" + hostOf(url) + ") " + memStr();
    e = "nao conectou em " + hostOf(url);
  }
  char tls[64] = "";
  int te = cli.lastError(tls, sizeof(tls));
  if (te) e += " [TLS " + String(te) + " " + tls + "]";
  return e + " " + memStr();
}

static void prep(HTTPClient &http, WiFiClientSecure &cli) {
  cli.setInsecure();
  cli.setHandshakeTimeout(20);
  cli.setTimeout(20);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setConnectTimeout(12000);
  http.setTimeout(20000);
  http.setUserAgent("zigbee-field");
}

// arquivo pequeno (manifest.txt) para a memoria
static bool fetchTextOnce(const String &url, String &out, String &err) {
  WiFiClientSecure cli;
  HTTPClient http;
  prep(http, cli);
  if (!http.begin(cli, url)) { err = "URL invalida"; return false; }
  int code = http.GET();
  if (code != 200) { err = netErr(code, url, cli); http.end(); return false; }
  out = http.getString();
  http.end();
  if (!out.length()) { err = "resposta vazia"; return false; }
  return true;
}

// manifest.txt:
//   zigbee-field 1 / version X / tag T / dir D / file <sha256> <tamanho> <nome>
static bool parseManifest(const String &txt, Release &r, String &err) {
  r.tag = r.version = r.dir = "";
  r.assets.clear();
  int i = 0;
  bool magic = false;
  while (i < (int)txt.length()) {
    int e = txt.indexOf('\n', i);
    if (e < 0) e = txt.length();
    String l = txt.substring(i, e);
    l.trim();
    i = e + 1;
    if (l.startsWith("zigbee-field ")) magic = true;
    else if (l.startsWith("version ")) r.version = l.substring(8);
    else if (l.startsWith("tag ")) r.tag = l.substring(4);
    else if (l.startsWith("dir ")) r.dir = l.substring(4);
    else if (l.startsWith("file ")) {
      int a = l.indexOf(' ', 5), b = a > 0 ? l.indexOf(' ', a + 1) : -1;
      if (a != 69 || b < 0) continue;
      Asset x;
      x.sha = l.substring(5, a);
      x.sha.toLowerCase();
      x.size = l.substring(a + 1, b).toInt();
      x.name = l.substring(b + 1);
      if (r.assets.size() < 24) r.assets.push_back(x);
    }
  }
  r.version.trim();
  if (!magic || !r.version.length() || !r.tag.length() || r.assets.empty()) {
    err = "manifest invalido (" + String(txt.length()) + " B)";
    return false;
  }
  for (auto &a : r.assets) {
    a.url = String(RAW) + (r.dir.length() ? r.dir + "/" : String("")) + a.name;
    a.url2 = String("https://github.com/") + REPO + "/releases/download/" + r.tag + "/" + a.name;
  }
  return true;
}

// raw (CDN) primeiro, release depois; 3 voltas com espera crescente
static bool fetchLatest(Release &r, String &err) {
  const String urls[2] = {String(RAW) + "manifest.txt",
                          String("https://github.com/") + REPO + "/releases/latest/download/manifest.txt"};
  String e1;
  for (int k = 0; k < 3 && !cancel; k++) {
    if (k) delay(1000 << k);
    if (!ensureWifi(err)) continue;
    for (int u = 0; u < 2 && !cancel; u++) {
      String txt;
      if (fetchTextOnce(urls[u], txt, err) && parseManifest(txt, r, err)) {
        r.from = u ? "release" : "raw";
        return true;
      }
      if (!u) e1 = err;
    }
  }
  if (e1.length() && e1 != err) err = "raw: " + e1 + " / release: " + err;
  return false;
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
// Retorna true quando o arquivo chegou inteiro (tamanho do manifest).
static bool fetchPart(const Asset &a, const String &url, const String &part, ProgressFn cb, String &err) {
  uint32_t have = 0;
  if (SD.exists(part)) { File t = SD.open(part); if (t) { have = t.size(); t.close(); } }
  if (a.size && have >= a.size) { if (have == a.size) return true; SD.remove(part); have = 0; }
  WiFiClientSecure cli;
  HTTPClient http;
  prep(http, cli);
  if (!http.begin(cli, url)) { err = "URL invalida"; return false; }
  if (have) http.addHeader("Range", "bytes=" + String(have) + "-");
  if (cb) cb(have ? "retomando" : "conectando", have, a.size);
  int code = http.GET();
  if (code == 200 && have) { SD.remove(part); have = 0; }   // servidor ignorou o Range
  else if (code != 200 && code != 206) { err = netErr(code, url, cli); http.end(); return false; }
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
      if (millis() - last > 15000) { err = "sem dados ha 15 s em " + String(got / 1024) + " KB"; ok = false; break; }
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
  if (!ok) cli.stop();
  http.end();
  return ok && (!total || got == total);
}

// Baixa para path+".part" (6 tentativas retomando de onde parou; a partir da
// 3a alterna raw/release; espera 1, 2, 4, 8 s e reconecta o Wi-Fi se caiu),
// confere tamanho e SHA-256 e so entao troca o arquivo. O anterior fica se falhar.
static bool download(const Asset &a, const char *path, ProgressFn cb, String &err) {
  String part = String(path) + ".part";
  SD.remove(part);
  bool ok = false;
  for (int k = 0; k < 6 && !ok && !cancel; k++) {
    if (k) {
      if (cb) cb("tentando de novo", k, 6);
      delay(1000u << std::min(k - 1, 3));
      String e2;
      if (!ensureWifi(e2)) { err = e2; continue; }
    }
    const String &url = (k >= 2 && (k & 1) && a.url2.length()) ? a.url2 : a.url;
    ok = fetchPart(a, url, part, cb, err);
    if (!ok && part.length() && SD.exists(part)) {   // .part maior que o arquivo = lixo
      File t = SD.open(part);
      if (t) { uint32_t sz = t.size(); t.close(); if (a.size && sz > a.size) SD.remove(part); }
    }
  }
  if (!ok) { SD.remove(part); return false; }
  if (a.sha.length() && fileSha(part.c_str(), cb) != a.sha) {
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
