// Atualizacao pelo GitHub: le a ultima release do repositorio (publico) e
// baixa os binarios para o SD, conferindo o SHA-256 com o SHA256SUMS.txt
// publicado na mesma release.
//
// TLS sem verificacao de certificado (setInsecure): o ESP32 nao tem as CAs da
// GitHub embutidas neste build. A integridade vem do SHA-256 + verificacao da
// imagem antes de gravar. Risco aceito para uso domestico.
#pragma once
#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <SD.h>
#include <vector>
#include "mbedtls/sha256.h"

namespace ghupdate {

static const char *REPO = "thomasoteixeira/zigbee-probe";

struct Asset { String name, url; uint32_t size; };
struct Release { String tag, version; std::vector<Asset> assets; };

typedef void (*ProgressFn)(const char *stage, uint32_t done, uint32_t total);

static String jsonStr(const String &js, int from, const char *key, int *end = nullptr) {
  String k = String("\"") + key + "\":\"";
  int i = js.indexOf(k, from);
  if (i < 0) return "";
  i += k.length();
  int j = i;
  while (j < (int)js.length() && js[j] != '"') { if (js[j] == '\\') j++; j++; }
  if (end) *end = j;
  return js.substring(i, j);
}

static const Asset *findAsset(const Release &r, const String &name) {
  for (auto &a : r.assets) if (a.name == name) return &a;
  return nullptr;
}

// /releases/latest -> tag e assets (name, url, size)
static bool fetchLatest(Release &r, String &err) {
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  String url = String("https://api.github.com/repos/") + REPO + "/releases/latest";
  if (!http.begin(cli, url)) { err = "nao abriu a URL"; return false; }
  http.addHeader("Accept", "application/vnd.github+json");
  http.setTimeout(15000);
  int code = http.GET();
  if (code != 200) { err = "GitHub respondeu " + String(code); http.end(); return false; }
  String js = http.getString();
  http.end();
  r.tag = jsonStr(js, 0, "tag_name");
  if (!r.tag.length()) { err = "release sem tag"; return false; }
  int v = r.tag.lastIndexOf('v');
  r.version = v >= 0 ? r.tag.substring(v + 1) : r.tag;
  r.assets.clear();
  int pos = js.indexOf("\"assets\"");
  while (pos >= 0) {
    int end;
    int u = js.indexOf("\"browser_download_url\":\"", pos);
    if (u < 0) break;
    String link = jsonStr(js, u, "browser_download_url", &end);
    // "name" e "size" do asset vem antes do browser_download_url (o uploader nao tem "name")
    int ni = js.lastIndexOf("\"name\":\"", u);
    int si = js.lastIndexOf("\"size\":", u);
    Asset a;
    a.name = ni >= pos ? jsonStr(js, ni, "name") : "";
    a.size = si >= pos ? js.substring(si + 7).toInt() : 0;
    a.url = link;
    if (a.name.length()) r.assets.push_back(a);
    pos = end;
  }
  return true;
}

// arquivo pequeno (SHA256SUMS.txt) para a memoria
static bool fetchText(const String &url, String &out, String &err) {
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  if (!http.begin(cli, url)) { err = "nao abriu a URL"; return false; }
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(15000);
  int code = http.GET();
  if (code != 200) { err = "download respondeu " + String(code); http.end(); return false; }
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

// baixa para path+".part", confere tamanho e SHA-256 e so entao troca o arquivo
static bool download(const Asset &a, const char *path, const String &wantSha, ProgressFn cb, String &err) {
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  if (!http.begin(cli, a.url)) { err = "nao abriu a URL"; return false; }
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(20000);
  int code = http.GET();
  if (code != 200) { err = "download respondeu " + String(code); http.end(); return false; }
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
  SD.remove(path);
  if (!SD.rename(part, path)) { err = "nao renomeou " + part; return false; }
  return true;
}

}  // namespace ghupdate
