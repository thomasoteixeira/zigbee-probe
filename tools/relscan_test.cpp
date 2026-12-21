// Teste de host do cardputer/include/relscan.h (roda no CI):
//   g++ -std=c++11 -Wall -Icardputer/include tools/relscan_test.cpp -o /tmp/rt
//   /tmp/rt <release.json>
// Confere: JSON compacto, com espacos, em pedacos de 1 byte, cortado e com
// campos reordenados.
#include <cstdio>
#include <cstdlib>
#include <string>
#include "relscan.h"

static int g_n;
static std::string g_names;
static void cb(void *, const char *name, uint32_t size, const char *url) {
  g_n++;
  g_names += std::string(name) + "(" + std::to_string(size) + ") ";
  if (!size || strncmp(url, "https://", 8)) { printf("asset ruim: %s %u %s\n", name, size, url); exit(1); }
}
static RelScan run(const std::string &s, size_t chunk) {
  RelScan r; r.onAsset = cb; g_n = 0; g_names.clear();
  for (size_t i = 0; i < s.size(); i += chunk) r.feed((const uint8_t *)s.data() + i, std::min(chunk, s.size() - i));
  return r;
}
static int fails;
static void check(bool ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FALHOU", what); if (!ok) fails++; }

int main(int argc, char **argv) {
  if (argc < 2) return 2;
  FILE *f = fopen(argv[1], "rb");
  if (!f) return 2;
  std::string js; char b[4096]; size_t n;
  while ((n = fread(b, 1, sizeof b, f)) > 0) js.append(b, n);
  fclose(f);
  RelScan r = run(js, 4096);
  int na = g_n;
  printf("tag %s, %d assets: %s\n", r.tag, na, g_names.c_str());
  check(r.tag[0] && na > 0 && r.complete && !r.bad, "JSON real");
  r = run(js, 1);
  check(g_n == na && r.complete, "pedacos de 1 byte");
  // com espacos/quebras depois de : , { [
  std::string sp; bool in = false, e = false;
  for (char c : js) {
    sp += c;
    if (in) { if (e) e = false; else if (c == '\\') e = true; else if (c == '"') in = false; continue; }
    if (c == '"') in = true;
    else if (c == ':' || c == ',' || c == '{' || c == '[') sp += "\n   ";
  }
  r = run(sp, 7);
  check(g_n == na && r.complete && !strcmp(r.tag, run(js, 4096).tag), "com espacos");
  // cortado logo depois da primeira URL de asset
  size_t cut = js.find("browser_download_url");
  cut = js.find('"', js.find(':', cut) + 2) + 1;
  r = run(js.substr(0, cut), 64);
  check(!r.complete, "cortado: nao completo");
  // cortado no fim (falta a ultima chave)
  r = run(js.substr(0, js.size() - 1), 64);
  check(!r.complete, "sem a ultima chave: nao completo");
  // campos reordenados (url antes de name)
  std::string ro = "{\"tag_name\":\"v1\",\"assets\":[{\"browser_download_url\":\"https://x/a\",\"size\":12,\"name\":\"a.bin\",\"uploader\":{\"name\":\"z\"}}]}";
  r = run(ro, 3);
  check(g_n == 1 && g_names == "a.bin(12) " && r.complete, "campos reordenados e name aninhado");
  // escape na string
  r = run("{\"body\":\"x \\\"assets\\\":[\",\"tag_name\":\"v2\",\"assets\":[]}", 1);
  check(!strcmp(r.tag, "v2") && g_n == 0 && r.complete, "escape no body");
  printf(fails ? "%d falha(s)\n" : "relscan: tudo ok\n", fails);
  return fails ? 1 : 0;
}
