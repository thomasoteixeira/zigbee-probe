// Gravador do C6 pelo Cardputer: fala o protocolo serial do bootloader da
// ROM (o mesmo do esptool), sem stub. SLIP, blocos de 1 KB, confere por MD5.
// Referencia: esptool/loader.py (FLASH_BEGIN com 5 palavras nos chips novos,
// status no 1o byte depois dos dados de resposta).
#pragma once
#include <Arduino.h>
#include <FS.h>
#include <MD5Builder.h>

namespace espflash {

enum : uint8_t {
  OP_FLASH_BEGIN = 0x02, OP_FLASH_DATA = 0x03, OP_FLASH_END = 0x04, OP_SYNC = 0x08,
  OP_WRITE_REG = 0x09, OP_READ_REG = 0x0A, OP_SPI_SET_PARAMS = 0x0B, OP_SPI_ATTACH = 0x0D,
  OP_CHANGE_BAUD = 0x0F, OP_MD5 = 0x13,
};
static const uint32_t BLOCK = 0x400;                 // FLASH_WRITE_SIZE da ROM
static const uint32_t C6_LP_AON_SYS_CFG = 0x600B1034; // bit30 forca download, bit31 reseta

typedef void (*ProgressFn)(const char *stage, uint32_t done, uint32_t total);

class Flasher {
 public:
  explicit Flasher(HardwareSerial &s) : s_(s) {}
  String err;

  // manda SYNC ate a ROM responder (ms = tempo maximo)
  bool sync(uint32_t ms) {
    uint8_t d[36] = {0x07, 0x07, 0x12, 0x20};
    memset(d + 4, 0x55, 32);
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
      drain();
      if (command(OP_SYNC, d, sizeof(d), 0, 120)) {
        uint32_t t1 = millis();          // a ROM responde o SYNC varias vezes
        while (millis() - t1 < 150) { drain(); delay(5); }
        return true;
      }
    }
    err = "sem resposta da ROM";
    return false;
  }

  bool readReg(uint32_t addr, uint32_t &val) {
    uint8_t d[4];
    put32(d, addr);
    return command(OP_READ_REG, d, 4, 0, 500, &val);
  }

  bool writeReg(uint32_t addr, uint32_t val, uint32_t mask, uint32_t timeout = 500) {
    uint8_t d[16];
    put32(d, addr); put32(d + 4, val); put32(d + 8, mask); put32(d + 12, 0);
    return command(OP_WRITE_REG, d, 16, 0, timeout);
  }

  bool changeBaud(uint32_t baud) {
    uint8_t d[8];
    put32(d, baud); put32(d + 4, 0);
    if (!command(OP_CHANGE_BAUD, d, 8, 0, 500)) return false;
    s_.flush();
    s_.updateBaudRate(baud);
    delay(60);
    drain();
    return true;
  }

  bool attach() {
    uint8_t d[8] = {0};
    return command(OP_SPI_ATTACH, d, 8, 0, 1000);
  }

  bool setParams(uint32_t size) {
    uint8_t d[24];
    put32(d, 0); put32(d + 4, size); put32(d + 8, 64 * 1024);
    put32(d + 12, 4 * 1024); put32(d + 16, 256); put32(d + 20, 0xFFFF);
    return command(OP_SPI_SET_PARAMS, d, 24, 0, 1000);
  }

  // grava o arquivo inteiro a partir de 'offset' e confere o MD5 na flash
  bool flashFile(File &f, uint32_t offset, ProgressFn cb) {
    uint32_t size = f.size();
    if (!size) { err = "arquivo vazio"; return false; }
    uint32_t blocks = (size + BLOCK - 1) / BLOCK;
    uint8_t p[20];
    put32(p, size); put32(p + 4, blocks); put32(p + 8, BLOCK); put32(p + 12, offset); put32(p + 16, 0);
    if (cb) cb("apagando", 0, size);
    uint32_t eraseMs = 15000 + (uint32_t)(40000.0f * size / 1048576.0f);   // ROM apaga tudo aqui
    if (!command(OP_FLASH_BEGIN, p, 20, 0, eraseMs)) { err = "FLASH_BEGIN: " + err; return false; }
    MD5Builder md5;
    md5.begin();
    static uint8_t pkt[16 + BLOCK];
    f.seek(0);
    for (uint32_t seq = 0; seq < blocks; seq++) {
      uint8_t *blk = pkt + 16;
      int n = f.read(blk, BLOCK);
      if (n <= 0) { err = "erro lendo o SD"; return false; }
      md5.add(blk, n);
      if ((uint32_t)n < BLOCK) memset(blk + n, 0xFF, BLOCK - n);
      put32(pkt, BLOCK); put32(pkt + 4, seq); put32(pkt + 8, 0); put32(pkt + 12, 0);
      uint32_t ck = 0xEF;
      for (uint32_t i = 0; i < BLOCK; i++) ck ^= blk[i];
      bool ok = false;
      for (int tries = 0; tries < 3 && !ok; tries++) ok = command(OP_FLASH_DATA, pkt, sizeof(pkt), ck, 3000);
      if (!ok) { err = "bloco " + String(seq) + ": " + err; return false; }
      if (cb && (seq % 8 == 0 || seq == blocks - 1)) cb("gravando", (seq + 1) * BLOCK > size ? size : (seq + 1) * BLOCK, size);
    }
    md5.calculate();
    String want = md5.toString();
    if (cb) cb("conferindo", size, size);
    uint8_t q[16];
    put32(q, offset); put32(q + 4, size); put32(q + 8, 0); put32(q + 12, 0);
    uint8_t resp[32];
    uint32_t md5Ms = 5000 + (uint32_t)(8000.0f * size / 1048576.0f);
    if (!command(OP_MD5, q, 16, 0, md5Ms, nullptr, 32, resp)) { err = "MD5: " + err; return false; }
    String got;
    for (int i = 0; i < 32; i++) got += (char)tolower(resp[i]);
    if (got != want) { err = "MD5 diferente: gravacao corrompida"; return false; }
    return true;
  }

  // sai do bootloader: limpa o "forca download" e reseta o sistema do C6
  void reboot() {
    writeReg(C6_LP_AON_SYS_CFG, 1u << 31, (1u << 31) | (1u << 30), 100);
  }

 private:
  HardwareSerial &s_;
  uint8_t rx_[600];

  static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
  static uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

  void drain() { while (s_.available()) s_.read(); }

  void slipByte(uint8_t c) {
    if (c == 0xC0) { s_.write(0xDB); s_.write(0xDC); }
    else if (c == 0xDB) { s_.write(0xDB); s_.write(0xDD); }
    else s_.write(c);
  }

  // le um quadro SLIP inteiro; -1 = tempo esgotado
  int slipRead(uint8_t *buf, int max, uint32_t deadline) {
    bool in = false, esc = false;
    int n = 0;
    while ((int32_t)(millis() - deadline) < 0) {
      if (!s_.available()) { delay(1); continue; }
      uint8_t c = s_.read();
      if (!in) { if (c == 0xC0) { in = true; n = 0; } continue; }
      if (c == 0xC0) {
        if (n == 0) continue;        // C0 C0: comeco de outro quadro
        return n;
      }
      if (esc) { c = c == 0xDC ? 0xC0 : c == 0xDD ? 0xDB : c; esc = false; }
      else if (c == 0xDB) { esc = true; continue; }
      if (n < max) buf[n++] = c;
    }
    return -1;
  }

  bool command(uint8_t op, const uint8_t *data, uint16_t len, uint32_t chk, uint32_t timeout,
               uint32_t *val = nullptr, int respLen = 0, uint8_t *resp = nullptr) {
    uint8_t h[8] = {0x00, op, (uint8_t)len, (uint8_t)(len >> 8)};
    put32(h + 4, chk);
    s_.write(0xC0);
    for (int i = 0; i < 8; i++) slipByte(h[i]);
    for (int i = 0; i < len; i++) slipByte(data[i]);
    s_.write(0xC0);
    uint32_t deadline = millis() + timeout;
    while (true) {
      int n = slipRead(rx_, sizeof(rx_), deadline);
      if (n < 0) { err = "sem resposta (op " + String(op, HEX) + ")"; return false; }
      if (n < 8 || rx_[0] != 0x01 || rx_[1] != op) continue;   // resposta velha/outra
      int dlen = n - 8;
      if (dlen < respLen + 2) { err = "resposta curta"; return false; }
      uint8_t st = rx_[8 + respLen], why = rx_[9 + respLen];
      if (st != 0) { err = "ROM recusou (erro " + String(why, HEX) + ")"; return false; }
      if (val) *val = get32(rx_ + 4);
      if (resp && respLen) memcpy(resp, rx_ + 8, respLen);
      return true;
    }
  }
};

}  // namespace espflash
