#!/usr/bin/env python3
"""Gera o arquivo Zigbee OTA do ZigRouter e o indice para o Z2M (v0.10).

  python3 tools/zigbee_ota.py <firmware.bin do router> <versao x.y.z> <pasta> <url base>

Saida na <pasta>:
  ZigRouter-<versao>.ota          cabecalho Zigbee OTA (56 bytes) + 1 sub-elemento
                                  tag 0 (imagem) com o app do router
  zigrouter-ota-index.json        indice no formato do zigbee-herdsman
                                  (ota.zigbee_ota_override_index_location do Z2M)

Os valores precisam bater com o router (c6-router/src/main.c): fabricante
0x131B, tipo 0xC610, versao 0x00MMmmpp, modelo ZigRouter-C6.
"""
import hashlib
import json
import os
import struct
import sys

MANUF = 0x131B
IMG_TYPE = 0xC610
MODEL = "ZigRouter-C6"


def file_version(v):
    a, b, c = (int(x) for x in v.split("."))
    assert a < 256 and b < 256 and c < 256
    return (a << 16) | (b << 8) | c


def build(app, ver):
    hdr_str = ("TH %s v%s" % (MODEL, ver)).encode()[:32].ljust(32, b"\0")
    sub = struct.pack("<HI", 0x0000, len(app)) + app
    total = 56 + len(sub)
    hdr = struct.pack("<IHHHHHIH", 0x0BEEF11E, 0x0100, 56, 0x0000, MANUF, IMG_TYPE,
                      file_version(ver), 0x0002) + hdr_str + struct.pack("<I", total)
    assert len(hdr) == 56
    return hdr + sub, hdr_str.rstrip(b"\0").decode()


def main():
    app_path, ver, out, base = sys.argv[1:5]
    app = open(app_path, "rb").read()
    assert app[0] == 0xE9, "nao e imagem de app ESP"
    ota, hs = build(app, ver)
    name = "ZigRouter-%s.ota" % ver
    open(os.path.join(out, name), "wb").write(ota)
    index = [{
        "fileName": name,
        "fileVersion": file_version(ver),
        "fileSize": len(ota),
        "url": base.rstrip("/") + "/" + name,
        "imageType": IMG_TYPE,
        "manufacturerCode": MANUF,
        "sha512": hashlib.sha512(ota).hexdigest(),
        "otaHeaderString": hs,
        "modelId": MODEL,
        "releaseNotes": "TH ZigRouter-C6 v%s" % ver,
    }]
    open(os.path.join(out, "zigrouter-ota-index.json"), "w").write(json.dumps(index, indent=2) + "\n")
    print("%s: %d bytes, versao 0x%06x" % (name, len(ota), file_version(ver)))


if __name__ == "__main__":
    main()
