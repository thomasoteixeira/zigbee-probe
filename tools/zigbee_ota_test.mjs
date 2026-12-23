// Confere o .ota e o indice do ZigRouter com o parser do zigbee-herdsman do Z2M
// de casa (v0.10):
//   node tools/zigbee_ota_test.mjs <pasta com node_modules> <pasta com .ota e indice> <firmware.bin> <versao>
// Mesmas regras do herdsman: cabecalho, sub-elementos, sha512 e a busca no indice
// (fabricante, tipo, modelo) como em Device.findMatchingOtaImage.
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import {createRequire} from 'node:module';

const [mods, dir, appPath, ver] = process.argv.slice(2);
const require = createRequire(path.join(path.resolve(mods), 'x.js'));
const ota = require('zigbee-herdsman/dist/controller/helpers/ota');
let fails = 0;
const ok = (c, w) => { console.log((c ? 'ok    ' : 'FALHOU ') + w); if (!c) fails++; };

const index = JSON.parse(fs.readFileSync(path.join(dir, 'zigrouter-ota-index.json'), 'utf8'));
ok(Array.isArray(index) && index.length === 1, 'indice com 1 imagem');
const meta = index[0];
const buf = fs.readFileSync(path.join(dir, meta.fileName));
const app = fs.readFileSync(appPath);
const [a, b, c] = ver.split('.').map(Number);
const fv = (a << 16) | (b << 8) | c;

ok(crypto.createHash('sha512').update(buf).digest('hex') === meta.sha512, 'sha512 do indice');
ok(meta.fileSize === buf.length, 'fileSize');
const img = ota.parseOtaImage(buf);
ok(img.header.manufacturerCode === 0x131b && meta.manufacturerCode === 0x131b, 'fabricante 0x131B');
ok(img.header.imageType === 0xc610 && meta.imageType === 0xc610, 'tipo 0xC610');
ok(img.header.fileVersion === fv && meta.fileVersion === fv, `versao 0x${fv.toString(16)}`);
ok(img.header.totalImageSize === buf.length, 'tamanho total');
ok(img.elements.length === 1 && img.elements[0].tagId === 0 && img.elements[0].data.equals(app), 'sub-elemento = app do router');
ok(meta.otaHeaderString === img.header.otaHeaderString.replace(/\0+$/, ''), 'otaHeaderString');
ok(meta.url.endsWith('/' + meta.fileName) && meta.url.startsWith('https://'), 'url');

// busca como o herdsman: router antigo acha, router na mesma versao nao tem novidade
const match = (cur, model) => index.find((i) => i.imageType === cur.imageType && i.manufacturerCode === cur.manufacturerCode &&
    (!i.modelId || i.modelId === model));
const cur = {imageType: 0xc610, manufacturerCode: 0x131b, fileVersion: fv - 1};
const m = match(cur, 'ZigRouter-C6');
ok(m && cur.fileVersion < m.fileVersion, 'router mais antigo ve a atualizacao');
ok(!match(cur, 'outro-modelo'), 'outro modelo nao casa');
ok(!match({...cur, imageType: 0x1011}, 'ZigRouter-C6'), 'outro tipo nao casa');

console.log(fails ? `${fails} falha(s)` : 'tudo ok');
process.exit(fails ? 1 : 0);
