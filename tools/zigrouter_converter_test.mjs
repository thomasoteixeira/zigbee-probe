// Teste do converter do Z2M (z2m/zigrouter.mjs) com as versoes do Z2M de casa:
//   npm i zigbee-herdsman@11.3.0 zigbee-herdsman-converters@26.139.0
//   cp z2m/zigrouter.mjs <pasta com node_modules>/ && node tools/zigrouter_converter_test.mjs <pasta>
// Monta o quadro ZCL real (report do atributo status do 0xFC10), decodifica
// com o herdsman e passa pelo fromZigbee. Casos: 22, 25 e 29 bytes, tamanhos
// invalidos, ping sem resposta, flags.
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {createRequire} from 'node:module';

const dir = path.resolve(process.argv[2] || '.');
const require = createRequire(path.join(dir, 'x.js'));
const {Zcl} = require('zigbee-herdsman');
const def = (await import(pathToFileURL(path.join(dir, 'zigrouter.mjs')).href)).default;

const custom = {thZigRouter: {ID: 0xfc10, name: 'thZigRouter',
    attributes: {status: {name: 'status', ID: 0, type: Zcl.DataType.OCTET_STR},
        lqiRssiMin: {name: 'lqiRssiMin', ID: 1, type: Zcl.DataType.INT8},
        lqiRssiMax: {name: 'lqiRssiMax', ID: 2, type: Zcl.DataType.INT8},
        lqiMode: {name: 'lqiMode', ID: 3, type: Zcl.DataType.UINT8}}, commands: {}, commandsResponse: {}}};
let fails = 0;
const ok = (c, w) => { console.log((c ? 'ok    ' : 'FALHOU ') + w); if (!c) fails++; };

function frame(bytes) {
    const b = Buffer.from([0x18, 0x01, 0x0a, 0x00, 0x00, 0x41, bytes.length, ...bytes]);
    const h = Zcl.Header.fromBuffer(b);
    return Zcl.Frame.fromBuffer(0xfc10, h, b, custom);
}
function conv(bytes) {
    const f = frame(bytes);
    if (f.cluster.name !== 'thZigRouter') return {cluster: f.cluster.name};
    const data = {};
    const names = Object.fromEntries(Object.values(f.cluster.attributes).map((a) => [a.ID, a.name]));
    for (const r of f.payload) data[names[r.attrId]] = r.attrData;
    const msg = {data, device: {softwareBuildID: '0.9.0', save() {}}, type: 'attributeReport', cluster: 'thZigRouter'};
    return def.fromZigbee[0].convert(def, msg, () => {}, {}, {}) || {};
}
// report real do ZigRouter Sala (0.9.4, 25 bytes)
const real = [1, 28, 28, 0, 86, 0, 5, 119, 1, 90, 39, 0, 72, 1, 35, 59, 23, 0, 0, 20, 0, 0, 0, 9, 4];
let o = conv(real);
ok(o.firmware === '0.9.4' && o.neighbors === 28 && o.next_hop === '0x7705' && o.ping_success === 90 && o.ping_latency === 39, '25 bytes (real 0.9.4)');
o = conv(real.slice(0, 22));
ok(o.neighbors === 28 && o.firmware === undefined, '22 bytes (0.8)');
ok(Object.keys(conv(real.slice(0, 23))).length === 0, '23 bytes = ignorado');
ok(Object.keys(conv(real.slice(0, 24))).length === 0, '24 bytes = ignorado');
const v98 = [...real.slice(0, 22), 0, 9, 8, 0b011, 7, 12, 0];
o = conv(v98);
ok(o.firmware === '0.9.8' && o.candidate_score_ready === true && o.next_hop_inferred === true &&
   o.neighbors_stale === false && o.ping_attempts === 7 && o.minutes_in_network === 12, '29 bytes com flags');
const noPing = [...v98]; noPing[9] = 0; noPing[10] = 0xff; noPing[11] = 0xff; noPing[25] = 0b100;
o = conv(noPing);
ok(o.ping_success === 0 && o.ping_latency === null && o.candidate_score_ready === false && o.neighbors_stale === true, 'ping 0/10: latencia nula');
const fresh = [...v98]; fresh[9] = 255; fresh[25] = 0; fresh[26] = 0;
o = conv(fresh);
ok(o.ping_success === null && o.ping_latency === null && o.candidate_score_ready === false, 'recem entrou: sem ping');
ok(conv([2, ...real.slice(1)]).neighbors === undefined, 'versao de layout desconhecida = ignorado');
// v0.11.3: 34 bytes (RSSI do coord -71, LQI hw 25, modo RSSI, curva -95/-45, bit3)
const v113 = [...v98, 0xb9, 25, 1, 0xa1, 0xd3]; v113[22] = 0; v113[23] = 11; v113[24] = 3; v113[25] |= 8;
o = conv(v113);
ok(o.firmware === '0.11.3' && o.coordinator_rssi === -71 && o.coordinator_lqi_hw === 25 && o.lqi_mode === 'rssi' &&
   o.lqi_rssi_min === -95 && o.lqi_rssi_max === -45 && o.lqi_fix_active === true && o.neighbors === 28, '34 bytes (LQI pelo RSSI)');
const noCo = [...v113]; noCo[29] = 127; noCo[30] = 255; noCo[31] = 0; noCo[25] &= ~8;
o = conv(noCo);
ok(o.coordinator_rssi === null && o.coordinator_lqi_hw === null && o.lqi_mode === 'hw' && o.lqi_fix_active === false, '34 bytes sem quadro do coord, modo hw');
ok(conv(v98).coordinator_rssi === undefined, '29 bytes nao inventa RSSI');
// atributos da curva (readResponse/report com tipo int8/uint8)
{
    const b = Buffer.from([0x18, 0x02, 0x0a, 0x01, 0x00, 0x28, 0xa1, 0x02, 0x00, 0x28, 0xd3, 0x03, 0x00, 0x20, 0x01]);
    const f = Zcl.Frame.fromBuffer(0xfc10, Zcl.Header.fromBuffer(b), b, custom);
    const names = Object.fromEntries(Object.values(f.cluster.attributes).map((a) => [a.ID, a.name]));
    const data = {};
    for (const r of f.payload) data[names[r.attrId]] = r.attrData;
    const c = def.fromZigbee[1].convert(def, {data}, () => {}, {}, {});
    ok(c && c.lqi_rssi_min === -95 && c.lqi_rssi_max === -45 && c.lqi_mode === 'rssi', 'atributos da curva decodificados');
}
// toZigbee: escreve o atributo certo
{
    const w = [];
    const ep = {write: async (cl, a) => w.push([cl, a]), read: async (cl, a) => w.push(['r', cl, a])};
    const tz = def.toZigbee[0];
    await tz.convertSet(ep, 'lqi_rssi_min', -90, {});
    await tz.convertSet(ep, 'lqi_mode', 'hw', {});
    await tz.convertGet(ep, 'lqi_rssi_max', {});
    ok(JSON.stringify(w) === JSON.stringify([['thZigRouter', {lqiRssiMin: -90}], ['thZigRouter', {lqiMode: 0}], ['r', 'thZigRouter', ['lqiRssiMax']]]), 'toZigbee escreve/le a curva');
}
console.log(fails ? `${fails} falha(s)` : 'converter: tudo ok');
process.exit(fails ? 1 : 0);
