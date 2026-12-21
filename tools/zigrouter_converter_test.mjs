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
    attributes: {status: {name: 'status', ID: 0, type: Zcl.DataType.OCTET_STR}}, commands: {}, commandsResponse: {}}};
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
console.log(fails ? `${fails} falha(s)` : 'converter: tudo ok');
process.exit(fails ? 1 : 0);
