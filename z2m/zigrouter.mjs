// Converter externo do Zigbee2MQTT (2.x) para o TH ZigRouter-C6 (v0.8+).
//
// Instalar: copiar este arquivo para a pasta external_converters do Z2M
// (no add-on do Home Assistant: /config/zigbee2mqtt/external_converters/)
// e reiniciar o Z2M. Depois, no Z2M, "Reconfigure" no ZigRouter.
//
// O router manda a cada 60 s o atributo 0x0000 ("status", octet string de
// 22 bytes) do cluster 0xFC10. Layout (little endian), versao 1:
//   0 versao  1 vizinhos  2 routers  3 filhos  4 melhor_lqi  5 lqi_coord
//   6-7 proximo_salto_ate_o_coord (0xffff = sem rota)  8 custo_do_salto (0 = ?)
//   9 ping_ok_% (255 = sem dados)  10-11 ping_ms  12-13 erros_nwk  14 nota
//   15-18 uptime_s  19 tx_dBm (int8)  20 antena (1 = externa)  21 routers_fortes
//   22-24 versao do firmware (v0.9+; maior, menor, patch)
//   v0.9.8 (29 bytes): 25 flags (bit0 nota pronta, bit1 proximo salto inferido,
//   bit2 vizinhos da leitura anterior)  26 pings tentados  27-28 minutos na rede;
//   3 = filhos end device; 10-11 = 0xffff sem ping respondido.
//   v0.11.3 (34 bytes): 25 bit3 = LQI refeito pelo RSSI e ativo; 29 RSSI do
//   coordenador (int8 dBm, 127 = sem quadro) 30 LQI de hardware do coordenador
//   (255 = sem) 31 modo do LQI (0 hardware, 1 RSSI) 32-33 curva RSSI min/max.
//   Atributos gravaveis 0x0001 lqiRssiMin, 0x0002 lqiRssiMax (int8 dBm),
//   0x0003 lqiMode (0 hardware, 1 RSSI): ficam no NVS do router.
// Tamanhos aceitos: 22, 25 e 29+. Outro tamanho = report ignorado.
//
// O Z2M so le o swBuildId do Basic na entrevista: com a versao no status o
// converter atualiza o "Firmware build" sozinho depois de regravar o router.
// OTA (v0.10): com `ota.zigbee_ota_override_index_location:
// https://github.com/thomasoteixeira/zigbee-probe/releases/latest/download/zigrouter-ota-index.json`
// no configuration.yaml, a aba OTA do Z2M mostra e instala a versao nova.
// Depois de gravar a 0.10 pela 1a vez (cabo/Chrome/Cardputer), faca "Interview"
// no router para o Z2M ver o cluster OTA.
// candidate_score_ready: com o router 0.9.8+ vem dele (10 min na rede desde a
// ultima entrada e 5+ pings); antes, 10 min ligado e com pings.
import {Zcl} from 'zigbee-herdsman';
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';
import * as exposes from 'zigbee-herdsman-converters/lib/exposes';

const e = exposes.presets;
const ea = exposes.access;

const fzLqiCurve = {
    cluster: 'thZigRouter',
    type: ['attributeReport', 'readResponse'],
    convert: (model, msg) => {
        const d = msg.data;
        const out = {};
        if (d.lqiRssiMin !== undefined) out.lqi_rssi_min = d.lqiRssiMin;
        if (d.lqiRssiMax !== undefined) out.lqi_rssi_max = d.lqiRssiMax;
        if (d.lqiMode !== undefined) out.lqi_mode = d.lqiMode === 1 ? 'rssi' : 'hw';
        return Object.keys(out).length ? out : undefined;
    },
};

// v0.11.3: curva do LQI gravavel (sem novo build). O router confere os
// limites (min -110..-50, max -80..-10, max - min >= 10) e ignora o resto.
const tzLqiCurve = {
    key: ['lqi_rssi_min', 'lqi_rssi_max', 'lqi_mode'],
    convertSet: async (entity, key, value) => {
        const attr = {lqi_rssi_min: 'lqiRssiMin', lqi_rssi_max: 'lqiRssiMax', lqi_mode: 'lqiMode'}[key];
        const v = key === 'lqi_mode' ? (value === 'rssi' ? 1 : 0) : Number(value);
        await entity.write('thZigRouter', {[attr]: v});
        return {state: {[key]: value}};
    },
    convertGet: async (entity, key) => {
        const attr = {lqi_rssi_min: 'lqiRssiMin', lqi_rssi_max: 'lqiRssiMax', lqi_mode: 'lqiMode'}[key];
        await entity.read('thZigRouter', [attr]);
    },
};

const fzStatus = {
    cluster: 'thZigRouter',
    type: ['attributeReport', 'readResponse'],
    convert: (model, msg, publish, options, meta) => {
        const raw = msg.data.status;
        if (raw === undefined) return;
        const b = Buffer.from(raw);
        if (b[0] !== 1 || !(b.length === 22 || b.length === 25 || b.length >= 29)) return;
        const hop = b.readUInt16LE(6);
        const out = {};
        if (b.length >= 25) {
            const ver = `${b[22]}.${b[23]}.${b[24]}`;
            out.firmware = ver;
            if (msg.device && msg.device.softwareBuildID !== ver) {
                msg.device.softwareBuildID = ver;
                msg.device.save();
            }
        }
        const up = b.readUInt32LE(15);
        const ms = b.readUInt16LE(10);
        let noReply = b[9] === 255 || b[9] === 0;
        if (b.length >= 29) {
            out.candidate_score_ready = (b[25] & 1) === 1;
            out.next_hop_inferred = (b[25] & 2) === 2;
            out.neighbors_stale = (b[25] & 4) === 4;
            out.ping_attempts = b[26];
            out.minutes_in_network = b.readUInt16LE(27);
            if (ms === 0xffff) noReply = true;
        } else {
            out.candidate_score_ready = up >= 600 && b[9] !== 255;
        }
        if (b.length >= 34) {
            const rs = b.readInt8(29);
            out.coordinator_rssi = rs === 127 ? null : rs;
            out.coordinator_lqi_hw = b[30] === 255 ? null : b[30];
            out.lqi_mode = b[31] === 1 ? 'rssi' : 'hw';
            out.lqi_rssi_min = b.readInt8(32);
            out.lqi_rssi_max = b.readInt8(33);
            out.lqi_fix_active = (b[25] & 8) === 8;
        }
        return {
            ...out,
            neighbors: b[1],
            routers: b[2],
            children: b[3],
            best_lqi: b[4],
            coordinator_lqi: b[5],
            next_hop: hop === 0xffff ? 'sem rota' : '0x' + hop.toString(16).padStart(4, '0'),
            next_hop_is_coordinator: hop === 0x0000,
            next_hop_cost: b[8] || null,
            ping_success: b[9] === 255 ? null : b[9],
            ping_latency: noReply ? null : ms,
            nwk_errors: b.readUInt16LE(12),
            candidate_score: b[14],
            uptime: b.readUInt32LE(15),
            tx_power: b.readInt8(19),
            antenna: b[20] ? 'externa' : 'ceramica',
            strong_routers: b[21],
        };
    },
};

export default {
    zigbeeModel: ['ZigRouter-C6'],
    model: 'ZigRouter-C6',
    vendor: 'TH',
    description: 'Router Zigbee ESP32-C6 (zigbee-probe) com telemetria da malha',
    extend: [
        // 'name' no cluster e no atributo e obrigatorio no herdsman 11.x do
        // Z2M 2.14: sem ele o report chega como {"undefined": Buffer} e o
        // fromZigbee nunca casa (so temperatura e LQI apareciam; v0.9.5)
        m.deviceAddCustomCluster('thZigRouter', {
            name: 'thZigRouter',
            ID: 0xfc10,
            attributes: {
                status: {name: 'status', ID: 0x0000, type: Zcl.DataType.OCTET_STR},
                lqiRssiMin: {name: 'lqiRssiMin', ID: 0x0001, type: Zcl.DataType.INT8},
                lqiRssiMax: {name: 'lqiRssiMax', ID: 0x0002, type: Zcl.DataType.INT8},
                lqiMode: {name: 'lqiMode', ID: 0x0003, type: Zcl.DataType.UINT8},
            },
            commands: {},
            commandsResponse: {},
        }),
        m.temperature(),
        m.identify(),
        // "Reconfigure" no Z2M: le o swBuildId de novo (atualiza o Firmware build)
        {
            isModernExtend: true,
            configure: [async (device) => {
                await device.getEndpoint(1).read('genBasic', ['swBuildId']);
            }],
        },
    ],
    fromZigbee: [fzStatus, fzLqiCurve],
    toZigbee: [tzLqiCurve],
    exposes: [
        e.numeric('candidate_score', ea.STATE).withValueMin(0).withValueMax(100)
            .withDescription('Nota do ponto (40 malha + 30 redundancia + 20 ping + 10 custo)'),
        e.binary('candidate_score_ready', ea.STATE, true, false)
            .withDescription('Nota valida: 10 min na rede e 5+ pings desde a entrada (antes da 0.9.8: 10 min ligado)'),
        e.text('firmware', ea.STATE).withDescription('Versao do firmware do ZigRouter (v0.9+)'),
        e.numeric('best_lqi', ea.STATE).withDescription('Melhor LQI de router/coordenador vizinho'),
        e.numeric('coordinator_lqi', ea.STATE).withDescription('LQI do coordenador (0 = nao e vizinho)'),
        e.numeric('strong_routers', ea.STATE).withDescription('Vizinhos router/coordenador com LQI >= 150'),
        e.numeric('neighbors', ea.STATE).withDescription('Vizinhos na tabela'),
        e.numeric('routers', ea.STATE).withDescription('Vizinhos router/coordenador'),
        e.numeric('children', ea.STATE).withDescription('Filhos (end devices pendurados neste router)'),
        e.text('next_hop', ea.STATE).withDescription('Proximo salto ate o coordenador (nwk)'),
        e.binary('next_hop_is_coordinator', ea.STATE, true, false).withDescription('Fala direto com o coordenador'),
        e.numeric('next_hop_cost', ea.STATE).withDescription('Custo do link ate o proximo salto (1 melhor, 7 pior)'),
        e.numeric('ping_success', ea.STATE).withUnit('%').withDescription('Pings ao coordenador respondidos (ultimos 10)'),
        e.numeric('ping_latency', ea.STATE).withUnit('ms').withDescription('Latencia media do ping ao coordenador'),
        e.numeric('nwk_errors', ea.STATE).withDescription('Erros de rede vistos desde o boot (NLME status)'),
        e.numeric('uptime', ea.STATE).withUnit('s').withDescription('Tempo ligado'),
        e.binary('next_hop_inferred', ea.STATE, true, false)
            .withDescription('Proximo salto suposto (coordenador e vizinho, mas sem rota na tabela) (0.9.8+)'),
        e.binary('neighbors_stale', ea.STATE, true, false)
            .withDescription('Tabela de vizinhos nao lida agora: valores da leitura anterior (0.9.8+)'),
        e.numeric('ping_attempts', ea.STATE).withDescription('Pings tentados na janela desde a entrada na rede (0.9.8+)'),
        e.numeric('minutes_in_network', ea.STATE).withUnit('min').withDescription('Minutos desde a ultima entrada na rede (0.9.8+)'),
        e.numeric('coordinator_rssi', ea.STATE).withUnit('dBm')
            .withDescription('RSSI dos quadros do coordenador (null = nao ouviu nos ultimos 5 min) (0.11.3+)'),
        e.numeric('coordinator_lqi_hw', ea.STATE)
            .withDescription('LQI do coordenador como o hardware do C6 mede, antes da correcao (0.11.3+)'),
        e.binary('lqi_fix_active', ea.STATE, true, false)
            .withDescription('LQI refeito pelo RSSI e vendo quadros (0.11.3+)'),
        e.enum('lqi_mode', ea.ALL, ['rssi', 'hw'])
            .withDescription('rssi = LQI pela curva do RSSI (padrao 0.11.3); hw = LQI do hardware do C6'),
        e.numeric('lqi_rssi_min', ea.ALL).withUnit('dBm').withValueMin(-110).withValueMax(-50)
            .withDescription('RSSI que vira LQI 0 (padrao -95)'),
        e.numeric('lqi_rssi_max', ea.ALL).withUnit('dBm').withValueMin(-80).withValueMax(-10)
            .withDescription('RSSI que vira LQI 255 (padrao -45)'),
        e.numeric('tx_power', ea.STATE).withUnit('dBm'),
        e.text('antenna', ea.STATE),
    ],
    // v0.10: OTA pelo Z2M (aba OTA). Indice: ota.zigbee_ota_override_index_location
    // no configuration.yaml (ver README). Router < 0.10 nao tem o cluster OTA.
    ota: true,
};
