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
import {Zcl} from 'zigbee-herdsman';
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';
import * as exposes from 'zigbee-herdsman-converters/lib/exposes';

const e = exposes.presets;
const ea = exposes.access;

const fzStatus = {
    cluster: 'thZigRouter',
    type: ['attributeReport', 'readResponse'],
    convert: (model, msg, publish, options, meta) => {
        const raw = msg.data.status;
        if (raw === undefined) return;
        const b = Buffer.from(raw);
        if (b.length < 22 || b[0] !== 1) return;
        const hop = b.readUInt16LE(6);
        return {
            neighbors: b[1],
            routers: b[2],
            children: b[3],
            best_lqi: b[4],
            coordinator_lqi: b[5],
            next_hop: hop === 0xffff ? 'sem rota' : '0x' + hop.toString(16).padStart(4, '0'),
            next_hop_is_coordinator: hop === 0x0000,
            next_hop_cost: b[8] || null,
            ping_success: b[9] === 255 ? null : b[9],
            ping_latency: b[9] === 255 ? null : b.readUInt16LE(10),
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
        m.deviceAddCustomCluster('thZigRouter', {
            ID: 0xfc10,
            attributes: {
                status: {ID: 0x0000, type: Zcl.DataType.OCTET_STR},
            },
            commands: {},
            commandsResponse: {},
        }),
        m.temperature(),
        m.identify(),
    ],
    fromZigbee: [fzStatus],
    exposes: [
        e.numeric('candidate_score', ea.STATE).withValueMin(0).withValueMax(100)
            .withDescription('Nota do ponto (40 malha + 30 redundancia + 20 ping + 10 custo)'),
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
        e.numeric('tx_power', ea.STATE).withUnit('dBm'),
        e.text('antenna', ea.STATE),
    ],
    ota: false,
};
