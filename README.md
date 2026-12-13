# TH Zigbee Field Analyzer — v0.2

Diagnóstico da rede Zigbee de Araruama com **Cardputer ADV + Seeed XIAO ESP32-C6**.

## Peças

| Peça | Papel | Firmware |
|---|---|---|
| XIAO ESP32-C6 | rádio 802.15.4 passivo (escuta o canal 25, decodifica cabeçalhos MAC/NWK, faz beacon request e varredura de energia) | `c6-probe` (ESP-IDF) |
| Cardputer ADV | interface, walk test, monitor de Wi-Fi no canal sobreposto, gravação no SD | `cardputer` (Arduino) |

A sonda **não entra na rede** e **não usa a chave de rede**. Ela só lê o que todo rádio Zigbee vê: endereço de origem, RSSI, LQI e beacons.

## Ligação

O Cardputer procura o C6 ao mesmo tempo **pelo cabo** e **por ESP-NOW**, e usa o primeiro que responder. No topo da tela aparece `C6 cabo` ou `C6 ENOW`.

### Pelo cabo (recomendado para medir)

| XIAO C6 | Cardputer (header traseiro) | ou Cardputer (Grove) |
|---|---|---|
| D6 (TX, GPIO16) | G15 | G1 |
| D7 (RX, GPIO17) | G13 | G2 |
| GND | GND | GND |
| 5V | 5V | 5V |

O Cardputer testa sozinho as quatro combinações (G15/G13, G13/G15, G1/G2, G2/G1). Se ligar invertido, ele acha do mesmo jeito.

### Sem fio (ESP-NOW)

Alimente o C6 sozinho (USB ou bateria) e ligue o Cardputer sem cabo entre eles. O link usa o canal Wi-Fi 1 (longe do Zigbee 25).

Limitações, por física do rádio:
- O C6 tem **um rádio só** para Zigbee e Wi-Fi. Com ESP-NOW ativo ele reparte o tempo entre os dois e **perde parte dos pacotes Zigbee**. Para o walk test, use o cabo.
- O S3 do Cardputer também fica preso no canal 1, então o **monitor de Wi-Fi no canal 13 fica desligado** nesse modo.
- Uso ideal: deixar o C6 fixo num cômodo (ex.: onde um router novo seria instalado) e ler de longe.

Assim que o C6 recebe um comando pelo cabo, ele desliga o próprio Wi-Fi e dedica o rádio inteiro ao Zigbee.

## Instalação

**C6:** no Chrome do Mac, abra https://espressif.github.io/esptool-js/ → Connect (porta do XIAO) → arquivo `zigprobe-c6-merged.bin` no endereço **0x0** → Program. Se não conectar: segure BOOT, aperte RESET, solte BOOT.

**Cardputer:** copie `zigbee-field-cardputer.bin` para `/firmwares` no SD e instale pelo Launcher.

**SD:** copie a pasta `zigbee/` (com `devices.csv` e `config.txt`) para a raiz do cartão.

## Uso

- **LIVE**: quem está sendo ouvido, ordenado por RSSI. `R` = router, `E` = end device, `C` = coordenador. Topo direito: tráfego Wi-Fi no canal que sobrepõe o Zigbee.
- **WALK**: digite o nome do ponto → ENTER → fique parado 30 s. O Cardputer manda 4 beacon requests (todo router ao alcance responde), mede Wi-Fi e dá a nota do ponto.
- **SURVEY**: energia nos canais Zigbee 11–26 (C6) + APs Wi-Fi por canal (S3, varredura passiva).
- `b` beacon manual, `l` log bruto, `r` zera a lista, `TAB` troca de tela.

### Nota do ponto (0–100)

- 60 pts: qualidade do melhor router ouvido (−95 dBm = 0, −50 dBm = 60).
- 40 pts: redundância, 10 por router ouvido a −80 dBm ou melhor (máx. 4).
- ≥75 ÓTIMO · 50–74 OK · 30–49 FRACO · <30 RUIM.

Para escolher onde instalar um router novo: o ponto bom é **antes** do buraco, com nota ≥ 60 e pelo menos 2 routers ≥ −80 dBm.

## Arquivos gerados no SD (`/zigbee`)

- `walk_summary.csv`: uma linha por ponto (nota, routers, melhor link, coordenador, Wi-Fi).
- `walk_detail.csv`: cada dispositivo ouvido em cada ponto (mediana, máximo, amostras).
- `survey.csv`: energia por canal + APs Wi-Fi sobrepostos.
- `raw_<sessão>.csv`: log bruto do C6 (opcional, tecla `l`).

## Protocolo C6 → Cardputer (texto, 460800 8N1)

```
H,ver,ch,frames,drops,acks_1s,frames_1s
D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee
C,ch,rssi,lqi,pan,macsrc,macdst,cmd
B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan
E,ch,avg,max
S,begin|end
```
Comandos: `CH n`, `SURVEY`, `BEACON`, `ANT INT|EXT`, `ECHO 0|1`, `ENOW OFF`, `PING`.

Pacote ESP-NOW (broadcast, canal 1): `ZF1` + tipo (`L` = linhas do C6, `C` = comando) + [seq, só em comandos] + texto.

O mesmo protocolo de linhas vai servir para os outros transportes (ESP-NOW, USB), sem mudar a lógica do app.
