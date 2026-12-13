# TH Zigbee Field Analyzer — v0.3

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

Alimente o C6 sozinho (USB ou bateria) e ligue o Cardputer sem cabo entre eles.

- Os dois se encontram no canal Wi-Fi 1. Depois vão juntos para o canal que o Cardputer monitora (13 para o Zigbee 25), e o **monitor de Wi-Fi continua funcionando** no modo sem fio. Os pacotes do próprio C6 são descontados.
- Se o C6 sumir, o Cardputer procura alternando entre o canal 1 e o 13. Se o C6 ficar 12 s sem notícia do Cardputer, volta sozinho para o canal 1.
- O C6 manda **um resumo por dispositivo a cada 1 s** (quantidade, RSSI médio e máximo), não cada quadro.
- O Wi-Fi do C6 só acorda numa janela curta (padrão: 150 ms a cada 2 s). No resto do tempo o rádio fica todo no Zigbee.
- Comandos (beacon, survey…) são reenviados até o C6 confirmar. Por isso podem levar até ~2 s.
- Se o monitor de Wi-Fi atrapalhar o ESP-NOW, o Cardputer desliga o monitor sozinho e avisa. A tecla `w` liga e desliga o monitor na mão.

### Teste A/B (tela LINK)

Com o **cabo ligado**, abra a tela LINK e aperte ENTER. São 48 s alternando "só cabo" e "cabo + ESP-NOW" (A, B, A, B):
- **captura**: quantos quadros Zigbee o C6 deixa de ouvir quando o Wi-Fi dele está ligado;
- **ESP-NOW**: quantos pacotes não chegaram ao Cardputer (pela sequência numerada);
- **total**: meta < 5%. O resultado vai para `ab_test.csv`.

A tecla `j` troca a janela do Wi-Fi do C6: 2000/150 (padrão), 1000/100 ou "sempre acordado", que é o comportamento da v0.2. Rode o teste com cada uma para comparar. O tráfego Zigbee varia, então repita o teste algumas vezes.

### LED do C6 (amarelo)

| LED | Significado |
|---|---|
| 3 piscadas rápidas | acabou de ligar |
| pisca rápido | survey em andamento |
| 5 piscadas a cada 2 s | erro no Wi-Fi/ESP-NOW |
| aceso 1 s / apagado 1 s | nenhum quadro Zigbee nos últimos 5 s (canal errado? antena?) |
| aceso fixo, cintilando | cabo ligado (cada quadro Zigbee dá uma piscadinha) |
| 2 piscadas a cada 2 s | conectado ao Cardputer por ESP-NOW |
| 1 piscada a cada 2 s | sozinho, esperando o Cardputer |

O comando `LED 0` apaga o LED.

## Instalação

**C6:** no Chrome do Mac, abra https://espressif.github.io/esptool-js/ → Connect (porta do XIAO) → arquivo `zigprobe-c6-merged.bin` no endereço **0x0** → Program. Se não conectar: segure BOOT, aperte RESET, solte BOOT.

**Cardputer:** copie `zigbee-field-cardputer.bin` para `/firmwares` no SD e instale pelo Launcher.

**SD:** copie a pasta `zigbee/` (com `devices.csv` e `config.txt`) para a raiz do cartão.

## Uso

- **LIVE**: quem está sendo ouvido, ordenado por RSSI. `R` = router, `E` = end device, `C` = coordenador. Topo direito: tráfego Wi-Fi no canal que sobrepõe o Zigbee.
- **WALK**: digite o nome do ponto → ENTER → fique parado 30 s. O Cardputer manda 4 beacon requests (todo router ao alcance responde), mede Wi-Fi e dá a nota do ponto.
- **SURVEY**: energia nos canais Zigbee 11–26 (C6) + APs Wi-Fi por canal (S3, varredura passiva).
- **LINK**: estado do link (canal, pacotes perdidos, comandos confirmados) e teste A/B.
- `b` beacon manual, `l` log bruto, `r` zera a lista, `w` monitor Wi-Fi, `TAB` troca de tela.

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
- `ab_test.csv`: resultados do teste A/B.

## Protocolo C6 → Cardputer (texto; cabo 460800 8N1 ou ESP-NOW)

```
H,ver,ch,frames,drops,acks_1s,frames_1s,wch
N,estado,tx,txerr,rx,wch,intervalo,janela
D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee   (só cabo)
C,ch,rssi,lqi,pan,macsrc,macdst,cmd                              (só cabo)
B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan                    (só cabo)
R,ch,src,pan,n,rssi_med,rssi_max,lqi,flags,ieee                  (só ESP-NOW, 1×/s)
E,ch,avg,max
S,begin|end
```
Comandos: `CH n`, `SURVEY`, `BEACON`, `ANT INT|EXT`, `ECHO 0|1`, `ENOW ON|OFF`, `ENOW WIN i j`, `WCH n`, `LED 0|1`, `KA`, `PING`.

Pacotes ESP-NOW `ZF2`: `L`+seq16+linhas (C6→Cardputer), `C`+seq8+comando, `A`+seq8 (confirmação).
