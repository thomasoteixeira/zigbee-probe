# CLAUDE.md — TH Zigbee Field Analyzer (zigbee-probe)

Contexto para sessões do Claude neste repositório. Escreva em **português** com o Thomas (dono do repo). Respostas curtas e diretas; ele lê muito pelo celular.

## O que é
Ferramenta de campo para diagnosticar a rede Zigbee da casa de Araruama e decidir **onde e quantos routers ESP32-C6** instalar, substituindo os interruptores Tuya como pontes.
- **Cardputer ADV** (M5Stack, ESP32-S3 StampS3A, 8 MB flash, sem PSRAM) = tela, teclado, SD, monitor de Wi-Fi e cérebro.
- **Seeed XIAO ESP32-C6** = rádio 802.15.4 (sniffer promíscuo, firmware "ZigProbe").

## Regras de trabalho (obrigatórias)
- **Build só no GitHub Actions** (`.github/workflows/build.yml`). Nunca compilar no Proxmox/container `claude-ops` do usuário. O usuário pediu explicitamente.
- Cada push em `main` que toque `c6-probe/**`, `cardputer/**`, `sd/**` ou `VERSION` gera a release `zigbee-field-v$(cat VERSION)`. **Sempre suba `VERSION`** a cada entrega, senão a release antiga é sobrescrita (`--clobber`).
- Commits com `-c user.name="Thomas Olivato" -c user.email="thomasoteixeira@users.noreply.github.com"`.
- Falha de CI: logs vão para o branch `ci-logs` (`LAST_FAILURE.txt`). Binários de cada build vão para o branch `builds`.
- Antes de entregar, baixe os assets da release e confira com `python3 tools/idfverify.py <bin> [offset]` (checksum + SHA-256 do app, igual ao `esp_image_verify` do IDF). Para o C6 mesclado, o app começa em **0x20000** (desde a v0.5; antes 0x10000). O `C6-zigrouter-0x1A0000.bin` é app puro (offset 0); no `C6-zigrouter-completo-0x0.bin` a sonda está em 0x20000 e o router em 0x1A0000.
- Nunca imprimir nem gravar a **network key** do Zigbee (está no `configuration.yaml` do Z2M no HA; nunca vai para o repo).
- Nada foi testado em hardware até o Thomas dizer que testou. Não afirme que funciona sem esse retorno.

## Hardware e pinos
- Cardputer ADV: header traseiro UART **G13/G15**; Grove **G1/G2**; SD SCK40/MISO39/MOSI14/CS12; teclado TCA8418 em I2C G8/G9; áudio ES8311.
- XIAO C6: link em **D6=GPIO16 (TX) / D7=GPIO17 (RX)** — são também a UART0 do bootloader ROM (útil para gravar o C6 pelo Cardputer na v0.5). RF switch: GPIO3 LOW liga; GPIO14 LOW = antena cerâmica, HIGH = U.FL.
- Cardputer `findProbe()` testa os pares {15,13},{13,15},{1,2},{2,1} e ESP-NOW ao mesmo tempo.

## Rede de Araruama (referência)
Zigbee2MQTT (adaptador ember, Sonoff Dongle Plus V2), **canal 25**, PAN **0x238b**, ext PAN 7f1a5e0c13ff54ff. ~73 dispositivos, ~50 routers (38 interruptores Tuya/Nova Digital + 12 sensores mmWave `_TZE204_qasjif9e`, roteadores fracos). Wi-Fi UniFi. `sd/zigbee/devices.csv` foi gerado do `database.db` do Z2M. Hipótese: o problema é mais qualidade dos routers do que cobertura.

## Arquitetura atual (v0.8.0)
- `c6-probe/` — ESP-IDF via PlatformIO `espressif32@6.9.0` (IDF 5.3.1), env `xiao_c6`. API `esp_ieee802154` em modo promíscuo; decodifica MAC/NWK (sem decriptar); beacon request (FCF 0x0803, cmd 0x07); survey ED 11–26.
  - Protocolo por linhas, 460800 8N1, toda linha com `*XX` (XOR, estilo NMEA; o Cardputer descarta e conta as erradas; comandos também levam `*XX`, opcional no C6): `H,ver,ch,frames,drops,acks_1s,frames_1s,wch,air_us` · `D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee,len` · `C,…,cmd,len` · `B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan,len` (D/C/B só no cabo) · `R,ch,src,pan,n,rssi_med,rssi_max,lqi,flags,ieee,bytes` (resumo 1×/s por transmissor MAC, só ESP-NOW; flags 1 beacon, 2 dados, 4 cmd MAC) · `O,ch,nwksrc,pan,n` (dados por origem NWK, 1×/s, só ESP-NOW) · `E,ch,avg,max` · `I,ch,n,avg,p50,p90,max,busy%` (ED no canal atual, busy = amostras ≥ −82 dBm) · `P,ch,pan,extpan,n,rssi_max` (SCAN) · `S,begin|end|scan_begin|scan_end` · `N,estado,tx,txerr,rx,wch,int,win` · `OK,…`/`ERR,…`.
  - air_us = Σ (len+6)·32 µs de todos os quadros ouvidos no segundo (inclui ACKs).
  - Comandos: `CH n`, `SURVEY`, `SCAN` (beacon request + 300 ms em 11–26), `ED [n]` (n×4 ms, padrão 40), `BEACON`, `ANT INT|EXT`, `ECHO 0|1`, `ENOW ON|OFF`, `ENOW WIN i j`, `WCH n`, `LED 0|1`, `KA`, `PING`.
  - ESP-NOW `ZF2`: `L`+seq16+linhas · `C`+seq8+cmd · `A`+seq8 (ACK; o Cardputer reenvia a cada 70 ms por até 4 s e o C6 só reconfirma os repetidos). Encontro no canal Wi-Fi 1 → Cardputer manda `WCH` para o canal monitorado (13 para Zigbee 25). O C6 volta ao 1 depois de 12 s sem comando/KA; o Cardputer manda `KA` a cada 3 s e caça alternando 1↔13. **Precisa** de `esp_wifi_set_ps(WIFI_PS_MIN_MODEM)` + `esp_coex_wifi_i154_enable()` (bug da v0.2.0). Janela do Wi-Fi: `esp_now_set_wake_window` + `esp_wifi_connectionless_module_set_wake_interval` (padrão 150 ms a cada 2000 ms; `ENOW WIN 0 0` = sempre acordado, como na v0.2). O primeiro comando pela UART desliga o ESP-NOW; depois só `ENOW ON/OFF`.
  - LED GPIO15 (ativo em LOW, a confirmar): 3 piscadas = boot; 10 Hz = survey; 5 piscadas = erro ESP-NOW; 1 s/1 s = sem quadro Zigbee há 5 s; fixo cintilando = cabo; 2 piscadas/2 s = ESP-NOW; 1 piscada/2 s = sozinho.
  - Saída espelhada no USB-Serial-JTAG quando há computador conectado.
  - **v0.7.1: comandos também pelo USB-Serial-JTAG** (para o Dial e o computador): driver `usb_serial_jtag` instalado (tx 4 KB, rx 512) + `usb_serial_jtag_vfs_use_driver()` para o ESP_LOG não disputar a FIFO; saída USB por `usb_serial_jtag_write_bytes(..., 0)` (não bloqueia; só `\n`, sem o `\r` que o VFS punha antes). `cmd_feed(src)` com um buffer de linha por origem (UART/USB): mesmo tratamento do cabo (`*XX` opcional, 1º comando desliga o ESP-NOW exceto ENOW/WCH, atualiza `s_last_uart_cmd`). DTR/RTS não são tratados pelo firmware (só hardware/ROM); GPIO12/13 não são tocados → o reset/gravação pela ROM do USB-Serial-JTAG continuam valendo, e `DL` também cai na ROM que escuta UART0 e USB.
  - v0.5: tabela própria (`partitions.csv`): nvs 0x9000, otadata 0xf000, phy 0x11000, **ota_0 sonda 0x20000** (1,5 MB), **ota_1 router 0x1A0000** (1,5 MB), zb_storage 0x320000, zb_fct 0x324000. A imagem mesclada deixa o otadata em 0xFF → boota a sonda. Comandos `DL` (LP_AON_SYS_CFG_REG 0x600B1034 bit30 FORCE_DOWNLOAD_BOOT + esp_restart → ROM na UART0 = D6/D7), `APP` (`OK,APP sonda <ver>, slot router: tem app|vazio`), `APP ROUTER`, `APP PROBE`. (O stub de teste da v0.5 saiu na v0.6.)
- `c6-router/` (v0.6) — ZigRouter: projeto PlatformIO próprio (`espressif32@6.9.0`, env `xiao_c6_router`), `partitions.csv` **idêntico** ao da sonda (o CI confere com `cmp`), app no ota_1. esp-zigbee-sdk **1.6 LTS (ZBOSS)** via `src/idf_component.yml` (`esp-zboss-lib`/`esp-zigbee-lib ~1.6.0`); a 2.x tem pilha nova da Espressif e pede IDF 5.5.6 — não usada. `CONFIG_ZB_ZCZR`, papel ROUTER, max_children 24, TX +20 dBm, steering primeiro no canal 25 e depois em todos, retry a cada 10 s; depois de LEAVE procura de novo. Endpoint 1 Range Extender: Basic (`TH` / `ZigRouter-C6` / swBuildId), Identify, Temperature Measurement (chip, reporta 10–300 s ou 0,5 °C). Antena padrão **EXT** (NVS `zr/ant`; `ANT INT|EXT`). Linhas: `Z,ver,estado,ch,pan,short,tx,ant,viz,routers,filhos,melhor_lqi,temp_dC,up_s,nlme,saidas` (1 s) e `V,short,ieee,tipo,rel,lqi,rssi,custo,idade` (10 s; rel P/F/I/N/A). Comandos PING, APP, APP PROBE, DL, ANT, NBR, LED, RESET ZB, KA. BOOT 5 s = sai da rede. LED: 2 Hz procurando; piscada curta a cada 3 s na rede; 10 Hz identify. Nunca imprime chave.
  - **v0.8 (instrumentado):** ping = `esp_zb_zdo_ieee_addr_req` ao 0x0000 a cada 30 s via `esp_zb_scheduler_alarm` (contexto da pilha), janela de 10 (sucesso e latência; sem resposta até o próximo = falha). Próximo salto: rota ativa para 0x0000 em `esp_zb_nwk_get_next_route`; sem rota e coordenador vizinho → 0x0000; senão 0xffff. Custo = `outgoing_cost` do vizinho do próximo salto (0 = desconhecido). **Nota de candidato** 40 (melhor LQI router/coord 60→0…200→40) + 30 (10 por router LQI ≥ 150, máx 3) + 20 (ping: 20×sucesso, −até 10 se média > 100 ms) + 10 (custo 1→10…7→0); ≥75 ÓTIMO, 50–74 BOM, 30–49 FRACO, <30 RUIM. Cluster próprio **0xFC10**, atributo 0x0000 `status` (octet string 22 B, v1: ver cabeçalho de `c6-router/src/main.c` e `z2m/zigrouter.mjs`), `report_attr` explícito ao coordenador (0x0000/ep1) a cada 60 s. Linha Z ganhou `,ping_n,ping_ok%(-1 = sem),ping_ms,prox_salto,custo,lqi_coord,nota` (23 campos).
  - `z2m/zigrouter.mjs`: converter externo do Z2M 2.x (`deviceAddCustomCluster('thZigRouter', 0xfc10)` + `temperature()` + `identify()` + fromZigbee do `status`); validado no PC carregando com zigbee-herdsman-converters 26.142 / herdsman 11.4 (`prepareDefinition` ok, decodificação ok). `ha/zigrouter-card.yaml`: cartão do HA. Os dois vão na release (zip `4-Z2M-e-HA/` e `zigrouter.mjs` solto).
  - `C6-zigrouter-completo-0x0.bin`: otadata gerado no CI com seq 2 (→ ota_1; CRC = `crc32(seq, 0xFFFFFFFF)`, como o otatool).
- `cardputer/` — Arduino via pioarduino `55.03.313` (Arduino 3.3 / IDF 5.5), M5Cardputer 1.1.1 + M5Unified. Envs: `cardputer_adv` (app), `t1_hello`, `t2_periph` (testes).
  - **Interface v0.7: menu em lista** (não mais TAB). Principal: Medir ponto (PONTOS; ENTER mede, `n` ponto novo → WALK; depois do resultado volta à lista com o próximo ponto escolhido) · Ao vivo (LIVE) · Router · Interferência (SURVEY) · Sistema (submenu: Atualizar/gravar C6 = SIST, Link e teste A/B = LINK, Monitor Wi-Fi, Log bruto, Fase com ENTER 2×, Procurar rede, Reiniciar). `;`/`.` navegam, ENTER ou `/` abre, `1`–`5` atalho; `` ` ``/TAB/DEL (DEL só onde não há texto) e `,` (no menu) voltam (`goBack()`). Barra de status: título, REC, canal, link (bolinha), SD, bateria (`M5.Power.getBatteryLevel`, 10 s). Títulos do menu em `FreeSans9pt7b` com `drawString` + datum; resto em Font0. Ícones desenhados com primitivas (`drawIcon`). Boot abre o menu (router → tela Router; sem C6 → Atualizar).
  - Telas internas: LIVE / WALK / PONTOS / SURVEY / LINK / ROUTER / SIST. ROUTER (v0.6; v0.8 mostra nota/ping/"via <vizinho> custo N" e grava esses campos no `router_nbr.csv`): lê Z/V do ZigRouter pelo cabo (`tryLink` aceita `Z,`; com router não faz SCAN no boot), vizinhos com nome do `devices.csv`, `e` antena, `n` NBR, ENTER → `router_nbr.csv` (ponto = seleção da PONTOS). Monitor Wi-Fi promíscuo no canal que cobre o Zigbee (`fz=2405+5*(zch-11)` → ch13 para Zigbee 25); no modo ESP-NOW roda quando o link está no canal 13, filtrando o MAC do C6. Se o link cair duas vezes logo depois de ligar o monitor, ele se desliga (conflito); tecla `w` liga/desliga.
  - LINK: teste A/B no cabo (A,B,A,B × 12 s; mede os últimos 9 s): perda de captura (frames_1s do H no cabo, ENOW ON × OFF) + perda ESP-NOW (seq). `j` troca a janela (2000/150, 1000/100, sempre). Grava `ab_test.csv`.
  - Score do WALK: 60 pts pelo melhor router (−95→0, −50→60) + 10 por router ≥ −80 dBm (máx 4). ≥75 ÓTIMO, 50–74 OK, 30–49 FRACO, <30 RUIM.
  - WALK v0.4: ponto escolhido do `points.txt` (`;`/`.` = setas; digitar filtra; `+ nome` = novo). Em 30 s: 4 BEACON (1/8/15/22 s) + 4 `ED 40` (4/11/18/25 s). Airtime: tx por MAC src (D/C/B len ou R bytes) e origem por NWK src (D com nft 0 ou O); mmWave = label com "mmW" no `devices.csv`. Interferência = max(ED: mediana −95→0 … −70→100; Wi-Fi: (max RSSI −85→0 … −50→100) × min(pps,100)/100); <25 baixa, 25–49 média, ≥50 ALTA. Resultado: página 1 nota/interf/mmW%/antes×depois, página 2 quem gera tráfego (`/`); nota digitada → `notes.csv`.
  - Fase baseline/depois em `phase.txt` (tela PONTOS, `b` 2×); coluna `phase` no `walk_summary.csv`; PONTOS mostra a última medição de cada fase por ponto.
  - Canal automático: sem `channel=` no `config.txt`, SCAN no boot e fica com o `pan=` (ou a rede com mais beacons). `s` na LINK refaz.
  - Sessão = boot (`last_session.txt`). CSV com cabeçalho antigo é renomeado para `<nome>_old<n>.csv`.
  - SIST (v0.5): `include/ghupdate.h` (API `releases/latest`, JSON varrido à mão, TLS `setInsecure` + SHA-256 contra `SHA256SUMS.txt`); `include/espflash.h` (protocolo SLIP da ROM: SYNC, CHANGE_BAUD 460800, SPI_ATTACH, SET_PARAMS 4 MB, FLASH_BEGIN/DATA 1 KB/END, MD5 da ROM, reboot por LP_AON bit31). O app não pode se regravar sob o Launcher → baixa para `/firmwares` e o Thomas instala pelo Launcher. Wi-Fi próprio em `/zigbee/wifi.txt` (o Launcher cifra o dele). Tecla na busca do C6 pula para a SIST.
  - SD `/zigbee`: `wifi.txt`, `c6/` (binários do C6), `devices.csv`, `config.txt` (`pan`, `channel` opcional, `rotation`), `points.txt`, `phase.txt`, `walk_summary.csv`, `walk_detail.csv`, `notes.csv`, `survey.csv`, `ab_test.csv`, `raw_<sessão>.csv`.

## Dial (DialOS) — porte do ZProbe (decisão do Thomas, 14/12/2026)
- O ZProbe do Dial (Waveshare ESP32-S3 Knob, repo `thomasoteixeira/dialos`) é a versão DialOS do app do Cardputer: mesmo `c6-probe`, mesmo protocolo (linhas `*XX` + ESP-NOW ZF2), mesmos arquivos em `/zigbee`, mesmas regras de nota e interferência. Transporte: ESP-NOW ou **USB** (o S3 do Dial é USB Host CDC-ACM do USB-Serial-JTAG do C6; o host abre com DTR=1, RTS=0). O Dial não tem UART livre para D6/D7.
- **Nada disso pode mudar o comportamento do Cardputer.**
- Mudança 1 (comandos pelo USB no c6-probe): feita na v0.7.1.
- Mudança 2 (gradual, **não passa à frente da v0.8**): `core/` em C/C++ puro, sem Arduino/IDF, testável no PC, com `CMakeLists.txt` próprio (o DialOS consome como componente ESP-IDF via submódulo ou idf_component com URL git): `zp_line` (parser + checksum `*XX`, montar comandos), `zp_zf2` (pacotes L/C/A, reenvio 70 ms/4 s, KA 3 s, busca 1↔13, perda por seq), `zp_model` (tabela por dispositivo), `zp_score` (nota 60+40, interferência 0–100, airtime), `zp_csv` (mesmos cabeçalhos). O Cardputer passa a usar o core sem mudar comportamento nem formato, em etapas pequenas, cada uma com release testável; testes de host no Actions (linhas reais, checksum ruim, nota/interferência com casos conhecidos).

## Lições aprendidas (não repetir)
- **M5Launcher 3.x**: instalação pelo WebUI/OTA grava o arquivo cru na partição de app → o arquivo principal tem que ser **app-only** (`firmware.bin`). Imagem mesclada/factory ali = boot loop. A imagem completa (`…-completo-esptool-0x0.bin`) é só para esptool em 0x0.
- **"APP: Flash Read Failed"** no Launcher foi **microSD falso de 128 GB** (gravações não persistiam). Não é o firmware. Usar cartão 16/32 GB de marca.
- `M5Cardputer.Display` é referência a `M5.Display`: criar o canvas com `M5Canvas canvas(&M5.Display)` (estático global) — senão crash na inicialização estática.
- M5GFX atual já aplica o offset de rotação do Cardputer/ADV: **não** usar `setRotation(1)`; usar `fixRotation()` de `include/bootdiag.h`.
- `bootdiag.h` guarda o estágio do boot em RTC_NOINIT e mostra o motivo do crash anterior; manter os `bd_mark()` no `setup()`.
- Usar `python -m esptool` (pip) no CI; o caminho antigo `tool-esptoolpy` quebra no pioarduino.
- Mac do usuário é Intel (sem Homebrew). C6 é gravado pelo Chrome (esptool-js) em 0x0; Cardputer pelo WebUI do Launcher (ele usa o iPhone).
- Mudar config no `sdkconfig.defaults` do C6 nem sempre vale: o PlatformIO impõe a tabela de partições (hoje `factory` 1 MB; app ~846 KB).

## Foco (regra do Thomas, 13/12/2026)
O firmware existe para **resolver a rede Zigbee de Araruama**: descobrir onde (e se) colocar routers C6 e medir o antes/depois. Funcionalidade que não ajuda a responder uma das 5 perguntas abaixo sai do caminho principal.
1. Onde está fraco? 2. Por quê (cobertura, router ruim, dispositivo tagarela, interferência)? 3. Onde pôr o C6 para cobrir o buraco com boa ligação à malha? 4. Melhorou (mesmos pontos, baseline × depois)? 5. Continua bom (routers C6 definitivos instrumentados reportando pelo próprio Zigbee ao Z2M/HA)?

## Linha de base lógica (Z2M, 13/12/2026)
- Tráfego: os **12 sensores mmWave `_TZE204_qasjif9e` geram ~97% das mensagens** (~0,8 msg/s cada, ~10 msg/s no total), inclusive de madrugada sem ninguém (reportam distância/iluminância o tempo todo). O resto da rede soma ~0,3 msg/s.
- Erros de rota: ~1.090 `ROUTE_ERROR_MANY_TO_ONE_ROUTE_FAILURE` em 5 dias de log; **~90% vêm desses mesmos 12 sensores** + os 2 interruptores TS0601 (Corredor Térreo Principal, Mezanino Escada Superior). 127 de um nwk 0x0447 (1095) que não está no `database.db`.
- Coordenador: `ASH_NCP_FATAL_ERROR` / adaptador reiniciou em 13/12 03:16.
- Mudos há semanas (bateria ou órfãos; o último LQI era razoável, então pode não ser rádio): Cozinha Temperatura (~125 d), Área Gourmet Porta Fundos Esquerda (~87 d) e Direita (~72 d), Lavanderia Temperatura (~37 d), Área Gourmet Temperatura (~35 d), Suíte Pomar Temperatura (~31 d), Lavanderia Porta (~17 d).
- LQI baixo no último salto (≤ 84): Mezanino Banheiro Superior Tomada 68, Suíte Lagoa Banheiro Tomada/Porta e Cama Direita 72–76, Suíte Master Varanda/Presença Banheiro 76, Suíte Master Cama Esquerda 84.
- Logs do Z2M giram a cada ~30 min (10 MB) por causa do volume; histórico curto.
- Histórico (Thomas): a rede já era muito ruim **antes** dos mmWave; melhorou quando eles entraram (mais routers), mas não resolveu.
- **Networkmap 13/12 13h41** (`/share/zigbee-baseline/networkmap-2026-12-13.json` no HA; analisar com `tools/z2m_networkmap_analise.js` dentro do container do Z2M):
  - Rede "plana e fraca": todo router chega ao coordenador em 1–2 saltos, mas praticamente **todo link tem custo máximo (7)**; não existe nenhum link forte.
  - **Assimetria no coordenador**: ele ouve os vizinhos bem (LQI 100–234), os vizinhos o ouvem mal (15–121). `transmit_power` **não está configurado** no Z2M (ember, EmberZNet 8.0.2, Sonoff Dongle Plus V2/EFR32MG21) — a doc do Z2M cita 5 dBm como padrão; o chip vai a 20 dBm. Ressalva: LQI de fabricantes diferentes não é comparável 1:1.
  - Saltos intermediários: 13 por mmWave, 10 por interruptores. Mais carregados: Cozinha Presença (7 routers dependem dele), Mezanino Int Corredor Superior (6), Suíte Superior Presença (3).
  - End devices: pais = 8 interruptores, 2 mmWave, 1 coordenador, 11 não encontrados (os mudos + filhos de routers que não responderam).
  - 47 de ~50 routers Tuya **não respondem a pedido de tabela de rotas** (Mgmt_Rtg); só a tabela de vizinhos (Mgmt_Lqi) funciona. Os C6 devem responder às duas.
- Experimentos baratos antes dos C6: `advanced.transmit_power: 20` no Z2M (reversível) e verificar se o dongle está com extensão USB e fora do rack metálico; repetir o networkmap e comparar.
- **13/12 15h15: `advanced.transmit_power: 20` aplicado no Z2M** (backup `configuration.yaml.bak-20261213-txpower`; reiniciou sem erro). O herdsman usa 5 dBm ao formar a rede quando o campo está vazio (`radioTxPower: transmitPower || 5`), então a rede provavelmente rodava a 5 dBm. Comparar com um networkmap novo à noite.
- **Resultado do transmit_power 20 (networkmap 13/12 23h30–00h00, `/share/zigbee-baseline/networkmap-2026-12-13-noite-tx20.json`)**: LQI com que os vizinhos ouvem o coordenador subiu em **todos** (+42 a +52; média 45 → 93, n=21); o coordenador ouve os vizinhos igual (esperado). Routers com caminho de custo ≤ 7 até o coordenador: 24 → 31; com 2 saltos (custo 14): 23 → 15. Novos vizinhos diretos: Suíte Lagoa Presença Banheiro, Lavabo Presença, Lavanderia Int Porta Externa/Interna, Suíte Lagoa Int Porta, Suíte Master Int Varanda. Erros de rota ainda inconclusivos (~83/h às 22–23h × ~90–110/h de dia; o próprio scan infla). Quem "carrega rotas" varia entre mapas por empate de custo — não usar como sinal forte.
- Dispositivo fantasma `0xa4c138d8736de4ff` (nwk 0x0447/1095) = **[Suíte Pomar] Interruptor Porta**: o nome continua no `configuration.yaml` e no HA (área suite_terreo_pomar), mas sumiu do `database.db` (já não estava no backup de 12/11; HA mexeu no registro em 30/10). Segue na rede roteando (vizinhos fortes na Suíte Pomar) e o Z2M ignora tudo dele (herdsman descarta device announce de desconhecido; só recria em `deviceJoined`, isto é, join/rejoin notificado ao trust center). Para voltar: permit join + religar a energia (pode gerar rejoin) ou, garantido, reset de fábrica no interruptor com permit join aberto — o nome volta sozinho pelo `configuration.yaml`.
- Leitura: dois problemas somados — **backbone fraco** (routers Tuya ruins, interruptores e mmWave) e **carga alta** dos mmWave (~0,6 msg/s cada, sem opção de reduzir no Z2M 2.14.4: o converter `ZY-M100-S_2` não expõe intervalo de relatório).

## Objetivo dos routers C6 (decisão do Thomas, 13/12/2026)
- **Os mmWave ficam** (presença confiável para luzes e segurança) e os interruptores Tuya também. Não propor trocá-los nem desligá-los.
- Os C6 viram o **backbone**: a malha deve passar a depender deles e não dos Tuya para rotear. Tuya ligado na tomada sempre roteia (não dá para desligar isso); o caminho é ter C6 bem posicionados, com links fortes, para que rotas e pais dos end devices passem a ser C6.
- KPI principal: **dependência de Tuya** = % das rotas até o coordenador e % dos end devices cujo pai/próximo salto é Tuya × C6 (via networkmap do Z2M: Mgmt_Lqi/Mgmt_Rtg). Junto: erros de rota/h, quedas, travamentos do coordenador.

## Roadmap focado (aprovado em 13/12/2026, substitui o anterior)
- **v0.3 — ESP-NOW confiável** (feita, falta testar em hardware).
- **v0.4 — Linha de base física de Araruama** (publicada como v0.4.0, falta testar em hardware)
  - Pontos fixos com nome (`/zigbee/points.txt`: cômodos + locais dos sensores problemáticos), notas digitadas, sessão marcada como baseline, tela antes × depois por ponto.
  - **Airtime por dispositivo** em cada ponto (quadros/s e % do tráfego por origem; marcar os mmWave).
  - Um número de interferência por ponto (ED do canal + Wi-Fi sobreposto); auto-detecção do canal/PAN.
  - Checksum no fim das linhas da UART (em vez de protocolo binário completo).
- **v0.5 — Atualização sem computador** (publicada como v0.5.0, falta testar em hardware; o Thomas escolheu publicar a linha de base antes, como v0.4): Cardputer baixa a última release do GitHub pelo Wi-Fi (repo será público); C6 gravado pelo Cardputer (ROM bootloader em D6/D7, inclusive a 1ª vez segurando BOOT; arquivo do SD) e C6 com dois apps (sonda + router) trocados por comando.
- **v0.6 — ZigRouter básico** (publicada como v0.6.0, falta testar em hardware): um bom router C6 (TX máximo, antena externa) com telemetria mínima, para o experimento "pôr C6 e medir a dependência de Tuya". O primeiro C6 segue como sonda independente.
- **v0.7 — Interface em menu** (pedido do Thomas, publicada como v0.7.0, falta testar em hardware): lista vertical com ícones e resumo ao vivo, telas agrupadas por tarefa, barra de status com bateria.
- **v0.7.1 — comandos pelo USB no c6-probe** (para o Dial; publicada, falta testar em hardware).
- **v0.8 — ZigRouter instrumentado e instalação** (publicada como v0.8.0, falta testar em hardware): vizinhos/LQI (Mgmt_Lqi), custo de rota, filhos, ping (sucesso/latência), nota de candidato 40/30/20/10; telemetria pelo próprio Zigbee (atributos próprios + converter externo no Z2M) → painel no HA e comparação contínua com a baseline.
- **Depois/junto da v0.8, gradual — `core/` compartilhado com o DialOS** (ver seção Dial).
- **Fora do caminho principal** (só se fizer falta): descoberta genérica de outras redes, sniffer com hex/PCAP, protocolo binário completo, modo CANAIS completo, WebUI no iPad, Dial.
- Baseline lógica de topologia: rodar o networkmap do Z2M (com rotas) fora do horário de uso e guardar o resultado para medir a "dependência de Tuya" antes e depois de cada C6.

## Status de testes em hardware
- **v0.3–v0.6: o Thomas testou e funcionou no geral** (14/12/2026); nem todas as funções foram exercitadas (ainda sem SD).
- v0.7.0: não testada.
- v0.8.0: não testada. A confirmar: report do cluster 0xFC10 chega ao Z2M e o converter abre; ping ZDO (sucesso/latência plausíveis); rota para 0x0000 aparece na tabela (many-to-one); networkmap com rotas mostra o C6.
- v0.7.1: não testada. A confirmar: comandos pelo USB (computador e Dial), saída USB sem travar quando o host não lê, gravação do C6 pela ROM do USB-Serial-JTAG com a sonda rodando.
- v0.1.5/0.1.6: app, T1 e T2 rodam no Cardputer ADV.
- v0.2.1: **ESP-NOW funcionou** (C6 ↔ Cardputer). UART/Grove ainda não testados. Walk test ainda não feito.
- v0.4.0: não testada (inclui tudo da v0.3.0).
- v0.6.0: não testada. A confirmar: build do ZBOSS 1.6 no IDF 5.3.1; entrada na rede de Araruama pelo Z2M (ember); TX +20 dBm/antena EXT; otadata da imagem completa liga no router; sensor de temperatura junto com o rádio.
- v0.5.0: não testada. A confirmar: `DL` pelo LP_AON leva o C6 à ROM; CHANGE_BAUD/MD5 da ROM do C6; download TLS no S3 sem PSRAM; troca de app.
- v0.3.0: não testada. Dúvidas a confirmar no hardware: polaridade do LED; se promíscuo + ESP-NOW convivem no S3; se a janela de sono do Wi-Fi funciona com a coexistência ligada no C6.
