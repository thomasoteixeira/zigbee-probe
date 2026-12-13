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
- Antes de entregar, baixe os assets da release e confira com `python3 tools/idfverify.py <bin> [offset]` (checksum + SHA-256 do app, igual ao `esp_image_verify` do IDF). Para o C6 mesclado, o app começa em 0x10000.
- Nunca imprimir nem gravar a **network key** do Zigbee (está no `configuration.yaml` do Z2M no HA; nunca vai para o repo).
- Nada foi testado em hardware até o Thomas dizer que testou. Não afirme que funciona sem esse retorno.

## Hardware e pinos
- Cardputer ADV: header traseiro UART **G13/G15**; Grove **G1/G2**; SD SCK40/MISO39/MOSI14/CS12; teclado TCA8418 em I2C G8/G9; áudio ES8311.
- XIAO C6: link em **D6=GPIO16 (TX) / D7=GPIO17 (RX)** — são também a UART0 do bootloader ROM (útil para gravar o C6 pelo Cardputer na v0.5). RF switch: GPIO3 LOW liga; GPIO14 LOW = antena cerâmica, HIGH = U.FL.
- Cardputer `findProbe()` testa os pares {15,13},{13,15},{1,2},{2,1} e ESP-NOW ao mesmo tempo.

## Rede de Araruama (referência)
Zigbee2MQTT (adaptador ember, Sonoff Dongle Plus V2), **canal 25**, PAN **0x238b**, ext PAN 7f1a5e0c13ff54ff. ~73 dispositivos, ~50 routers (38 interruptores Tuya/Nova Digital + 12 sensores mmWave `_TZE204_qasjif9e`, roteadores fracos). Wi-Fi UniFi. `sd/zigbee/devices.csv` foi gerado do `database.db` do Z2M. Hipótese: o problema é mais qualidade dos routers do que cobertura.

## Arquitetura atual (v0.3.0)
- `c6-probe/` — ESP-IDF via PlatformIO `espressif32@6.9.0` (IDF 5.3.1), env `xiao_c6`. API `esp_ieee802154` em modo promíscuo; decodifica MAC/NWK (sem decriptar); beacon request (FCF 0x0803, cmd 0x07); survey ED 11–26.
  - Protocolo por linhas, 460800 8N1: `H,ver,ch,frames,drops,acks_1s,frames_1s,wch` · `D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee` · `C,…,cmd` · `B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan` (D/C/B só no cabo) · `R,ch,src,pan,n,rssi_med,rssi_max,lqi,flags,ieee` (resumo 1×/s, só ESP-NOW; flags 1 beacon, 2 dados, 4 cmd MAC) · `E,ch,avg,max` · `S,begin|end` · `N,estado,tx,txerr,rx,wch,int,win` · `OK,…`/`ERR,…`.
  - Comandos: `CH n`, `SURVEY`, `BEACON`, `ANT INT|EXT`, `ECHO 0|1`, `ENOW ON|OFF`, `ENOW WIN i j`, `WCH n`, `LED 0|1`, `KA`, `PING`.
  - ESP-NOW `ZF2`: `L`+seq16+linhas · `C`+seq8+cmd · `A`+seq8 (ACK; o Cardputer reenvia a cada 70 ms por até 4 s e o C6 só reconfirma os repetidos). Encontro no canal Wi-Fi 1 → Cardputer manda `WCH` para o canal monitorado (13 para Zigbee 25). O C6 volta ao 1 depois de 12 s sem comando/KA; o Cardputer manda `KA` a cada 3 s e caça alternando 1↔13. **Precisa** de `esp_wifi_set_ps(WIFI_PS_MIN_MODEM)` + `esp_coex_wifi_i154_enable()` (bug da v0.2.0). Janela do Wi-Fi: `esp_now_set_wake_window` + `esp_wifi_connectionless_module_set_wake_interval` (padrão 150 ms a cada 2000 ms; `ENOW WIN 0 0` = sempre acordado, como na v0.2). O primeiro comando pela UART desliga o ESP-NOW; depois só `ENOW ON/OFF`.
  - LED GPIO15 (ativo em LOW, a confirmar): 3 piscadas = boot; 10 Hz = survey; 5 piscadas = erro ESP-NOW; 1 s/1 s = sem quadro Zigbee há 5 s; fixo cintilando = cabo; 2 piscadas/2 s = ESP-NOW; 1 piscada/2 s = sozinho.
  - Saída espelhada no USB-Serial-JTAG quando há computador conectado.
- `cardputer/` — Arduino via pioarduino `55.03.313` (Arduino 3.3 / IDF 5.5), M5Cardputer 1.1.1 + M5Unified. Envs: `cardputer_adv` (app), `t1_hello`, `t2_periph` (testes).
  - Telas LIVE / WALK / SURVEY / LINK (TAB). Monitor Wi-Fi promíscuo no canal que cobre o Zigbee (`fz=2405+5*(zch-11)` → ch13 para Zigbee 25); no modo ESP-NOW roda quando o link está no canal 13, filtrando o MAC do C6. Se o link cair duas vezes logo depois de ligar o monitor, ele se desliga (conflito); tecla `w` liga/desliga.
  - LINK: teste A/B no cabo (A,B,A,B × 12 s; mede os últimos 9 s): perda de captura (frames_1s do H no cabo, ENOW ON × OFF) + perda ESP-NOW (seq). `j` troca a janela (2000/150, 1000/100, sempre). Grava `ab_test.csv`.
  - Score do WALK: 60 pts pelo melhor router (−95→0, −50→60) + 10 por router ≥ −80 dBm (máx 4). ≥75 ÓTIMO, 50–74 OK, 30–49 FRACO, <30 RUIM.
  - SD `/zigbee`: `devices.csv`, `config.txt` (`channel`, `pan`, `rotation`), `walk_summary.csv`, `walk_detail.csv`, `survey.csv`, `raw_<sessão>.csv`.

## Lições aprendidas (não repetir)
- **M5Launcher 3.x**: instalação pelo WebUI/OTA grava o arquivo cru na partição de app → o arquivo principal tem que ser **app-only** (`firmware.bin`). Imagem mesclada/factory ali = boot loop. A imagem completa (`…-completo-esptool-0x0.bin`) é só para esptool em 0x0.
- **"APP: Flash Read Failed"** no Launcher foi **microSD falso de 128 GB** (gravações não persistiam). Não é o firmware. Usar cartão 16/32 GB de marca.
- `M5Cardputer.Display` é referência a `M5.Display`: criar o canvas com `M5Canvas canvas(&M5.Display)` (estático global) — senão crash na inicialização estática.
- M5GFX atual já aplica o offset de rotação do Cardputer/ADV: **não** usar `setRotation(1)`; usar `fixRotation()` de `include/bootdiag.h`.
- `bootdiag.h` guarda o estágio do boot em RTC_NOINIT e mostra o motivo do crash anterior; manter os `bd_mark()` no `setup()`.
- Usar `python -m esptool` (pip) no CI; o caminho antigo `tool-esptoolpy` quebra no pioarduino.
- Mac do usuário é Intel (sem Homebrew). C6 é gravado pelo Chrome (esptool-js) em 0x0; Cardputer pelo WebUI do Launcher (ele usa o iPhone).
- Mudar config no `sdkconfig.defaults` do C6 nem sempre vale: o PlatformIO impõe a tabela de partições (hoje `factory` 1 MB; app ~846 KB).

## Roadmap (validado com o Thomas em 13/12/2026)
Ordem: **v0.3 → v0.4 → v0.5**, depois v0.6.
1. **v0.3 — ESP-NOW confiável**
   - ESP-NOW no mesmo canal Wi-Fi monitorado (ex.: 13), filtrando os próprios pacotes, para o Cardputer voltar a medir Wi-Fi no modo sem fio.
   - C6 envia **resumos por router 1×/s** em vez de cada frame.
   - Janelas: ouvir Zigbee com Wi-Fi parado (~1,8 s) e reportar (~0,2 s); comandos com reenvio até ACK.
   - **Teste A/B embutido** cabo × ESP-NOW no mesmo ponto, mostrando % de frames perdidos (meta < 5%). Cabo continua sendo a referência.
2. **v0.4 — Canais**
   - Auto-detecção da rede: varrer 11–26 com beacon request até achar o PAN; `config.txt` vira opcional.
   - Modo CANAIS por ponto: ED dos 16 canais Zigbee + ocupação Wi-Fi por canal 1–13 (hopping promíscuo) + lista de APs (canal, RSSI).
   - Relatório pontos × canais com recomendação. **Só medição pelo ar** (sem API do UniFi); depois o Claude compara com a configuração real do UniFi antes de propor mudanças.
   - Prioridade: ajustar canais dos APs (barato, reversível). Troca de canal Zigbee só com dados fortes. O Z2M (ember) faz broadcast de troca de canal, mas dispositivos a bateria/alguns modelos podem precisar re-parear. Ficar em canais ZLL 11/15/20/25.
3. **v0.5 — Atualização sem Mac**
   - Repo será **público** (decisão do Thomas; ele muda a visibilidade). Cardputer baixa a última release do GitHub pelo Wi-Fi e se atualiza.
   - C6 gravado pelo Cardputer: pelo cabo (C6 reinicia em modo download; ROM bootloader em D6/D7; arquivo do SD) e OTA via ESP-NOW (exige tabela com 2 partições OTA → uma última gravação pelo Mac).
   - Permite alternar o C6 entre ZigProbe e ZigRouter.
4. **v0.6 — Fase 2: C6 como router de teste** (aprovado entrar na **rede real**)
   - Firmware ZigRouter (esp-zigbee-sdk), permit join no Z2M; mede vizinhos/LQI nos dois sentidos, custo de rota até o coordenador, filhos, ping com taxa de sucesso e latência; 24–48 h no ponto candidato; telemetria via ESP-NOW e/ou HA. Sair da rede de forma limpa no fim. Evolui para o router definitivo.
- Transporte USB entre as placas: descartado (a v0.5 cobre).

## Status de testes em hardware
- v0.1.5/0.1.6: app, T1 e T2 rodam no Cardputer ADV.
- v0.2.1: **ESP-NOW funcionou** (C6 ↔ Cardputer). UART/Grove ainda não testados. Walk test ainda não feito.
- v0.3.0: não testada. Dúvidas a confirmar no hardware: polaridade do LED; se promíscuo + ESP-NOW convivem no S3; se a janela de sono do Wi-Fi funciona com a coexistência ligada no C6.
