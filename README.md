# TH Zigbee Field Analyzer — v0.10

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

**Primeira vez (v0.5):** copie a pasta `3-SD-raiz/zigbee/` do zip para a raiz do SD (já inclui `zigbee/c6/` com os binários do C6) e `CARDPUTER-zigbee-field.bin` para `/firmwares`; instale pelo Launcher. O C6 pode ser gravado pelo próprio Cardputer (abaixo) ou, como antes, pelo Chrome do Mac (https://espressif.github.io/esptool-js/, `C6-zigprobe-gravar-pelo-Mac-0x0.bin` em **0x0**).

### Atualização sem computador (Sistema → Atualizar / gravar C6)

Se o C6 ainda não tem firmware (ou está desligado), aperte qualquer tecla na tela "Procurando ZigProbe" para ir direto à tela de atualização.

- `n` escolhe a rede Wi-Fi e pede a senha (fica em `/zigbee/wifi.txt`, só no SD).
- `u` consulta a última versão; ENTER baixa e confere o SHA-256 de cada arquivo (o TLS não valida certificado; quem garante o arquivo é o hash). Desde a v0.11.1 o Cardputer não usa mais a API do GitHub: lê um `manifest.txt` pequeno (versão, SHA-256 e tamanho de cada arquivo) e baixa do `raw.githubusercontent.com` (branch `builds`, pasta `v<versão>/`); se falhar, tenta o download da release. Cada arquivo tem 6 tentativas, retomando de onde parou, e o Wi-Fi reconecta sozinho se cair. A tela mostra o sinal do Wi-Fi e a velocidade:
  - Cardputer → `/firmwares/zigbee-field-v<versão>.bin`. ENTER reinicia; instale esse arquivo pelo Launcher.
  - C6 → `/zigbee/c6/zigprobe-completo-0x0.bin` e `/zigbee/c6/zigrouter-0x1A0000.bin`.
- `c` grava a sonda no C6 **pelo cabo** (D6/D7/GND; leva ~40 s). Se o C6 já roda v0.5 e responde, ele entra sozinho no modo de gravação (comando `DL`). Na 1ª vez, ou se não responder: segure BOOT no C6, aperte e solte RESET, solte BOOT, e então ENTER. DEL cancela a procura.
- `t` grava o **ZigRouter** no slot do router. **Sem cabo (v0.9.1):** com o C6 rodando a sonda ligado pelo ESP-NOW, a própria sonda recebe o arquivo e grava o slot do router, conferindo o SHA-256 (~1 min); depois `a` liga o router. Precisa da sonda 0.9.6+ no C6 (a 1ª vez, grave a sonda pelo cabo ou pelo Chrome). Com cabo, continua pela ROM.
- `a` troca o app do C6: sonda ↔ router (comando `APP ROUTER` / `APP PROBE`; o C6 reinicia no outro app).

O C6 agora tem dois apps: sonda em `ota_0` (0x20000) e router em `ota_1` (0x1A0000). Gravar a imagem completa em 0x0 volta sempre para a sonda.

### ZigRouter (v0.6)

Router Zigbee de verdade para o XIAO C6 (esp-zigbee-sdk 1.6, pilha ZBOSS), feito para virar backbone da malha. TX +20 dBm, antena **interna** (cerâmica) por padrão desde a v0.9.4. **1 toque no BOOT** troca INT ↔ EXT e grava (LED pisca 1× = INT, 2× = EXT); também pela tecla `e` na tela Router.

- **C6 que vai ser router:** grave `C6-zigrouter-completo-0x0.bin` em 0x0 pelo Chrome do Mac (já liga no router; a sonda fica no outro slot). Ou, num C6 com a sonda, `a` em Sistema → Atualizar troca para o router.
- **Parear:** no Z2M, *Permit join* (de preferência só pelo coordenador ou pelo router mais próximo). O LED pisca 2×/s enquanto procura e dá 1 piscada curta a cada 3 s quando está na rede. Ele aparece como `TH ZigRouter-C6` (o Z2M vai chamar de "não suportado" até a v0.7 trazer o converter; mesmo assim ele roteia e mostra a temperatura do chip).
- **Sair da rede:** segure o BOOT do C6 por 5 s (ou `RESET ZB` pelo cabo). Ele volta a procurar.
- **Voltar para a sonda sem cabo (v0.9.1):** 3 toques curtos no BOOT do C6 (em até 3 s). A rede fica guardada: ao voltar para o router ele entra sozinho.
- **Tela ROUTER** (Cardputer pelo cabo D6/D7/GND): estado, canal, endereço, TX, antena, temperatura, e a tabela de **vizinhos com LQI/RSSI/custo**, routers primeiro (nome vindo do `devices.csv`). Verde ≥ 150, amarelo ≥ 90, vermelho abaixo. `e` troca a antena (fica gravado no C6), `n` pede os vizinhos agora, **ENTER grava um retrato** em `router_nbr.csv` com o ponto escolhido em Medir ponto.
- Para escolher onde instalar: ligue o router no ponto candidato, espere 1–2 min e grave o retrato. Bom ponto = vários routers com LQI alto, de preferência o coordenador ou outro C6 entre eles.
- **v0.8 — instrumentado:** a cada 30 s o router faz um *ping* ao coordenador (pedido ZDO) e guarda os 10 últimos; descobre o próximo salto até o coordenador e o custo desse link; calcula a **nota do ponto** e manda tudo ao Z2M a cada 60 s (1 mensagem/min).
- **Nota do ponto (0–100):** 40 pela ligação à malha (melhor LQI de router/coordenador vizinho: 60 → 0, 200 → 40) + 30 de redundância (10 por router com LQI ≥ 150, máx. 3) + 20 de ping ao coordenador (sucesso, menos até 10 se a média passar de 100 ms) + 10 pelo custo do próximo salto (1 → 10 … 7 → 0). ≥ 75 ÓTIMO, 50–74 BOM, 30–49 FRACO, < 30 RUIM. A tela Router mostra a nota, o ping e "via <vizinho> custo N"; espere uns 2 min (3 pings) antes de confiar.
- **Z2M e HA:** copie `4-Z2M-e-HA/zigrouter.mjs` (também está na release) para `/config/zigbee2mqtt/external_converters/`, reinicie o Z2M e dê *Reconfigure* no router. Ele vira um dispositivo suportado com sensores: nota, melhor LQI, routers fortes, LQI do coordenador, próximo salto e custo, ping (% e ms), filhos, erros de rede, uptime, TX, antena e temperatura. `zigrouter-card.yaml` é um cartão pronto para o painel (troque `zigrouter_sala` pelo nome do router). O router responde ao networkmap com rotas (Mgmt_Lqi e Mgmt_Rtg), ao contrário da maioria dos Tuya.

#### Instalar um ZigRouter definitivo
1. Grave `C6-zigrouter-final-0x0.bin` (v0.10+; só o router, o outro slot fica livre para o OTA) no C6 pelo Chrome em 0x0, ligue numa fonte USB boa (5 V/1 A) e pareie (*Permit join*). Dê a ele um nome no Z2M (ex.: `zigrouter_sala`). O `C6-zigrouter-completo-0x0.bin` (router + sonda) é para o C6 de bancada.
2. Escolha o lugar: com o Cardputer pelo cabo, deixe 2–3 min em cada candidato e grave o retrato (ENTER). Prefira nota ≥ 75, ≥ 2 routers fortes e, de preferência, o coordenador ou outro C6 como próximo salto. Entre o buraco e a malha boa, mais perto da malha boa.
3. Depois de instalado, acompanhe a nota e o ping no HA. Rode o networkmap (com rotas) à noite e compare a dependência de Tuya com a baseline.

#### Atualizar os ZigRouters pelo Z2M (OTA, v0.10)
1. Uma vez só, no `configuration.yaml` do Z2M:
   ```yaml
   ota:
     zigbee_ota_override_index_location: https://github.com/thomasoteixeira/zigbee-probe/releases/latest/download/zigrouter-ota-index.json
   ```
   e o `zigrouter.mjs` da v0.10 em `external_converters` (ele declara OTA). Reinicie o Z2M.
2. Router que ainda está < 0.10 não tem o cluster OTA: grave a 0.10 uma vez (Chrome, cabo ou Cardputer) e dê **Interview** no Z2M para ele ver o cluster.
3. Daí em diante: aba **OTA** do Z2M → *Check* → *Update* (cada router leva uns 15–40 min; de madrugada é melhor). O router grava o outro slot e reinicia; se o coordenador não responder a um ping antes do próximo reinício, ele volta sozinho para a versão anterior (rollback; só com o bootloader da 0.10+, isto é, gravado pela imagem final/completa).
4. Num C6 com a sonda no outro slot, o OTA apaga a sonda (o router instalado fica sozinho). Não atualize o C6 de bancada pelo Z2M.

- Trocar de app (`APP PROBE`) não tira o router da rede: a rede fica na partição `zb_storage`, que a sonda não toca.

**SD:** a pasta `zigbee/` (`devices.csv`, `config.txt`, `points.txt`) fica na raiz do cartão.

No boot, o Cardputer acha o canal sozinho: manda beacon request de 11 a 26 e fica com a rede do `pan=` do `config.txt` (ou com a que mais respondeu). Uma linha `channel=25` no `config.txt` desliga a detecção. Na tela LINK, `s` procura de novo.

## Uso

Menu em lista (v0.7): `;` e `.` escolhem, **ENTER** (ou `/`) abre, números `1`–`6` abrem direto. **`` ` `` (ESC)**, **DEL** ou **TAB** voltam um nível. No topo, sempre: canal, link com o C6 (bolinha verde/vermelha, `cabo` ou `EN13`), SD e bateria.

1. **Medir ponto** — lista dos pontos com a nota **antes** (baseline) e **depois** e a diferença; embaixo, interferência e % dos mmWave antes → depois. ENTER mede o ponto escolhido (30 s parado); `n` mede um ponto novo (digite o nome; a lista filtra). Cada medição dá:
   - **nota de cobertura** (routers ouvidos, abaixo);
   - **interferência** 0–100: o pior entre a energia no canal Zigbee (o C6 mede 4× durante o ponto) e o Wi-Fi sobreposto. Abaixo de 25 é baixa, 25–49 média, 50 ou mais ALTA;
   - **quem gera o tráfego**: quadros por origem e % do total; mmWave em laranja. `/` troca de página.
   - Depois do resultado dá para **digitar uma nota** (ex.: "porta aberta"). ENTER salva e volta à lista com o **próximo ponto** já escolhido.
2. **Ao vivo** — quem está sendo ouvido, por RSSI. `R` router, `E` end device, `C` coordenador; `ar` = % do tempo com o canal ocupado; à direita, Wi-Fi sobreposto. `b` beacon, `l` log bruto, `r` zera, `w` monitor Wi-Fi.
3. **Router** — ZigRouter pelo cabo (acima).
4. **Interferência** — energia nos canais Zigbee 11–26 (C6) + APs Wi-Fi por canal.
5. **Redes A × B** (v0.11) — compara, em cada ponto, a rede atual (A) com a rede nova do 2º coordenador (B), abaixo.
6. **Sistema** — Atualizar / gravar C6 (tela de atualização acima) · Link e teste A/B · Monitor Wi-Fi · Log bruto · **Fase** (BASELINE ↔ DEPOIS, ENTER duas vezes) · Procurar rede · Reiniciar.

### Roteiro sugerido

1. Fase **BASELINE**: percorra todos os pontos do `points.txt`. Dá para repetir um ponto; vale a última medição.
2. Mude algo (ex.: reduzir os reports dos mmWave no Z2M, ou instalar um router).
3. Fase **DEPOIS** (`b` 2× na tela PONTOS): percorra os mesmos pontos e veja a diferença na tela PONTOS.

### Nota do ponto (0–100)

- 60 pts: qualidade do melhor router ouvido (−95 dBm = 0, −50 dBm = 60).
- 40 pts: redundância, 10 por router ouvido a −80 dBm ou melhor (máx. 4).
- ≥75 ÓTIMO · 50–74 OK · 30–49 FRACO · <30 RUIM.

Para escolher onde instalar um router novo: o ponto bom é **antes** do buraco, com nota ≥ 60 e pelo menos 2 routers ≥ −80 dBm.

### Redes A × B (v0.11)

Para dividir a rede com um 2º coordenador (rede B) e decidir quem migra. Em cada ponto, parado na altura do dispositivo:

- ENTER mede (~25 s). A sonda faz 8 rodadas de `CMP a b`: em cada canal, beacon request (todo router e o coordenador respondem, com profundidade e vaga para filhos) e 40 leituras de energia. Fica ~1,2 s fora do canal A por rodada.
- Resultado lado a lado: nota de cada rede (mesma regra 60 + 40 do ponto; −5 por salto além de 2, máx −15; −5/−10 com energia média/alta), routers ouvidos e bons (≥ −80 dBm), melhor router, coordenador, vagas para end device, energia.
- Veredito para **router** (na tomada) e para **bateria**:
  - **migra**: B ≥ A + 15, ou A < 50 e B ≥ 50;
  - **fica**: A ≥ 50;
  - **depois**: as duas fracas, ou (bateria) nenhum router de B ≥ −85 dBm com vaga para filho;
  - **sem B**: a rede B não responde aqui.
- "A fica fraca aqui": nesse ponto sobra no máximo 1 router bom de A; migrar os routers dali enfraquece quem fica.
- `/` mostra os dispositivos da rede A do cômodo (pelo `[Cômodo]` do nome no `devices.csv`) com o veredito e todos os routers ouvidos (A/B, RSSI, profundidade, "cheio" = sem vaga).
- Sem ZigRouter, a rede B cresce com quem migra: comece pelos **routers** perto do coordenador B que deram "migra", meça de novo e avance. Bateria só depois que houver router de B com vaga por perto.
- Rede B: `pan2=` e `channel2=` no `config.txt`, ou `s` na tela (SCAN; fica com a outra rede que mais respondeu). Opcional: `devices_b.csv` (mesmo formato, gerado do Z2M da rede B) dá nome aos routers de B.
- Precisa da sonda ≥ 0.11. Pelo cabo é melhor: o ESP-NOW fica no Wi-Fi 13, que encosta nos canais Zigbee 22–26.

Canal da rede B: use a tela **Interferência** na lavanderia (energia em 11–26 e Wi-Fi por canal). Pelo UniFi (23/12/2026): 5 APs no Wi-Fi 1 e 2 no 6, nenhum no 11; a vizinhança tem bastante coisa no 11.

## Arquivos gerados no SD (`/zigbee`)

- `walk_summary.csv`: uma linha por ponto: fase, transporte, nota, routers, melhor link, coordenador, quadros/s, % de ar, % do tráfego gerado pelos mmWave, energia no canal (mediana, máximo, % ocupado), Wi-Fi e interferência. Se o arquivo for da v0.3 (outro cabeçalho), ele vira `walk_summary_old1.csv`.
- `walk_detail.csv`: cada dispositivo em cada ponto: RSSI (mediana, máximo, amostras), quadros e bytes transmitidos, quadros originados, se é mmWave.
- `notes.csv`: notas digitadas.
- `phase.txt`, `last_session.txt`: fase atual e número da última sessão.
- `survey.csv`: energia por canal + APs Wi-Fi sobrepostos.
- `raw_<sessão>.csv`: log bruto do C6 (opcional, tecla `l`).
- `ab_test.csv`: resultados do teste A/B.
- `redes.csv` (v0.11): uma linha por medição Redes A × B: canais/PANs, rodadas, qualidade, nota e detalhes de cada rede, vereditos (router, bateria) e motivo.
- `redes_disp.csv` (v0.11): cada dispositivo da rede A do cômodo do ponto, com o veredito.

## Protocolo C6 → Cardputer (texto; cabo 460800 8N1 ou ESP-NOW)

Desde a v0.7.1 o C6 também aceita os comandos pelo **USB** (computador ou o Dial): mesma sintaxe do cabo, resposta no USB e no cabo. O primeiro comando pelo cabo ou USB desliga o ESP-NOW (menos `ENOW`/`WCH`).

Toda linha termina em `*XX` (XOR dos caracteres antes do `*`, em hex). Linha com checksum errado é descartada e contada na tela LINK. Os comandos do Cardputer também vão com `*XX`.

```
H,ver,ch,frames,drops,acks_1s,frames_1s,wch,air_us,up_s,undec,agg_over
N,estado,tx,txerr,rx,wch,intervalo,janela
D,ch,rssi,lqi,pan,macsrc,macdst,nwksrc,nwkdst,radius,nft,ieee,len   (só cabo)
C,ch,rssi,lqi,pan,macsrc,macdst,cmd,len                              (só cabo)
B,ch,rssi,lqi,pan,src,rcap,depth,edcap,extpan,len                    (só cabo)
R,ch,src,pan,n,rssi_med,rssi_max,lqi,flags,ieee,bytes                (só ESP-NOW, 1×/s, por transmissor)
O,ch,nwksrc,pan,n                                                    (só ESP-NOW, 1×/s, por origem)
E,ch,avg,max
I,ch,n,avg,p50,p90,max,busy%
P,ch,pan,extpan,n,rssi_max
K,ch,pan,src,rssi,lqi,depth,rcap,edcap                               (só durante CMP, cabo e ESP-NOW)
S,begin|end|scan_begin|scan_end|cmp_begin|cmp_end
```
Comandos: `CH n`, `SURVEY`, `SCAN`, `CMP a b` (v0.11: beacon request + ED 40 em cada um dos dois canais, volta ao canal atual), `ED [n]`, `BEACON`, `ANT INT|EXT`, `ECHO 0|1`, `ENOW ON|OFF`, `ENOW WIN i j`, `WCH n`, `LED 0|1`, `KA`, `PING`.

Pacotes ESP-NOW `ZF2`: `L`+seq16+linhas (C6→Cardputer), `C`+seq8+comando, `A`+seq8 (confirmação). Desde a v0.9.6 a sonda obedece a um controlador por vez (Cardputer **ou** Dial): o outro recebe `Y`+seq8 ("ocupada"); o dono perde a vez com 12 s sem KA. Cardputer e Dial ficam com a sonda que ouviram primeiro.
