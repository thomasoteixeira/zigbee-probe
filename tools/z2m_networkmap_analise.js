// Analisa o networkmap "raw" do Zigbee2MQTT (bridge/response/networkmap) e mede a
// "dependencia de Tuya": quem sao os vizinhos do coordenador, o melhor caminho de cada
// router ate ele, quem carrega mais rotas e quem e pai de cada end device.
// Uso (dentro do container do Z2M, que tem node):  node z2m_networkmap_analise.js /tmp/nm.json
// O arquivo de 13/12/2026 esta em /share/zigbee-baseline/networkmap-2026-12-13.json no HA.
// Obs.: LQI de fabricantes diferentes nao e diretamente comparavel; use como indicativo.
const d=JSON.parse(require('fs').readFileSync(process.argv[2]||'/tmp/nm.json')).data.value;
const N={};for(const n of d.nodes){let k='E';if(n.type==='Coordinator')k='COORD';else if(n.type==='Router'){if(/ZigRouter|ESP32|C6/i.test((n.modelID||'')+(n.friendlyName||'')))k='C6';else k=(n.modelID==='TS0601'&&/Presen/.test(n.friendlyName))?'MMW':'SW';}N[n.networkAddress]={name:n.friendlyName,k,fail:(n.failed||[]).join('+')};}
const hear={};const par={};
for(const l of d.links){const a=l.target.networkAddress,b=l.source.networkAddress;(hear[a]=hear[a]||{})[b]=Math.max(l.lqi,(hear[a]||{})[b]||0);if(l.relationship===1)par[b]=a;if(l.relationship===0)par[a]=par[a]??b;}
const q=(a,b)=>{const x=hear[a]?.[b],y=hear[b]?.[a];if(x==null&&y==null)return null;if(x==null)return y;if(y==null)return x;return Math.min(x,y);};
const cost=l=>{if(!l)return 99;const p=l/255;return Math.min(7,Math.max(1,Math.round(1/(p**4))));};
const R=Object.keys(N).filter(k=>N[k].k!=='E');
const dist={},prev={};for(const r of R)dist[r]=1e9;dist[0]=0;const U=new Set(R);
while(U.size){let u=null;for(const x of U)if(u===null||dist[x]<dist[u])u=x;U.delete(u);for(const v of U){const l=q(+u,+v);if(l==null||l<20)continue;const c=dist[u]+cost(l);if(c<dist[v]){dist[v]=c;prev[v]=u;}}}
const path=r=>{const p=[];let x=String(r);while(x!=='0'&&prev[x]!==undefined){p.push(x);x=String(prev[x]);}return x==='0'?p.reverse():null;};
const nm=k=>N[k]?N[k].name:'nwk'+k;
console.log('== VIZINHOS DO COORDENADOR (LQI coord ouve / vizinho ouve coord)');
for(const [k,a,b] of Object.keys(hear[0]||{}).map(k=>[k,hear[0][k],hear[k]?.[0]]).sort((a,b)=>b[1]-a[1]))console.log(String(a).padStart(4),String(b??'-').padStart(4),N[k]?.k||'?',nm(k));
console.log('== MELHOR CAMINHO ATE O COORDENADOR (custo, saltos, pior LQI)');
const through={},tally={};const rows=[];
for(const r of R){if(r==='0')continue;const p=path(r);if(!p){rows.push([999,0,0,N[r].k+' '+nm(r)+' : SEM CAMINHO']);continue;}let worst=255,pv='0';for(const x of p){worst=Math.min(worst,q(+pv,+x));pv=x;}for(const x of p.slice(0,-1)){through[x]=(through[x]||0)+1;tally[N[x].k]=(tally[N[x].k]||0)+1;}rows.push([dist[r],p.length,worst,N[r].k+' '+nm(r)+'  <=  '+p.slice(0,-1).reverse().map(x=>N[x].k+':'+nm(x)).join(' > ')]);}
rows.sort((a,b)=>b[0]-a[0]);for(const r of rows)console.log(String(r[0]).padStart(3),r[1],String(r[2]).padStart(3),r[3]);
console.log('== QUEM MAIS CARREGA ROTAS');for(const [k,c] of Object.entries(through).sort((a,b)=>b[1]-a[1]).slice(0,12))console.log(String(c).padStart(3),N[k].k,nm(k));
console.log('saltos intermediarios por tipo:',JSON.stringify(tally));
console.log('== PAI DOS END DEVICES');const pk={};
for(const k of Object.keys(N).filter(k=>N[k].k==='E')){const p=par[k];const t=p==null?'?':N[p]?.k||'?';pk[t]=(pk[t]||0)+1;console.log(t.padEnd(5),nm(k),' <- ',p==null?'(nao achado)':nm(p));}
console.log('pais por tipo:',JSON.stringify(pk));
