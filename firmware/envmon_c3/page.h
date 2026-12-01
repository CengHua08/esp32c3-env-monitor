// 网页界面（与 envmon_c3.ino 同目录，Arduino IDE 会自动包含）
// 纯本地资源，不依赖 CDN，断网也能打开
static const char PAGE_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#0b1220">
<title>封闭空间环境监测终端</title>
<style>
:root{--bg:#0b1220;--card:#151f33;--txt:#e6edf7;--dim:#8fa3bf;--line:#24324a;--blue:#38bdf8;--orange:#f59e0b}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
.wrap{max-width:960px;margin:0 auto;padding:16px}
header{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
h1{font-size:18px;margin:0}.badge{font-size:12px;padding:4px 10px;border-radius:999px;background:#1e293b;color:var(--dim)}
.banner{margin:14px 0;padding:14px 16px;border-radius:12px;background:#14532d;font-weight:600;transition:.2s}
.banner.l1{background:#78350f}.banner.l2{background:#7f1d1d}.banner.l3{background:#450a0a}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(148px,1fr));gap:10px}
.card{background:var(--card);border-radius:12px;padding:14px}
.k{font-size:12px;color:var(--dim)}.v{font-size:26px;font-weight:700;margin-top:4px}
.v small{font-size:13px;color:var(--dim);font-weight:400}
.sub{font-size:11px;color:var(--dim);margin-top:6px}
canvas{width:100%;height:160px;background:var(--card);border-radius:12px;margin-top:10px;display:block}
section{margin-top:18px}h3{font-size:14px;margin:0 0 8px}
.row{display:flex;gap:10px;flex-wrap:wrap;align-items:flex-end}
label{font-size:12px;color:var(--dim);display:flex;flex-direction:column;gap:4px}
input,select{width:112px;background:#0f172a;border:1px solid var(--line);color:var(--txt);border-radius:8px;padding:8px;font-size:14px}
button{background:#2563eb;border:0;color:#fff;padding:9px 14px;border-radius:9px;font-size:14px;cursor:pointer}
button.ghost{background:#1e293b}button.danger{background:#b91c1c}
.foot{color:var(--dim);font-size:11px;margin-top:16px;line-height:1.8;border-top:1px solid var(--line);padding-top:10px}
.log{font-size:12px;color:var(--dim);margin-top:8px;line-height:1.7;white-space:pre-wrap}
.log2{font-size:12px;color:var(--dim);margin-top:10px;line-height:1.7;white-space:pre-wrap}
.hint{font-size:11px;color:var(--dim);margin-top:4px}
.badge.l{display:block;width:fit-content;margin-bottom:8px}
.toast{position:fixed;left:50%;bottom:24px;transform:translateX(-50%);background:#1e293b;color:var(--txt);
  padding:10px 16px;border-radius:10px;font-size:13px;opacity:0;transition:.25s;pointer-events:none;max-width:88vw;z-index:9}
.toast.on{opacity:1}
.toast.bad{background:#7f1d1d}
</style></head><body><div class="wrap">
<header><h1>封闭空间多源环境监测终端</h1><span class="badge" id="net">连接中…</span></header>
<div class="banner" id="banner">系统启动中…</div>
<div class="grid">
<div class="card"><div class="k">温度 (SHT30)</div><div class="v" id="t">–<small>°C</small></div><div class="sub" id="st">–</div></div>
<div class="card"><div class="k">湿度</div><div class="v" id="h">–<small>%RH</small></div><div class="sub" id="sh">–</div></div>
<div class="card"><div class="k">光照</div><div class="v" id="lux">–<small>lx</small></div><div class="sub" id="sl">–</div></div>
<div class="card"><div class="k">MQ-2 可燃气体</div><div class="v" id="mq2">–</div><div class="sub" id="s2">–</div></div>
<div class="card"><div class="k">MQ-135 空气质量</div><div class="v" id="mq135">–</div><div class="sub" id="s135">–</div></div>
<div class="card"><div class="k">安全评分</div><div class="v" id="score">–</div><div class="sub" id="ss">–</div></div>
</div>
<canvas id="chart"></canvas>
<section><h3>阈值配置</h3><span class="badge l" id="health">–</span>
<div class="row">
<label>MQ-2阈值<input id="th2" type="number" placeholder="0=自适应"></label>
<label>MQ-135阈值<input id="th135" type="number" placeholder="0=自适应"></label>
<label>温度上限<input id="tht" type="number" step="0.1"></label>
<label>湿度上限<input id="thh" type="number" step="1"></label>
<label>光照提示下限<input id="thl" type="number" step="1"></label>
</div>
<div class="row" style="margin-top:12px">
<button onclick="save()">保存配置</button>
<button class="ghost" onclick="relearn()">重新学习基线</button>
<button class="danger" onclick="silence()">消警 60 秒</button>
</div>
<div class="hint">阈值填 0 表示使用自适应基线；光照只做提示，不参与分级/报警。保存后写入 NVS，断电不丢。</div>
<div class="log2" id="baseinfo"></div>
<div class="log" id="log"></div>
<div class="toast" id="toast"></div>
</section>
<section><h3>WiFi 连接（STA，可选）</h3><span class="badge l" id="wifistate">未连接</span>
<div class="row">
<label>周边网络<select id="ssidSel" style="width:190px"><option value="">— 先点扫描 —</option></select></label>
<label>WiFi 名称<input id="ssid" style="width:170px" placeholder="也可手动输入"></label>
<label>密码<input id="wifipass" type="password" style="width:170px" placeholder="开放网络留空"></label>
</div>
<div class="row" style="margin-top:12px">
<button class="ghost" onclick="scanWifi()">扫描周边WiFi</button>
<button onclick="connectWifi()">连接并保存</button>
<button class="danger" onclick="forgetWifi()">忘记已保存WiFi</button>
</div>
<div class="hint">设备始终保留 EnvMon-C3 热点作为保底。扫描列表按网络名去重、按信号从强到弱排列；连接成功后凭据写入 NVS，重启自动重连；掉线 10 秒自动重连，换网失败保留原配置。</div>
</section>
<div class="foot" id="foot"></div>
</div>
<script>
const $=id=>document.getElementById(id);
const fmt=(v,n)=>(v==null||isNaN(v))?'–':Number(v).toFixed(n);
async function tick(){
  try{
    const d=await (await fetch('/api/data')).json();
    $('t').innerHTML = d.sht ? fmt(d.t,1)+'<small>°C</small>' : '–';
    $('h').innerHTML = d.sht ? fmt(d.h,0)+'<small>%RH</small>' : '–';
    $('lux').innerHTML = d.bh ? fmt(d.lux,0)+'<small>lx</small>' : '–';
    $('mq2').textContent=d.mq2;
    $('mq135').textContent=d.mq135;
    $('score').textContent=d.score;
    // 这张卡片是“温度 (SHT30)”，副行必须说 SHT30 的状态，
    // 原来看的是 d.r2/d.v2（MQ-2 的原始值和电压），容易被误读成温度传感器数据
    $('st').textContent = d.sht ? 'SHT30 正常' : 'SHT30 离线 · 自动重连中';
    // 地址取实际应答的那个（0x44 或 0x45），离线时不要继续声称"精度 ±0.3℃"
    $('sh').textContent = d.sht
      ? ('I2C 0x' + Number(d.shta||0).toString(16).toUpperCase() + ' · 精度 ±0.3℃')
      : '地址无应答 · 自动重连中';
    $('sl').textContent = d.bh ? (d.luxlow ? '光照偏低（提示，不报警）' : 'BH1750 正常')
                               : 'BH1750 离线 · 自动重连中';
    $('s2').textContent='基线 '+d.base2+' · '+(d.base2?fmt(d.u2,2)+'×':'–')+' · 阈值 '+d.e2;
    $('s135').textContent='基线 '+d.base135+' · '+(d.base135?fmt(d.u135,2)+'×':'–')+' · 阈值 '+d.e135;
    $('ss').textContent='报警 '+d.alarms+' 次 · 复位 '+d.rst;
    const b=$('banner'); b.className='banner'+(d.lv?' l'+d.lv:'');
    const tr = d.trend2&&d.trend135 ? ' · 双通道趋势预警' : d.trend2 ? ' · MQ-2 趋势预警'
             : d.trend135 ? ' · MQ-135 趋势预警' : '';
    b.textContent = d.warmup ? ('传感器预热中 '+d.warmpct+'% · 气体报警与蜂鸣已屏蔽（温湿度/故障检测正常）'+(d.lv?' · 当前 '+d.lv+' 级':'') )
      : d.learning ? ('基线学习中 '+d.learn+'%（保持环境正常）')
      : (d.lv ? ('级别 '+d.lv+' · '+(d.reason||'').trim()+tr) : ('环境正常 · 安全评分 '+d.score+tr));
    // AP 模式下 WiFi.RSSI() 恒为 0，显示出来会让人误以为信号很差
    $('net').textContent = d.sta ? (d.ip+' · RSSI '+d.rssi+' dBm · 运行 '+d.up+'s')
                                 : (d.ip+' · AP 模式 · 运行 '+d.up+'s');
    $('health').textContent='SHT '+(d.sht?'✓':'✗')+' · BH '+(d.bh?'✓':'✗')
      +' · MQ2 '+(d.mq2ok?'✓':'✗')+' · MQ135 '+(d.mq135ok?'✓':'✗')
      +' · OLED '+(d.oled?'✓':'✗')+' · 基线 '+(d.baseok?'✓':'✗')+' · 堆 '+d.heap;
    $('foot').textContent='复现自 esp32-env-monitor (MIT)，已完成 ESP32-C3 移植与算法改造 · 本机 http://'+d.ip+' · http://envmon-c3.local';
    setWifiState(d);watchWifiOp(d);
  }catch(e){$('net').textContent='连接中断，正在重试…'}
}
let toastT=0;
function toast(msg,bad){
  const el=$('toast'); el.textContent=msg; el.className='toast on'+(bad?' bad':'');
  clearTimeout(toastT); toastT=setTimeout(()=>{el.className='toast'+(bad?' bad':'');},2400);
}
async function loadCfg(){
  try{
    const c=await (await fetch('/api/config')).json();
    $('th2').value=c.th2;$('th135').value=c.th135;
    $('tht').value=c.tht;$('thh').value=c.thh;$('thl').value=c.thl;
    // 基线信息写自己的节点：原来和“最近报警”共用 #log，10 秒后互相覆盖
    $('baseinfo').textContent='基线: MQ-2 '+c.base2+' / MQ-135 '+c.base135
      +'（'+(c.baseok?'已学习':'未学习')+'） · 温度下限 '+c.lo+'°C · 湿度下限 '+c.lh+'%';
  }catch(e){}
}
async function save(){
  // 空输入必须先拦下来：后端 toFloat("") = 0，温度上限存成 0℃ 会立刻触发 3 级高温报警
  const fields={th2:'MQ-2阈值',th135:'MQ-135阈值',tht:'温度上限',thh:'湿度上限',thl:'光照提示下限'};
  for(const id in fields){
    const v=$(id).value.trim();
    if(v===''){ toast('✗ '+fields[id]+'不能为空',true); $(id).focus(); return; }
    if(!/^[+-]?\d*\.?\d+$/.test(v)){ toast('✗ '+fields[id]+'只能填数字',true); $(id).focus(); return; }
  }
  const p=new URLSearchParams({th2:$('th2').value,th135:$('th135').value,
    tht:$('tht').value,thh:$('thh').value,thl:$('thl').value});
  try{
    const r=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p});
    const j=await r.json();
    if(j.ok) toast('✓ 已保存到 NVS，断电不丢'); else toast('✗ '+(j.err||'保存被拒绝'),true);
  }catch(e){ toast('✗ 保存失败：'+e,true); }
  loadCfg();
}
async function relearn(){
  try{
    const r=await fetch('/api/relearn',{method:'POST'}); const j=await r.json();
    if(j.ok) toast('✓ 已开始重学基线，30s 内保持环境正常');
    else toast('✗ '+(j.msg||'重学被拒绝'),true);
  }catch(e){ toast('✗ 请求失败',true); }
}
async function silence(){
  try{ await fetch('/api/silence',{method:'POST'}); toast('✓ 已静音 60 秒，等级仍照常记录'); }
  catch(e){ toast('✗ 请求失败',true); }
}
const cv=$('chart'),ctx=cv.getContext('2d');
function resize(){const r=devicePixelRatio||1;cv.width=cv.clientWidth*r;cv.height=160*r;ctx.setTransform(r,0,0,r,0,0);}
resize();addEventListener('resize',resize);
function draw(csv){
  const rows=csv.trim().split('\n').slice(1).map(l=>l.split(',').map(Number)).filter(a=>a.length>=7);
  const W=cv.clientWidth,H=160;ctx.clearRect(0,0,W,H);
  ctx.strokeStyle='#24324a';ctx.lineWidth=1;
  for(let i=0;i<=4;i++){const y=10+i*(H-20)/4;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(W,y);ctx.stroke();}
  if(rows.length<2)return;
  let max=1;rows.forEach(r=>{max=Math.max(max,r[1],r[2])});
  const px=i=>i/(rows.length-1)*(W-4)+2, py=v=>H-10-(v/max)*(H-20);
  const line=(idx,color)=>{ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();
    rows.forEach((r,i)=>{i?ctx.lineTo(px(i),py(r[idx])):ctx.moveTo(px(i),py(r[idx]))});ctx.stroke();};
  line(1,'#38bdf8');line(2,'#f59e0b');
  ctx.fillStyle='#8fa3bf';ctx.font='11px system-ui';
  ctx.fillText('MQ-2',6,14);ctx.fillStyle='#38bdf8';ctx.fillRect(38,6,10,3);
  ctx.fillStyle='#8fa3bf';ctx.fillText('MQ-135',60,14);ctx.fillStyle='#f59e0b';ctx.fillRect(106,6,10,3);
  ctx.fillStyle='#8fa3bf';ctx.fillText('峰值 '+max,W-70,14);
}
async function hist(){try{draw(await (await fetch('/api/hist')).text())}catch(e){}}
async function log(){
  try{
    const t=await (await fetch('/api/log')).text();
    const lines=t.trim().split('\n').slice(1).slice(-3);
    if(lines.length) $('log').textContent='最近报警:\n'+lines.map(l=>l.split(',').slice(0,4).join(' · ')).join('\n');
  }catch(e){}
}
let wifiOpLast=null;   // null=尚未取基线：刷新页面时不回放上一次换网结果
function setWifiState(d){
  const ph=d.wifiphase||'offline';
  const map={offline:'未连接',scanning:'扫描中…',connecting:'连接中…',online:'已连接'};
  let t=map[ph]||ph;
  // 掉线后的 10s 宽限期内 phase 仍是 online，但 STA 已经没了；
  // 此时不能拿 softAP 的 192.168.4.1 冒充 STA 地址（会显示成 MyCampus · 192.168.4.1）
  if(ph==='online' && d.sta) t=(d.wifissid||'STA')+' · '+d.ip+' · RSSI '+d.rssi+' dBm';
  else if(ph==='online') t=(d.netmsg||'连接中断，重连中…');
  else if(d.netmsg) t+=' · '+d.netmsg;
  $('wifistate').textContent=t;
}
// 后台换网结果只在状态变化时弹一次（/api/data 每秒轮询，wifiop 会一直保持上次结果）
function watchWifiOp(d){
  const op=d.wifiop||'none';
  if(wifiOpLast===null){ wifiOpLast=op; return; }   // 首次只记基线，不弹历史结果
  if(op===wifiOpLast) return;
  wifiOpLast=op;
  if(op==='ok'){ toast('✓ 已连接 '+(d.wifiopssid||'')+'，IP '+d.ip); $('wifipass').value=''; }
  else if(op==='fail') toast('✗ 连接 '+(d.wifiopssid||'')+' 失败，已保留原 WiFi 配置',true);
}
let scanTimer=0, scanSeq=0;
async function scanWifi(){
  // 每次点击开启新一代扫描：清掉旧定时器并让在途的旧请求失效，
  // 否则连点会留下两条轮询链，先完成的那条 scanDelete 后，另一条又触发新扫描
  const seq=++scanSeq;
  clearTimeout(scanTimer);
  const sel=$('ssidSel');
  sel.innerHTML='<option value="">扫描中…</option>';
  const poll=async()=>{
    if(seq!==scanSeq) return;
    try{
      const d=await (await fetch('/api/scan')).json();
      if(seq!==scanSeq) return;
      if(d.scanning){ scanTimer=setTimeout(poll,1200); return; }
      const list=d.list||[];
      sel.textContent='';
      const h=document.createElement('option'); h.value=''; h.textContent='— 共 '+list.length+' 个，点选填入 —'; sel.appendChild(h);
      list.forEach(s=>{
        const o=document.createElement('option'); o.value=s.s;
        o.textContent=s.s+' ('+s.q+'dBm'+(s.open?' · 开放':'')+')'; sel.appendChild(o);
      });
      if(!list.length) toast('未扫描到网络，可手动输入名称',true);
    }catch(e){ if(seq===scanSeq) toast('✗ 扫描失败',true); }
  };
  poll();
}
async function connectWifi(){
  const s=$('ssid').value.trim(), p=$('wifipass').value;
  if(!s){ toast('请选择或输入 WiFi 名称',true); return; }
  if(p && (p.length<8||p.length>63)){ toast('密码需为 8~63 位，开放网络请留空',true); return; }
  try{
    const r=await fetch('/api/wifi',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:new URLSearchParams({ssid:s,pass:p})});
    const j=await r.json();
    if(!j.ok){ toast('✗ '+(j.msg||'请求失败'),true); return; }
    toast('正在连接 '+s+'，约 15 秒内出结果');
  }catch(e){ toast('✗ 请求失败',true); }
}
async function forgetWifi(){
  if(!confirm('清除已保存的 WiFi？设备将只保留 EnvMon-C3 热点。')) return;
  try{ await fetch('/api/wifi/forget',{method:'POST'}); toast('✓ 已清除，仅保留热点'); }
  catch(e){ toast('✗ 请求失败',true); }
}
$('ssidSel').addEventListener('change',()=>{ $('ssid').value=$('ssidSel').value; });
tick();loadCfg();hist();log();
setInterval(tick,1000);setInterval(hist,5000);setInterval(log,10000);
</script></body></html>
)HTML";