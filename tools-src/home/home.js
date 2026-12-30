/* 編號位置：[零件上的點 x,y, 編號 x,y]，座標系 1500×780，與 machine.webp 同比例 */
const MARK={precision:[591,505,546,455],vibration:[270,727,200,753],roi:[1383,438,1450,488],beam:[330,163,298,112],gear:[366,232,392,288],toyo:[440,228,452,288],vlift:[533,150,478,104],'vac-gen':[598,310,632,262],vision:[300,322,356,356],conveyor:[112,514,62,566],pin:[472,532,424,492],
cylinder:[752,212,806,196],oring:[748,246,806,246],spring:[706,364,636,356],press:[672,500,628,484],fits:[704,462,636,440],epson:[846,412,890,424],gripper:[930,388,892,352],screwer:[1052,284,1086,288],bolt:[1046,408,1096,392],indexer:[930,462,888,490],slide:[1080,192,1064,240],
'adp-disp':[1126,312,1092,340],'disp-plat':[1136,446,1144,400],safety:[1330,300,1376,268],takt:[1241,96,1290,72],units:[1426,384,1470,352],motor:[345,642,345,750],drive:[560,648,560,734],bearing:[757,622,757,718],belt:[880,606,880,706],spur:[1020,600,1020,690],rack:[1124,592,1124,680],misumi:[1192,596,1192,672]};
let idMap=null;
function loadIdMap(){return idMap||(idMap=new Promise((ok,no)=>{const im=new Image();im.onload=()=>{const c=document.createElement('canvas');c.width=im.width;c.height=im.height;const x=c.getContext('2d',{willReadFrequently:true});x.drawImage(im,0,0);const d=x.getImageData(0,0,im.width,im.height).data,a=new Uint8Array(im.width*im.height);for(let i=0;i<a.length;i++)a[i]=Math.round(d[i*4]/7);ok({w:im.width,h:im.height,a})};im.onerror=no;im.src=IMG_ID}))}
function renderHome(){
 const N={};let k=0;CATS.forEach(c=>TOOLS.filter(t=>t.cat===c).forEach(t=>N[t.id]=++k));
 const marks=TOOLS.filter(t=>MARK[t.id]).sort((a,b)=>N[a.id]-N[b.id]).map(t=>{const [x,y,u,v]=MARK[t.id];return `<g class="bl" data-id="${t.id}" role="button" tabindex="0" aria-label="${N[t.id]} ${esc(t.name)}"><line x1="${u}" y1="${v}" x2="${x}" y2="${y}"/><circle class="dt" cx="${x}" cy="${y}" r="3"/><circle class="nb" cx="${u}" cy="${v}" r="13"/><text x="${u}" y="${v+4.6}">${N[t.id]}</text><circle class="hit" cx="${u}" cy="${v}" r="20"/></g>`}).join('');
 $('home').innerHTML=`<div class="hero"><div class="top"><div><h1>自動化設計平台 <small>v1.23.2</small></h1><p>點選設備零件或搜尋工具。各工具的「驗算」列出參考案例與適用限制。</p></div><input id="hq" aria-label="搜尋工具" placeholder="搜尋，例如 氣缸、螺桿、節拍" autocomplete="off"></div>
 <div class="draw"><div class="stage"><img alt="" src="${IMG_MACHINE}"><canvas id="veil"></canvas><svg id="asm" viewBox="0 0 1500 780" role="group" aria-label="自動化設備立體圖，點零件開啟對應工具">${marks}</svg><div id="tip" style="inset:auto;width:auto;height:auto;display:none"></div></div></div></div><p id="none" hidden>找不到符合的工具</p><div class="parts">`+CATS.map(c=>{const L=TOOLS.filter(t=>t.cat===c);return L.length?`<section class="pg"><h2>${c}</h2>`+L.map(t=>`<button type="button" class="pr" data-id="${t.id}" title="${esc(t.desc)}"><i>${N[t.id]}</i>${esc(t.name)}</button>`).join('')+'</section>':''}).join('')+'</div>';
 const H=$('home'),tip=$('tip'),svg=$('asm'),stage=H.querySelector('.stage'),veil=$('veil');let M=null,now='',found=null,drawn='';
 /* 選到的零件維持原樣並描藍邊，其餘淡化 */
 const pic=stage.querySelector('img'),mk=document.createElement('canvas');
 function paint(){const set=now?new Set([now]):found;stage.classList.toggle('pickd',!!(M&&now));stage.classList.toggle('found',!!(M&&!now&&found));if(!M||!set||!pic.naturalWidth)return;
  const key=(now?'h':'s')+[...set].join();if(key===drawn)return;drawn=key;
  const ok=new Uint8Array(64),areas={precision:['pin','fits'],'vac-gen':['vac-gen','vac'],vibration:['beam','motor','drive'],roi:['units','takt']};set.forEach(id=>{for(const part of areas[id]||[id])ok[IDS.indexOf(part)+1]=1});const w=M.w,h=M.h,a=M.a,x=mk.getContext('2d'),cut=x.createImageData(w,h),edge=now&&x.createImageData(w,h);
  for(let i=0,n=a.length;i<n;i++)if(ok[a[i]]){cut.data[i*4+3]=255;if(edge&&(!ok[a[i-2]]||!ok[a[i+2]]||!ok[a[i-w*2]]||!ok[a[i+w*2]])){const j=i*4,d=edge.data;d[j]=21;d[j+1]=81;d[j+2]=214;d[j+3]=255}}
  const v=veil.getContext('2d'),W=veil.width,H2=veil.height;v.globalCompositeOperation='source-over';v.clearRect(0,0,W,H2);x.putImageData(cut,0,0);v.drawImage(mk,0,0,W,H2);v.globalCompositeOperation='source-in';v.drawImage(pic,0,0,W,H2);
  if(edge){v.globalCompositeOperation='source-over';x.putImageData(edge,0,0);v.drawImage(mk,0,0,W,H2)}}
 loadIdMap().then(m=>{M=m;mk.width=m.w;mk.height=m.h;return pic.decode()}).then(()=>{veil.width=pic.naturalWidth;veil.height=pic.naturalHeight;paint()}).catch(()=>{$('none').textContent='設備圖無法辨識零件，請使用編號或下方工具清單。';$('none').hidden=false});
 const hot=id=>{id=id||'';if(id===now)return;now=id;H.querySelectorAll('.hot').forEach(e=>e.classList.remove('hot'));svg.classList.toggle('pick',!!now);paint();if(!now){tip.style.display='none';return}
  H.querySelectorAll('[data-id="'+now+'"]').forEach(e=>e.classList.add('hot'));const b=H.querySelector('.bl[data-id="'+now+'"] .nb');if(!b)return;const c=b.getBoundingClientRect(),d=stage.getBoundingClientRect(),t=TOOLS.find(x=>x.id===now);
  tip.textContent=t.name;tip.style.display='block';const w=tip.offsetWidth/2;tip.style.left=Math.max(w,Math.min(d.width-w,c.left-d.left+c.width/2))+'px';const y=c.top-d.top-8;tip.style.top=(y<40?c.bottom-d.top+48:y)+'px'};
 /* 直接點圖上的零件：查編號圖；小零件容許差幾個像素 */
 const pick=e=>{if(!M)return'';const r=svg.getBoundingClientRect(),s=M.w/r.width,x=Math.round((e.clientX-r.left)*s),y=Math.round((e.clientY-r.top)*s);
  for(const R of [0,3,6,9])for(let q=0;q<(R?8:1);q++){const u=x+Math.round(R*Math.cos(q*Math.PI/4)),v=y+Math.round(R*Math.sin(q*Math.PI/4));if(u<0||v<0||u>=M.w||v>=M.h)continue;const n=M.a[v*M.w+u];if(n)return canonical(IDS[n-1])}return''};
 const idOf=e=>{const x=e.target.closest&&e.target.closest('[data-id]');return x?x.dataset.id:e.target===svg?pick(e):''};
 H.onmousemove=e=>hot(idOf(e));H.onmouseleave=()=>hot('');H.onfocusin=e=>hot(idOf(e));H.onfocusout=()=>hot('');H.onclick=e=>{const i=idOf(e);if(i){hot('');go(i)}};
 $('hq').oninput=e=>{$('none').textContent='找不到符合的工具';const q=e.target.value,ok=new Set(TOOLS.filter(t=>matches(t,q)).map(t=>t.id));found=ok.size<TOOLS.length?ok:null;H.querySelectorAll('.pr').forEach(b=>b.hidden=!ok.has(b.dataset.id));H.querySelectorAll('.pg').forEach(g=>g.hidden=!g.querySelector('.pr:not([hidden])'));H.querySelectorAll('.bl').forEach(g=>g.classList.toggle('dim',!ok.has(g.dataset.id)));$('none').hidden=!!ok.size;paint()};
 $('hq').onkeydown=e=>{if(e.key==='Enter'){const b=H.querySelector('.pr:not([hidden])');if(b)go(b.dataset.id)}};
 const dr=H.querySelector('.draw');dr.scrollLeft=(dr.scrollWidth-dr.clientWidth)/2;
}
