const $=s=>document.querySelector(s), all=s=>Array.from(document.querySelectorAll(s));
const main=$('main'), nav=$('nav'), modal=$('dialog');
const esc=s=>String(s).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;');
const symbols={
 search:'<circle cx="10.5" cy="10.5" r="7.5"/><path d="m16 16 5 5"/>',
 menu:'<path d="M3 5h18M3 12h18M3 19h18"/>',
 close:'<path d="M5 5l14 14M19 5 5 19"/>',
 down:'<path d="m6 9 6 6 6-6"/>',
 book:'<path d="M12 6C9 4 6 4 2 4v15c4 0 7 0 10 2 3-2 6-2 10-2V4c-4 0-7 0-10 2v15"/>',
 note:'<path d="M5 3h11l4 4v14H5zM15 3v5h5M9 12h7M9 16h5"/>',
 plus:'<path d="M5 12h14M12 5v14"/>',
 copy:'<rect x="8" y="8" width="12" height="13" rx="2"/><path d="M16 5v-2H3v13h2"/>',
 folder:'<path d="M2 5h8l2 3h10v12H2zM2 11h20"/>'
};
const icon=(key,size=20)=>`<svg aria-hidden="true" width="${size}" height="${size}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">${symbols[key]}</svg>`;
const art=[
'<path d="M7 25q22-6 43 6 21-12 43-6v55q-21-6-43 6-21-12-43-6Z" fill="#d2e6ff"/><path d="M14 15q18-3 36 8 18-11 36-8v56q-18-3-36 8-18-11-36-8Z" fill="#f9fcff"/><path d="M50 23v56M22 30q9-1 19 4M22 42q9-1 19 4M22 54q6 0 13 3M59 34q10-5 19-4M59 46q10-5 19-4M59 58q6-3 12-4"/>',
'<rect x="7" y="15" width="86" height="62" rx="6" fill="#edf6ff"/><path d="M8 29h84M17 22h1m7 0h1m7 0h1M32 88h36M43 77l-2 11M57 77l2 11"/><path d="m37 43-12 10 12 10m26-20 12 10-12 10M54 39l-9 28" stroke-width="4.5"/>',
'<path fill="#eaf5ff" d="M26 76 14 47 39 18 52 28 34 49 44 76Z"/><path fill="#d9edff" d="m43 30 8-13 31 21-7 11Z"/><path d="m78 44 6 12m-12 8 12-8 11 6m-23 2 1 9m22-11 1 8"/><circle cx="46" cy="22" r="11" fill="#f6fbff"/><circle cx="46" cy="22" r="3"/><circle cx="23" cy="48" r="12" fill="#f6fbff"/><circle cx="23" cy="48" r="4"/><circle cx="78" cy="43" r="7" fill="#f6fbff"/><path d="M16 89v-7q0-7 7-7h24q7 0 7 7v7M8 89h54"/>'
];
const drawing=i=>`<svg class="drawing" aria-hidden="true" viewBox="0 0 100 100" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round">${art[i]}</svg>`;
const labels={pdf:'발표자료',image:'사진',video:'영상',code:'코드'};
const groupLinks=i=>topics.filter(t=>t.group===i).map(t=>`<a href="#${t.id}">${t.title}</a>`).join('');
const link=t=>`<a class="result" href="#${t.id}">${t.title}<small>${groups[t.group]}</small></a>`;
const btn=(title,action)=>`<button class="btn" data-act="${action}">${title}</button>`;
$('#search').innerHTML=icon('search')+'<span>연구 기록 검색</span><kbd>/</kbd>';
$('#mobile').innerHTML=icon('menu',25);
function header(id,t){
 nav.innerHTML=`<a href="#home" class="${id==='home'?'active':''}">홈</a>`+groups.map((g,i)=>`<div class="drop"><button class="${t?.group===i?'active':''}" aria-expanded="false">${g}${icon('down',15)}</button><div class="fly">${groupLinks(i)}</div></div>`).join('')+`<a href="#archive" class="${id==='archive'?'active':''}">자료실</a>`;
}
function home(){
 return `<section class="hero"><img src="./turtlebot.webp" alt="연구용 TurtleBot의 차체와 센서" fetchpriority="high"><div class="wash"></div>
 <div class="wrap"><div class="eyebrow">PROJECT LUMINARY &nbsp; 2026</div>
 <h1>TurtleBot 자율주행과<br>로봇팔 제어 연구</h1>
 <p>SO-101의 블록 파지부터 TurtleBot3 주행까지,<br>14주간의 실험과 시행착오를 기록했습니다.</p>
 <a class="primary" href="#index">${icon('book',21)}연구 기록 보기</a><a class="altHero" href="#weeks">주차별 기록</a></div></section>
 <section aria-label="연구 분야" class="wrap tiles">${groups.map((g,i)=>`<div class="tile">
 <button aria-expanded="false" aria-controls="links${i}"><span>${g}</span><b>${icon('plus',19)}</b>${drawing(i)}</button><div class="options" id="links${i}">${groupLinks(i)}</div></div>`).join('')}</section>
 <section class="wrap highlights"><div class="titlebar"><h2>실험 영상</h2><a href="#archive/video">영상 자료실</a></div><div class="filmgrid">${[32,16].map(k=>{const r=R(k);return `<a href="#${r.topic}/video"><div class="thumb"><img loading="lazy" src="${r.poster}" alt=""><span>▶</span><small>${k===32?'00:28':'00:57'}</small></div><h3>${r.title}</h3></a>`}).join('')}</div></section>`
}
function block(title,body){return `<section class="wrap content"><a class="crumb" href="#home">홈</a> &nbsp; / &nbsp; 연구 기록<h1>${title}</h1>${body}</section>`}
function indexPage(){return block('연구 목차','<div class="actions"><a class="btn" href="#weeks">1–14주차 기록</a><a class="btn" href="#archive">연구 자료실</a></div>'+groups.map((g,i)=>`<div class="group"><h2>${g}</h2><div>${groupLinks(i)}</div></div>`).join(''))}
const localKey='sasa-notes-1';
function notes(){try{return JSON.parse(localStorage.getItem(localKey)||'[]').map(n=>n.topic==='calibration'?{...n,topic:'arm',legacy:true}:n)}catch{return []}}
function log(t){
 const rows=[...entries,...notes()].filter(r=>r.topic===t.id).sort((a,b)=>b.date.localeCompare(a.date));
 return `<div class="actions">${btn('기록 추가','add')}${notes().some(r=>r.topic===t.id)?btn('내 기록 저장 (.json)','export'):''}</div><p class="hint">직접 쓴 기록은 이 브라우저에만 저장되며 다른 방문자에게는 보이지 않습니다.</p>`+rows.map(r=>`<div class="entry"><small>${esc(r.date)} ${r.local?' · 내 기록':''}${r.legacy?' · 이전 연결 기록':''}</small><h3>${esc(r.title)}</h3><div class="bodytext">${esc(r.body)}</div>${r.local?btn('수정','edit:'+r.local):''}</div>`).join('')
}
function paint(text){
 const re=/(#[^\n]*|"""|"(?:[^"\n]*)"|\b(?:from|import|in|for|if|print|as|def|return|class|while|with|else|try|except|True|False|None|self|and|or|elif|raise|not|continue|break|export|source|sudo|python|ros2|pip|conda|git)\b|\b\d+(?:\.\d+)?\b)/g;
 return text.split('\n').map(s=>'<span class="line">'+s.split(re).map((p,i)=>i%2?`<em class="tok${p[0]==='#'?1:p.includes('"')?2:!isNaN(+p)?3:4}">${esc(p)}</em>`:esc(p)).join('')+'</span>').join('\n')
}
function code(text,name){return `<div class="code"><div><span>${name}</span><button data-act="copy">${icon('copy',15)} 복사</button></div><pre tabindex="0"><code>${paint(text)}</code></pre></div>`}
function media(r){
 const i=resources.indexOf(r);
 let box='';
 if(r.type==='pdf') box=r.pages?.length?`<div class="slides" data-file="${i}"><button data-act="expand"><img loading="lazy" src="${r.pages[0]}" alt="첫 페이지 크게 보기"></button><div><button data-act="prev" disabled>이전</button><span>1 / ${r.pages.length}</span><button data-act="next" ${r.pages.length===1?'disabled':''}>다음</button></div></div>`:`<iframe title="${esc(r.title)}" src="${r.src}"></iframe>`;
 if(r.type==='image')box=`<button class="photo" data-act="expand"><img loading="lazy" src="${r.src}" alt="${esc(r.title)}"></button>`;
 if(r.type==='video')box=`<video controls playsinline poster="${r.poster}" preload="metadata" src="${r.src}"></video>`;
 if(r.type==='code')box='<div class="listing" data-resource="'+i+'"></div>';
 return `<article class="resource" id="file${i}"><small>${labels[r.type]}</small><h3>${esc(r.title)}</h3>${r.desc?'<p>'+esc(r.desc)+'</p>':''}${box}<div class="actions"><a class="btn" download="${esc(r.type==="code"?r.src.split("/").pop():r.title+"."+r.src.split(".").pop())}" href="${r.src}">다운로드</a>${r.type==='pdf'?`<a class="btn" target="_blank" rel="noopener" href="${r.src}">PDF 열기</a>`:''}</div></article>`
}
function archive(filter){
 const set=resources.filter(r=>!Object.hasOwn(labels,filter)||r.type===filter);
 return block('연구 자료실',`<div class="filters">${Object.entries({all:'전체',...labels}).map(([k,v])=>`<a class="btn ${k===(filter||'all'||'')?'selected':''}" href="#archive/${k}">${v} ${k==='all'?resources.length:resources.filter(r=>r.type===k).length}</a>`).join('')}</div>
 <p class="hint">발표 파일은 PDF로 열 수 있습니다. 코드 파일은 제목을 누르면 본문이 펼쳐집니다.</p>
 ${['video','pdf','image','code'].map(type=>{const rr=set.filter(r=>r.type===type);return rr.length?`<h2 class="sub">${labels[type]}</h2><div class="library kind-${type}">${rr.map(r=>type==='code'?parts(r.key):media(r)).join('')}</div>`:''}).join('')}`)
}
function hydrate(root){
 root.querySelectorAll('.listing').forEach(box=>{if(box.childElementCount||box.closest('details:not([open])'))return;const r=resources[box.dataset.resource];box.innerHTML=code(r.text,r.src.split('/').pop())})
}
document.addEventListener('toggle',e=>{if(e.target.tagName==='DETAILS'&&e.target.open)hydrate(e.target)},true);
function detail(t,section){
 const sections=sectionsFor(t.id);
 sections.push(['sheet','기록 양식','<p class="hint">이 주제에 맞춰 추가로 기록할 수 있는 양식입니다.</p><ul class="outline">'+templates[t.id].map(f=>'<li>'+f+'</li>').join('')+'</ul>'+btn('이 양식으로 기록하기','template')]);
 sections.push(['log','내 진행 기록',log(t)]);
 return `<div class="wrap content"><a class="crumb" href="#home">홈</a> &nbsp; / &nbsp; <a href="#index">${groups[t.group]}</a><h1>${t.title}</h1><p class="lede">${summaryText[t.id]}</p><div class="layout"><aside><strong>목차</strong>${sections.map(([key,title])=>`<a href="#${t.id}/${key}" class="${key===(section||sections[0][0])?'chosen':''}">${title}</a>`).join('')}</aside>
 <div class="article">${sections.map(([k,title,b])=>`<section id="${k}"><h2>${title}</h2>${b}</section>`).join('')}<a class="ref" href="#index">전체 연구 목차 보기</a></div></div></div>`
}
let current;
function observeHeadings(){
 const nodes=all('.article section');let active=nodes[0];
 for(const node of nodes)if(node.getBoundingClientRect().top<160)active=node;
 if(innerHeight+scrollY>=document.documentElement.scrollHeight-5)active=nodes.at(-1);
 if(active)all('aside a').forEach(a=>a.classList.toggle('chosen',a.hash.endsWith('/'+active.id)))
}
window.addEventListener('scroll',()=>{if(current)observeHeadings()},{passive:true});
function toggle(el,on){el.classList.toggle('open',on);el.querySelector('button').setAttribute('aria-expanded',String(on))}
function closeMenus(){all('.drop,.tile').forEach(el=>toggle(el,false));nav.classList.remove('shown');$('#mobile').setAttribute('aria-expanded','false')}
function render(){
 if(location.hash.split('/')[0]==='#calibration')history.replaceState(null,'','#arm/assembly');
 const [id='home',section]=(location.hash.slice(1)||'home').split('/');
 current=topics.find(t=>t.id===id);modal.close();header(id,current);closeMenus();
 main.innerHTML=current?detail(current,section):id==='weeks'?block('주차별 연구 기록',journalView()):id==='index'?indexPage():id==='archive'?archive(section):home();
 document.title=(current?.title||({weeks:'주차별 기록',index:'연구 목차',archive:'연구 자료실'})[id]||'로봇 연구 기록')+' | SASA Robotics';
 all('.tile,.drop').forEach(el=>{
 const b=el.querySelector('button');
 function show(on){all('.tile,.drop').forEach(a=>toggle(a,a===el&&on))}
 el.onpointerenter=e=>{if(e.pointerType==='mouse')show(true)};
 el.onpointerleave=e=>{if(e.pointerType==='mouse')show(false)};
 b.onclick=e=>show(e.pointerType==='mouse'&&!e.target.closest('b')?true:!el.classList.contains('open'));
 el.onfocusout=e=>{if(!el.contains(e.relatedTarget))toggle(el,false)};
 });
 hydrate(main);
 const target=section?document.getElementById(section):null;
 if(target&&main.contains(target)){
 const fold=target.closest('details');if(fold){fold.open=true;hydrate(fold)}
 ;(fold||target).scrollIntoView()
 }else scrollTo(0,0)
 if(current)observeHeadings()
}
function dialog(title,body){modal.innerHTML=`<div class="dialogTop"><h2 id="dialogTitle">${esc(title)}</h2><button aria-label="닫기" data-act="close">${icon('close',24)}</button></div>`+body;modal.showModal()}
function search(){
 closeMenus();dialog('연구 기록 검색','<input type="search" placeholder="주제, 자료명 또는 키워드" aria-label="검색어" id="query"><div id="results"></div>');
 const q=$('#query');q.focus();
 q.oninput=()=>{
 const norm=s=>s.toLowerCase().replace(/\s/g,'').replace('뮤조코','mujoco').replace('터틀봇','turtlebot');
 const value=norm(q.value);
 const hits=topics.filter(t=>norm([groups[t.group],t.title,summaryText[t.id],...templates[t.id],...entries.concat(notes()).filter(e=>e.topic===t.id).map(e=>e.title+e.body)].join(' ')).includes(value)).map(link);
 if(value){
 journal.forEach(([date,title,body],i)=>{if(norm(title+body+date+(i+1)+'주차').includes(value))hits.push(`<a class="result" href="#weeks/week${i+1}">${title}<small>${i+1}주차</small></a>`)});
 paper.history.forEach(([title,rows],i)=>{if(norm(title+rows.join(' ')).includes(value))hits.push(`<a class="result" href="#mujoco/rev${i}">${esc(title)}<small>MuJoCo</small></a>`)});
 }
 if(value&&norm(hardwareNote+'장치 연결 시 메모').includes(value))hits.push('<a class="result" href="#arm/assembly">장치 연결 시 메모<small>하드웨어</small></a>');
 if(value)resources.forEach((r,i)=>{if(norm([r.title,r.desc,r.src,r.text,labels[r.type]].join(' ')).includes(value))hits.push(`<a class="result" href="#archive/file${i}">${esc(r.title)}<small>${labels[r.type]}</small></a>`)});
 $('#results').innerHTML=hits.join('')||'<p>검색 결과가 없습니다.</p>'
 };q.oninput();q.onkeydown=e=>{if(e.key==='Enter')$('#results a')?.click()}
}
function notify(msg){$('#toast').textContent=msg;setTimeout(()=>$('#toast').textContent='',2400)}
function editor(id,withTemplate=false){
 const old=id?notes().find(n=>n.local===id):null;
 const now=new Date();now.setMinutes(now.getMinutes()-now.getTimezoneOffset());
 dialog(current.title,`<form><label>날짜<input name="date" type="date" required value="${old?.date||now.toISOString().slice(0,10)}"></label><label>기록 제목<input required name="title" maxlength="120" value="${esc(old?.title||'')}"></label><label>내용<textarea required rows="7" name="body" placeholder="실험 조건, 관찰한 결과, 다음에 확인할 점">${esc(old?.body||(withTemplate?templates[current.id].map(f=>'['+f+']\n').join('\n'):''))}</textarea></label><p class="hint">이 브라우저에만 저장됩니다. 중요한 기록은 JSON으로 내려받으세요.</p><button class="primary">내 기록 저장</button></form>`);
 $('form').onsubmit=e=>{
 e.preventDefault();const row={...Object.fromEntries(new FormData(e.target)),topic:current.id,local:id||String(Date.now())};
 try{localStorage.setItem(localKey,JSON.stringify([row,...notes().filter(n=>n.local!==row.local)]))}catch{notify('저장 공간을 확인하세요.');return}
 modal.close();if(location.hash==='#'+current.id+'/log')render();else location.hash=current.id+'/log'
 }
}
$('#search').onclick=search;$('#mobile').onclick=()=>$('#mobile').setAttribute('aria-expanded',String(nav.classList.toggle('shown')));
document.addEventListener('keydown',e=>{if(e.key==='Escape')closeMenus();if(modal.open&&e.key==='ArrowRight')modal.querySelector('[data-act=next]')?.click();if(modal.open&&e.key==='ArrowLeft')modal.querySelector('[data-act=prev]')?.click();if(e.key==='/'&&!modal.open){e.preventDefault();search()}});
document.addEventListener('click',async e=>{
 const el=e.target;
 if(!el.closest('nav,.tile,#mobile'))closeMenus();
 if(el.closest('a')){modal.close();closeMenus();if(el.closest('a').hash===location.hash&&location.hash)render();return}
 if(el===modal){const r=el.getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)modal.close()}
 const b=el.closest('[data-act]');if(!b)return;
 const [act,id]=b.dataset.act.split(':');
 if(act==='close')modal.close();
 if(act==='add'||act==='edit'||act==='template')editor(id,act==='template');
 if(act==='export'){
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([JSON.stringify(notes().filter(n=>n.topic===current.id),null,2)],{type:'application/json'}));a.download=current.id+'-notes.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000)
 }
 if(act==='copy'){const c=b.closest('.code').querySelector('code');try{await navigator.clipboard.writeText(c.textContent);notify('코드를 복사했습니다.')}catch{const r=document.createRange();r.selectNodeContents(c);getSelection().removeAllRanges();getSelection().addRange(r);notify('선택된 코드를 복사하세요.')}} 
 if(act==='expand'){const img=b.querySelector('img'),s=b.closest('.slides');dialog(b.closest('article').querySelector('h3').textContent,s?s.outerHTML:`<img class="full" alt="${img.alt}" src="${img.getAttribute('src')}">`);if(s){const display=modal.querySelector('.slides>button');display.removeAttribute('data-act');display.disabled=true;display.style.opacity='1'}}
 if(act==='prev'||act==='next'){
 const s=b.closest('.slides'),arr=resources[+s.dataset.file].pages;let n=Number(s.dataset.page||0)+(act==='prev'?-1:1);
 s.dataset.page=n;s.querySelector('img').src=arr[n];s.querySelector('img').alt=(n+1)+'쪽 크게 보기';s.querySelector('span').textContent=(n+1)+' / '+arr.length;s.querySelector('[data-act=prev]').disabled=!n;s.querySelector('[data-act=next]').disabled=n===arr.length-1
 }
});
window.addEventListener('hashchange',render);render();
