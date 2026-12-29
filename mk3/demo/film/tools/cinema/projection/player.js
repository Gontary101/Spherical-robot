const $ = id => document.getElementById(id);
const video = $('video'), player=$('player'), cuts=film.plans, chapters=film.chapters;
const FPS=film.fps, END=film.frames-1, two=n=>String(n).padStart(2,'0');
const clamp=(n,lo,hi)=>Math.max(lo,Math.min(hi,n));
const icons={
 panel:'<rect x="3" y="4" width="18" height="16" rx="2"/><path d="M14 4V20"/>',
 save:'<path d="M12 3V15M7 10L12 15 17 10M4 16V20H20V16"/>',
 help:'<circle cx="12" cy="12" r="9"/><path d="M12 11V16M12 7V7.5"/>',
 close:'<path d="M5 5L19 19M19 5L5 19"/>',
 keys:'<rect x="2" y="5" width="20" height="14" rx="2"/><path d="M6 9H6.1M10 9H10.1M14 9H14.1M18 9H18.1M6 12H6.1M10 12H10.1M14 12H14.1M18 12H18.1M9 15H15"/>',
 open:'<path d="M3 19V5H10L12 8H21V10M3 19L6 11H22L19 19Z"/>',
 play:'<path fill="currentColor" d="M6 4L20 12 6 20Z"/>',
 pause:'<path d="M8 5V19M16 5V19" stroke-width="4"/>',
 back:'<path d="M5 5V19M18 6L10 12 18 18Z"/>',
 forward:'<path d="M19 5V19M6 6L14 12 6 18Z"/>',
 left:'<path d="M14 6L8 12 14 18"/>',
 right:'<path d="M10 6L16 12 10 18"/>',
 volume:'<path d="M3 9H7L12 5V19L7 15H3ZM16 9Q19 12 16 15M19 6Q25 12 19 18"/>',
 silent:'<path d="M3 9H7L12 5V19L7 15H3ZM16 9L22 15M22 9L16 15"/>',
 expand:'<path d="M3 9V4H9M15 4H21V9M21 15V20H15M9 20H3V15"/>',
 shrink:'<path d="M9 4V9H3M21 9H15V4M15 20V15H21M3 15H9V20"/>'
};
function icon(k){
  return '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.85" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">'+icons[k]+'</svg>';
}
function titled(el,text){el.title=text;el.setAttribute('aria-label',text);}
for(const b of document.querySelectorAll('[data-icon]')){
  b.insertAdjacentHTML('afterbegin',icon(b.dataset.icon));
  if(b.title)titled(b,b.title);
}
function changeIcon(id,key,text){
  $(id).innerHTML=icon(key);titled($(id),text);
}
function clock(n,withFrame=true){
  return two(Math.floor(n/FPS/60))+':'+two(Math.floor(n/FPS)%60)+(withFrame?':'+two(n%FPS):'');
}
function num(n){return n.toLocaleString('fr-FR');}
const state={frame:0,shot:-1,chapter:-1,ready:false,number:false,sought:null,url:null,
             presented:0,source:film.filename};
const rows=[], images=cuts.map(p=>p.sheet?.image);
function showImage(el,id,slot=2){
  if(film.cover && id===7 && slot===3 && (el.id==='art'||el.parentElement.id==='start')){
    el.dataset.id='cover';
    el.style.backgroundImage='url("'+film.cover+'")';
    el.style.backgroundSize='100% 100%';
    el.style.backgroundPosition='center';
    return;
  }
  if(el.dataset.id!==String(id)){
    el.style.backgroundSize='';
    el.dataset.id=id;
    el.style.backgroundImage=images[id]?'url("'+images[id]+'")':'none';
  }
  el.style.backgroundPosition=25*slot+'% 50%';
}
function chooseSample(id,f){
  const indices=cuts[id].sheet?.indices;
  if(!indices)return 0;
  let idx=0;
  for(let j=1;j<indices.length;j++)if(Math.abs(indices[j]-f)<Math.abs(indices[idx]-f))idx=j;
  return idx;
}
function indexAt(f){
  for(let i=cuts.length-1;i>=0;i--)if(f>=cuts[i].start)return i;
  return 0;
}
function setup(){
  $('edition').textContent=(film.atelier?'Extrait · Atelier':'Film de simulation')+(film.draft?' · Préparation':'');
  if(film.atelier)$('type').textContent='Atelier · Extrait';
  $('duration').textContent=clock(film.frames);
  $('seek').max=END;
  $('format').textContent=(film.atelier?'Atelier · ':'')+num(film.frames)+' images  ·  24 i/s  ·  1 920 × 1 080';
  $('credits').textContent=film.credits;
  $('scope').textContent=(film.atelier?'Atelier présente les huit premiers plans de Gravité, de l’inventaire au déploiement.':'Gravité présente le robot sphérique GYRA Mk3 en sept chapitres et vingt-deux plans.')+
    ' Le film est une simulation numérique.';
  $('limits').textContent='L’assemblage et les vues du mécanisme illustrent les mouvements du modèle. La résistance des pièces et la faisabilité de chaque geste en atelier restent à vérifier.'+
    (film.atelier?'':' Les extraits de navigation proviennent de plusieurs prises. Un dépassement d’effort a été relevé ailleurs dans le parcours source. Le suivi du guide est un essai coopératif distinct.');
  showImage($('art'),7,3);
  $('chapters').add(new Option(chapters.length+' chapitres',''));
  for(const [j,c] of chapters.entries()){
    if(j){
      const mark=document.createElement('i');
      mark.style.left=(c.start/film.frames*100)+'%';
      $('bars').append(mark);
    }
    $('chapters').add(new Option(two(j+1)+' · '+c.name,String(j)));
    const block=document.createElement('section');
    block.className='chapter';
    const title=document.createElement('button');title.className='chapterTitle';
    title.innerHTML='<i>'+two(j+1)+'</i><b>'+c.name+'</b><time>'+clock(c.start,false)+'</time>';
    title.onclick=()=>jump(c.start,true);block.append(title);
    for(const [i,p] of cuts.entries()){
      if(p.chapter!==j)continue;
      const el=document.createElement('button');el.className='shot';el.dataset.sequence=i;
      el.innerHTML='<span class="still" aria-hidden="true"></span><span><b>'+p.title+'</b><small>'+two(i+1)+' &nbsp; / &nbsp; '+clock(p.start)+'</small></span>';
      const image=el.firstChild;
      if(p.sheet)showImage(image,i,i===7?3:2);else image.textContent=two(i+1);
      el.onclick=()=>jump(p.start,true);
      rows.push(el);block.append(el);
    }
    $('list').append(block);
  }
  $('chapters').onchange=e=>{
    if(e.target.value!=='')jump(chapters[+e.target.value].start,true);
    e.target.selectedIndex=0;
  };
  $('download').download=film.filename;
  $('sourceName').textContent='Fichier attendu · '+film.filename;
  display(0);
}
// A dedicated strip keeps captions outside the picture, even in full screen.
const selector=$('subtitle'), strip=$('captions');
selector.value='';
function showCaption(f){
  const lang=selector.value;
  const enabled=state.ready && !!lang;
  if(strip.hidden===enabled){
    strip.hidden=!enabled;
    player.classList.toggle('captioned',enabled);
  }
  const cue=enabled && film.captions.find(q=>q.start<=f && f<q.end);
  const text=cue?cue[lang]:'';
  if(strip.textContent!==text)strip.textContent=text;
}
function chooseCaption(){
  const lang=selector.value;
  strip.lang=lang||'fr';
  $('subtitleBadge').textContent=lang?lang.toUpperCase():'CC';
  selector.title='Sous-titres · '+selector.selectedOptions[0].text+' (S)';
  showCaption(state.frame);
}
selector.onchange=()=>{chooseCaption();wake();};
chooseCaption();

function display(f){
  f=clamp(Math.round(f),0,END);
  state.frame=f;
  showCaption(f);
  const i=indexAt(f), p=cuts[i];
  $('now').value=state.number?'Image '+num(f+1):clock(f);
  $('duration').textContent=state.number?num(film.frames):clock(film.frames);
  $('seek').value=f;
  $('seek').setAttribute('aria-valuetext','Image '+(f+1)+' sur '+film.frames);
  $('rail').style.setProperty('--fraction',(f/END*100)+'%');
  $('back').disabled=!state.ready||!f;
  $('forward').disabled=!state.ready||f===END;
  if(i===state.shot)return;
  state.shot=i;state.chapter=p.chapter;
  $('part').textContent=two(p.chapter+1)+'  /  '+chapters[p.chapter].name;
  $('range').textContent='Plan '+two(i+1)+' / '+two(cuts.length);
  $('name').textContent=p.title;
  $('note').textContent=p.note;
  $('prev').disabled=!i;$('next').disabled=i===cuts.length-1;
  for(const [j,r] of rows.entries())r.setAttribute('aria-current',String(i===j));
  if(window.innerWidth>880 && !$('list').matches(':hover')){
    const list=$('list'), row=rows[i], top=row.offsetTop;
    if(top<list.scrollTop+46 || top+row.offsetHeight>list.scrollTop+list.clientHeight){
      list.scrollTop=top-46;
    }
  }
}
function waiting(reason){
  video.pause();state.ready=false;showCaption(0);
  $('cover').hidden=false;$('start').hidden=true;$('busy').hidden=true;
  $('download').hidden=true;$('download').removeAttribute('href');
  $('message').textContent=reason;
  for(const id of ['seek','play','back','forward','rate','mute','level','subtitle'])$(id).disabled=true;
  $('sourceName').textContent='Fichier attendu · '+film.filename;
}
function load(file){
  waiting('Ouverture du fichier…');
  if(state.url)URL.revokeObjectURL(state.url);
  state.url=file?URL.createObjectURL(file):null;
  state.source=file?.name||film.filename;
  state.sought=null;state.presented=0;
  video.src=state.url||film.filename;
  video.load();
}
function connected(){
  if(video.videoWidth!==film.width||video.videoHeight!==film.height ||
     !Number.isFinite(video.duration)||Math.abs(video.duration-film.frames/FPS)>.5/FPS){
    waiting('Durée ou format différent. Choisissez '+film.filename+'.');
    return;
  }
  state.ready=true;
  $('cover').hidden=true;$('start').hidden=state.frame!==0;
  $('download').href=video.src;$('download').hidden=false;
  $('sourceName').textContent='Fichier ouvert · '+state.source;
  for(const id of ['seek','play','back','forward','rate','mute','level','subtitle'])$(id).disabled=false;
  video.playbackRate=+$('rate').value;
  if(state.frame!==0)jump(state.frame,false);
  else display(0);
}
function jump(n,fromList=false){
  const f=clamp(Math.round(n),0,END);
  const wasPlaying=!video.paused;
  display(f);
  if(fromList && window.innerWidth<=880)window.scrollTo(0,0);
  if(!state.ready){
    if(cuts[state.shot].sheet)showImage($('art'),state.shot,2);
    return;
  }
  $('start').hidden=true;
  // Seek inside the requested image presentation interval, away from a boundary.
  state.sought=f;
  video.currentTime=(f+.25)/FPS;
  if(!wasPlaying)video.pause();
}
function step(n){
  if(!state.ready)return;
  const at=state.frame;video.pause();jump(at+n);
}
function changePlan(dir){
  jump(cuts[clamp(state.shot+dir,0,cuts.length-1)].start);
}
function changeChapter(dir){
  jump(chapters[clamp(state.chapter+dir,0,chapters.length-1)].start);
}
async function toggle(){
  if(!state.ready){$('source').click();return;}
  if(!video.paused){video.pause();return;}
  if(video.ended||state.frame===END)jump(0);
  try{await video.play();}
  catch(e){if(e.name!=='AbortError')waiting('Lecture impossible. Choisissez le film sur cet appareil.');}
}
function playback(){
  const playing=!video.paused&&!video.ended;
  if(playing)$('start').hidden=true;
  changeIcon('play',playing?'pause':'play',playing?'Pause':'Lecture');
  if(!playing)$('busy').hidden=true;
  wake();
}
function sync(){
  if(!state.ready||video.seeking||state.sought!==null)return;
  display(video.ended?END:Math.floor(video.currentTime*FPS+.00001));
}
function observe(_,meta){
  state.presented=clamp(Math.round(meta.mediaTime*FPS),0,END);
  if(state.ready&&!video.paused&&!video.seeking&&state.sought===null)display(state.presented);
  video.requestVideoFrameCallback(observe);
}
setup();
video.onloadedmetadata=connected;
video.onerror=()=>waiting(state.url?'Ce fichier est illisible. Choisissez le MP4 du film.':'Placez '+film.filename+' à côté de cette page ou ouvrez le fichier.');
video.onseeked=()=>{
  if(video.seeking||!state.ready)return;
  const f=state.sought;state.sought=null;
  if(f!==null&&video.paused)display(f);else sync();
};
video.onplay=playback;video.onpause=playback;
video.onended=()=>{display(END);playback();};
video.onwaiting=()=>{if(!video.paused)$('busy').hidden=false;};
video.onplaying=()=>{$('busy').hidden=true;};
if(video.requestVideoFrameCallback)video.requestVideoFrameCallback(observe);
else video.ontimeupdate=sync;
$('choose').onclick=$('file').onclick=()=>$('source').click();
$('source').onchange=e=>{
  const file=e.target.files[0];if(file)load(file);
  e.target.value='';
};
$('play').onclick=$('start').onclick=video.onclick=toggle;
$('back').onclick=()=>step(-1);$('forward').onclick=()=>step(1);
$('prev').onclick=()=>changePlan(-1);$('next').onclick=()=>changePlan(1);
$('seek').oninput=e=>jump(+e.target.value);
$('rate').onchange=e=>{video.playbackRate=+e.target.value;};
$('clock').onclick=()=>{
  state.number=!state.number;
  $('clock').setAttribute('aria-pressed',String(state.number));
  titled($('clock'),state.number?'Afficher le temps':'Afficher le numéro d’image');display(state.frame);
};
let sleepTimer;
function wake(){
  clearTimeout(sleepTimer);player.classList.remove('hide');
  if(!video.paused&&(document.fullscreenElement||player.classList.contains('theater'))){
    sleepTimer=setTimeout(()=>{if(!$('transport').matches(':hover'))player.classList.add('hide');},2400);
  }
}
function sound(){
  const off=video.muted || video.volume===0;
  $('level').value=off?0:video.volume;
  changeIcon('mute',off?'silent':'volume',off?'Activer le son':'Couper le son');
}
function silence(){
  if(!state.ready)return;
  if(video.volume===0){
    video.volume=.75;video.muted=false;
  }else video.muted=!video.muted;
  sound();
}
$('mute').onclick=silence;
$('level').oninput=e=>{video.volume=+e.target.value;video.muted=video.volume===0;sound();};
video.onvolumechange=sound;
function toggleShelf(){
  const hide=document.body.classList.toggle('clean');
  titled($('shelf'),hide?'Afficher le carnet':'Masquer le carnet');
  $('shelf').setAttribute('aria-pressed',String(!hide));
  if(!hide){
    const i=state.frame;state.shot=-1;
    display(i);
  }
  window.scrollTo(0,0);
}
$('shelf').onclick=toggleShelf;
function full(){
  return !!document.fullscreenElement||player.classList.contains('theater');
}
function fullscreenChanged(){
  changeIcon('screen',full()?'shrink':'expand',full()?'Quitter le plein écran':'Plein écran');
  wake();
}
async function toggleScreen(){
  try{
    if(document.fullscreenElement){await document.exitFullscreen();return;}
    if(player.classList.contains('theater')){
      player.classList.remove('theater');
      document.body.classList.remove('wide');fullscreenChanged();return;
    }
    if(document.fullscreenEnabled&&player.requestFullscreen){await player.requestFullscreen();return;}
    // The video-only native player cannot display our external caption strip.
    // Keep the entire player in the full-window fallback on those devices.
  }catch{ /* Keep the controls available in an in-page fallback. */ }
  if(!document.fullscreenElement){
    player.classList.add('theater');document.body.classList.add('wide');fullscreenChanged();
  }
}
$('screen').onclick=toggleScreen;
document.addEventListener('fullscreenchange',fullscreenChanged);
for(const ev of ['pointermove','pointerdown','focusin'])player.addEventListener(ev,wake);
function help(){
  if(full())return;
  video.pause();
  $('modal').showModal();$('modal').scrollTop=0;
}
$('about').onclick=$('help').onclick=help;
$('close').onclick=()=>$('modal').close();
$('modal').onclick=e=>{if(e.target===$('modal'))$('modal').close();};
function tooltip(e){
  if(e.pointerType==='touch'||!state.ready)return;
  const tip=$('tip'),box=$('rail').getBoundingClientRect();
  const x=clamp(e.clientX-box.left,0,box.width);
  const f=Math.round(x/box.width*END);
  const i=indexAt(f),id=chooseSample(i,f);
  $('sample').hidden=!images[i];
  showImage($('sample'),i,id);
  const title=two(i+1)+' · '+cuts[i].title+'  /  '+clock(f);
  $('sampleText').textContent=title;
  tip.hidden=false;
  tip.style.left=clamp(x-tip.offsetWidth/2,0,box.width-tip.offsetWidth)+'px';
}
$('rail').onpointermove=tooltip;
$('rail').onpointerleave=()=>{$('tip').hidden=true;};
document.addEventListener('keydown',e=>{
  if($('modal').open||e.metaKey||e.ctrlKey)return;
  const key=e.key.toLowerCase();
  if(e.target.matches('select') && !(e.target===selector && key==='s'))return;
  if(key==='escape'&&player.classList.contains('theater')){
    toggleScreen();return;
  }
  if(key==='?' && !full()){e.preventDefault();help();return;}
  if(key==='f'){e.preventDefault();if(!e.repeat)toggleScreen();return;}
  if(key==='c'&&!full()){e.preventDefault();if(!e.repeat)toggleShelf();return;}
  if(key==='s'&&!e.altKey&&state.ready){
    e.preventDefault();
    if(!e.repeat){
      selector.selectedIndex=(selector.selectedIndex+1)%selector.length;
      chooseCaption();wake();
    }
    return;
  }
  if(key==='m'){e.preventDefault();if(!e.repeat)silence();return;}
  if(key===' '||key==='k'){
    if(key===' ' && e.target.matches('button,a') && e.target!==$('play'))return;
    e.preventDefault();if(!e.repeat)toggle();return;
  }
  if(e.target===$('level')&&!e.shiftKey&&!e.altKey)return;
  if(key==='home'||key==='end'){
    e.preventDefault();video.pause();jump(key==='home'?0:END);return;
  }
  if(key!=='arrowleft'&&key!=='arrowright')return;
  e.preventDefault();wake();
  const delta=key==='arrowleft'?-1:1;
  if(e.altKey)changeChapter(delta);
  else if(e.shiftKey)changePlan(delta);
  else step(delta);
});

load();
