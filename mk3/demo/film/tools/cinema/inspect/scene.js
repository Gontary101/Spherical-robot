'use strict';
// Each mesh has local coordinates. The frame table comes from the actual
// Blender dependency graph, including separate floor and live cable pieces.
const $=id=>document.getElementById(id);
const value=(id,str)=>{$(id).textContent=str};
const toggle=(key,on)=>$(key).setAttribute('aria-pressed',String(!!on));
const fr=(x,n=1)=>Number(x).toLocaleString('fr-FR',{maximumFractionDigits:n,minimumFractionDigits:n});
const clamp=(v,l,h)=>Math.max(l,Math.min(h,v));
const nan=(msg)=>{throw Error(msg)};
const identity=new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const mul=(a,b)=>a.map(x=>x*b);
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const unit=a=>mul(a,1/Math.max(1e-10,norm(a)));
const compact=(a,b,u)=>add(mul(a,1-u),mul(b,u));
const canvas=$('scene');
let gl,model,matrices,meshes,preview,triangles,shader,buffers,loaded=false;
let picker,g;
let readyFrame=null,dirty=true,raf=0,settleTimer,noticeTimer;
const parts=new Map(),partsByIndex=[],palette=new Map(),cableParts=new Set();
const frameCache=new Map();
const state={
    frame:215,selected:null,solo:false,group:'all',screws:false,slice:false,axis:1,flip:1,
    shift:.5,azimuth:-1.04,elevation:.32,center:[0,0,.295],size:.84,pan:[0,0],
    spin:false,playing:false,dragging:false,moving:false,filter:'',sortMass:false,
    follow:true,followPart:false
};
let view=null,bounds=null,currentMeshes=[],drawCount=0,usingQuick=false;
const materials={
    motor:'Moteur',alu:'Aluminium',alu_dark:'Aluminium foncé',nylon:'Polyamide',nylon_light:'Polyamide clair',
    carbon:'Carbone',pcb:'Circuit imprimé',rubber:'Élastomère',steel:'Acier',tyre:'Bandage',brass:'Laiton',
    glass:'Verre',white:'Blanc',orange:'Orange',battery:'Cellules',polycarb:'Polycarbonate',lidar_white:'LiDAR',
    motor_black:'Moteur noir',led:'Éclairage',red:'Rouge',tpu:'TPU',foam:'Mousse',cap:'Cache'
};
const names={
    amp:'Amplificateur audio',ant_lead:'Câble d’antenne',ant_plugs:'Connecteurs d’antenne',arm_detent_pin:'Axe de verrouillage du bras',
    arm_detent_plunger:'Poussoir du bras',arm_stop_cup:'Coupelle de butée',arm_stop_post:'Axe de butée',battery_plus:'Positif batterie',
    bay_lid:'Couvercle de soute',belly_pan:'Protection inférieure',bms:'Gestion de batterie',brake_res:'Résistance de freinage',
    bushing:'Bague',cable_clip:'Clip de câble',cam_plug:'Connecteur de caméra',can_if:'Interface CAN',can_lead:'Câble CAN',
    cargo_label:'Étiquette de charge',cargo_label_bay:'Étiquette de soute',charge_socket:'Prise de recharge',clamp:'Bride',
    clamp_pad:'Patin de bride',coil_drv:'Commande de bobine',comp_fan:'Ventilateur du calculateur',comp_gasket:'Joint du calculateur',
    comp_tray:'Support du calculateur',console_lid:'Couvercle de console',contactor_studs:'Bornes du contacteur',cradle:'Berceau',
    dcdc:'Convertisseur continu',deck:'Platine',drawer_runner:'Glissière de tiroir',drive_ring:'Couronne d’entraînement',
    estop:'Arrêt d’urgence',estop_nut:'Écrou d’arrêt d’urgence',eth_switch:'Commutateur Ethernet',eth_lead:'Câble Ethernet',
    flex_clamp:'Bride de flexible',flex_cover:'Capot de flexible',flex_ferrule:'Embout de flexible',gland:'Presse-étoupe',
    guide_block:'Bloc de guidage',harness:'Faisceau',heat_block:'Bloc thermique',imu:'Centrale inertielle',imu_lead:'Câble de centrale inertielle',
    latch:'Verrou',latch_ball:'Bille du verrou',latch_bolt:'Pêne du verrou',latch_case:'Boîtier du verrou',latch_cover:'Couvercle du verrou',
    latch_crank:'Manivelle de verrou',led_drv:'Pilote de LED',led_lead:'Câble LED',led_line:'Bande à LED',led_plug:'Connecteur LED',
    light_lens:'Optique d’éclairage',light_pcb:'Circuit d’éclairage',lte_ant:'Antenne LTE',mast_box:'Boîtier du mât',mast_pin:'Axe du mât',
    mast_stop:'Butée du mât',omni_plates:'Flasques de roulette',orin_nx:'Calculateur Orin NX',pack_frame:'Cadre de batterie',
    pack_liner:'Garniture de batterie',pack_minus:'Borne négative',pack_plus:'Borne positive',pack_post:'Plot de batterie',
    pack_ring:'Bague de batterie',panel_bush:'Douille de panneau',pinion:'Pignon',post_insert:'Insert de plot',power_button:'Bouton marche',
    precharge:'Précharge',rc_relay:'Relais radio',reg:'Régulateur',relay_coil:'Bobine de relais',rim_strip:'Bande de rebord',
    ring_shim:'Cale annulaire',rod_pad:'Patin de tige',router:'Routeur',servo:'Servomoteur',servo_clip:'Clip du servomoteur',
    servo_if:'Interface du servomoteur',slide_tape:'Bande de glissement',speaker:'Haut-parleur',tip_bearing:'Roulement de roulette',
    tip_spacer:'Entretoise de roulette',usb_can:'Interface USB-CAN',usb_port:'Port USB',usbc_lead:'Câble USB-C',wifi_ant:'Antenne Wi-Fi',
    white_ring:'Anneau blanc',
    drive:'Moteur de roue',shaft:'Arbre de roue',hub:'Moyeu',snout:'Fusée',disc:'Disque',star:'Étoile de roue',cap:'Flasque',plug:'Bouchon',
    edge_ring:'Bague périphérique',vring:'Joint en V',plate:'Plateau latéral',belt_panel:'Panneau central',cells:'Groupe de 39 cellules',
    cell_ends:'Embouts de cellules',pack_floor:'Fond de batterie',pack_window:'Fenêtre de batterie',pack_insulation:'Isolant de batterie',
    pack_bond:'Collage du bloc',pack_fuse:'Fusible du bloc',drawer:'Tiroir',drawer_face:'Façade du tiroir',latch_shaft:'Axe du verrou',
    arm_act:'Actionneur du bras',arm_ring:'Couronne du bras',arm_hub:'Moyeu du bras',arm_trunnion:'Tourillon du bras',
    arm_tube:'Tube du bras',arm_journal:'Palier du bras',arm_tip:'Extrémité du bras',arm_saddle:'Support du bras',tip_shaft:'Axe des roulettes',
    cam_window:'Fenêtre de caméra',camera:'Caméra',camera_bed:'Berceau de caméra',cam_lead:'Câble de caméra',guard:'Protection',
    lid:'Couvercle',flex_guide:'Guide de câble',flex_guide_cap:'Capot du guide',flex_saddle:'Support de guide',rod:'Tige du mât',
    lidar:'LiDAR',lidar_cable:'Câble LiDAR',lidar_bracket:'Support du LiDAR',lidar_plug:'Connecteur du LiDAR',mast_cap:'Tête du mât',
    rack:'Crémaillère',rc_rx:'Récepteur radio',relay_pre:'Relais de précharge',contactor:'Contacteur',bus_cap:'Condensateur du bus',
    comp_cover:'Couvercle du calculateur',dc_fuse:'Fusible du bus',dc_lead:'Câble du bus',ptc_12v:'Protection 12 V',
    plate_rim:'Rebord imprimé',bearing:'Roulement',shim:'Cale',shell:'Segment de coque',web:'Nervure',circlip:'Circlip',
    rim_nut:'Écrou du rebord',stop_strip:'Bande de butée',side_pad:'Patin latéral',crown_pad:'Patin de couronne',skate_core:'Noyau de roulette',
    skate_tread:'Bandage de roulette',skate_cap:'Flasque de roulette',tip_clutch:'Roue libre',omni_rollers:'Galets omnidirectionnels'
};
const bodies={wheelL:'Roue gauche',wheelR:'Roue droite',base:'Châssis',mast:'Mât',armF:'Bras avant',armR:'Bras arrière',tipF:'Roulette avant',tipR:'Roulette arrière'};
const kind={custom:'Pièce fabriquée',cots:'Composant du commerce',fastener:'Fixation',consumable:'Consommable'};
const choices=[['plate_R','Plateau'],['plate_rim_R1','Rebord'],['drive_R','Transmission'],['arm_tube_F','Bras avant'],['cells_R','Batterie'],['lidar','LiDAR'],['bearing0_R','Roulement'],['cam_lead_F','Câblage']];
function caption(key){
    if(model.joints[key])return 'Vis M'+model.joints[key].d+' × '+model.joints[key].L;
    if(names[key])return names[key];
    let base=key.replace(/_[LFR][0-9]*$/,'').replace(/[0-9]+$/,'');
    if(names[base])return names[base];
    if(/_n?washer/.test(key))return 'Rondelle';
    if(/_insert/.test(key))return 'Insert';
    if(/_nut/.test(key))return 'Écrou';
    if(/_pem/.test(key))return 'Écrou à sertir';
    if(/^wago_/.test(key))return key.endsWith('levers')?'Leviers de borne':'Bornier de raccordement';
    if(cableParts.has(key))return 'Câble';
    if(/_p[0-9]+$/.test(key)&&model.parts[key].note)return 'Élément de '+model.parts[key].note;
    return key;
}
function mass(v){
    if(v===0)return '0 g';
    if(v<.00001)return '< 0,01 g';
    return v>=1?fr(v,3)+' kg':fr(v*1000,v>=.1?1:2)+' g';
}
function normalize(s){return s.toLowerCase().normalize('NFD').replace(/[\u0300-\u036f]/g,'').replace(/[ _-]+/g,' ').trim()}
function groupMatch(key,p){
    switch(state.group){
        case 'all':return true;
        case 'bare':return !['wheelL','wheelR'].includes(p.body);
        case 'wheel':return p.sub==='wheel';
        case 'arm':return p.sub==='arm';
        case 'shell':return /^(shell|cap_|plug_|side_pad|crown_pad|edge_ring|web|stop_strip)/.test(key);
        case 'core':return /^(plate_|rim_|flex_guide|flex_saddle|belt_panel)/.test(key);
        case 'power':return /^(cell|pack|balance|bus_|bms|fuse|dc_|contactor|trunk|precharge)/.test(key);
        case 'mast':return p.body==='mast'||/^(lidar|camera|cam_|mast_)/.test(key);
        case 'fasteners':return p.kind==='fastener';
        case 'cables':return cableParts.has(key);
    }
    return false;
}
function shown(key,p){
    if(state.solo)return key===state.selected;
    return (state.group==='all'||groupMatch(key,p))&&(!state.screws||p.kind!=='fastener');
}
function colorChip(rgb){
    return 'rgb('+rgb.map(s=>Math.round(clamp(255*Math.pow(s,.45),0,255))).join(',')+')';
}
function partIndex(){
    for(const o of model.objects)if(o.frames)cableParts.add(o.part);
    for(const [key,p] of Object.entries(model.parts)){
        const part={...p,key,i:parts.size,related:new Map(),joints:[]};
        part.title=caption(key);
        part.query=normalize([part.title,key,materials[p.look],bodies[p.body],kind[p.kind],...(p.objects.map(j=>model.objects[j].name))].join(' '));
        part.color=colorChip(model.objects[p.objects[0]].color);
        parts.set(key,part);partsByIndex.push(part);
    }
    for(const [a,b,note] of model.links){
        parts.get(a).related.set(b,note);parts.get(b).related.set(a,note);
    }
    for(const [k,q] of Object.entries(model.joints)){
        for(const v of [k,...q.members])if(parts.has(v))parts.get(v).joints.push(k);
    }
    for(const o of model.objects){
        o.id=parts.get(o.part).i;
        o.rgb=new Float32Array(o.color);
    }
    const a=partsByIndex.length;
    if(a!==1261||Object.keys(model.joints).length!==454||cableParts.size!==35||model.frameCount!==216)nan('Inventaire incomplet.');
}
function element(tag,cls,str){
    const t=document.createElement(tag);if(cls)t.className=cls;if(str)t.textContent=str;return t;
}
function button(str,callback,cls){
    const b=element('button',cls||'',str);b.onclick=callback;return b;
}
const collate=new Intl.Collator('fr',{numeric:true});
function populate(){
    const frag=document.createDocumentFragment(),isFast=state.screws;
    const keys=normalize(state.filter).split(' ').filter(Boolean);
    let list=partsByIndex.filter(p=>groupMatch(p.key,p)&&(!isFast||p.kind!=='fastener')&&keys.every(k=>p.query.includes(k)));
    if(state.sortMass)list.sort((a,b)=>b.massKg-a.massKg);
    else list.sort((a,b)=>collate.compare(a.title,b.title)||collate.compare(a.key,b.key));
    for(const p of list){
        const id=p.key;
        const row=button('',()=>selectPart(id,false),'entry');row.dataset.id=id;row.setAttribute('aria-pressed',String(state.selected===id));
        row.ondblclick=()=>selectPart(id,true);
        const info=element('span'),chip=element('i');chip.style.setProperty('--chip',p.color);
        info.append(element('span','',p.title));
        info.append(element('small','',p.title===id?kind[p.kind]:id));
        row.append(chip,info,element('div','mass',mass(p.massKg)));frag.append(row);
    }
    if(!list.length)frag.append(element('p','empty','Aucune référence. Modifie la recherche ou le filtre.'));
    $('list').replaceChildren(frag);$('list').scrollTop=0;
    value('result',fr(list.length,0)+' référence'+(list.length===1?'':'s'));
    value('sort',state.sortMass?'Masse ↓':'A → Z');
}
function spot(key){
    if(!parts.has(key))return;
    if(!shown(key,parts.get(key))&&!state.solo)resetGroup();
    selectPart(key,true);
}
function details(){
    const d=$('detail');d.replaceChildren();$('card').scrollTop=0;
    $('browse').hidden=!!state.selected;
    $('isolate').disabled=!state.selected;
    toggle('isolate',state.solo);
    for(const b of $('list').querySelectorAll('[aria-pressed=true]'))b.setAttribute('aria-pressed','false');
    if(!state.selected)return;
    const p=parts.get(state.selected);
    const current=$('list').querySelector('[data-id="'+CSS.escape(p.key)+'"]');
    if(current)current.setAttribute('aria-pressed','true');
    const t=element('div','stack');
    const x=button('×',()=>selectPart(null,false),'quiet');x.setAttribute('aria-label','Fermer la fiche');
    t.append(element('h2','',p.title),x);d.append(t,element('span','ref',p.key));
    const dl=element('dl'),measure=(n,s)=>dl.append(element('dt','',n),element('dd','',s));
    measure('Masse CAO',mass(p.massKg));
    measure('Groupe',bodies[p.body]);measure('Type',kind[p.kind]);
    measure('Aspect',materials[p.look]||p.look);
    measure('Objets',String(p.objects.length));d.append(dl);
    if(p.bounds){
        const size=p.bounds.slice(3).map((v,j)=>fr((v-p.bounds[j])*1000,1));
        d.append(element('div','fine','Encombrement X, Y, Z · '+size.join(' × ')+' mm'));
    }
    if(p.note)d.append(element('div','fine','Référence associée · '+p.note));
    if(cableParts.has(p.key))d.append(element('div','fine','Câble déformable · géométrie par pose'));
    const controls=element('div','action');
    controls.append(button(state.solo?'Ensemble':'Isoler',()=>isolate()),button('Centrer',focusSelection),button('Copier la réf.',()=>copyName(p.key)));
    d.append(controls);
    function links(title,count){
        const more=element('details'), list=element('div','links');
        more.append(element('summary','',title+' · '+count),list);d.append(more);return list;
    }
    if(p.joints.length){
        const box=links('Liaisons vissées',p.joints.length);
        for(const j of p.joints){
            const q=model.joints[j];box.append(button('M'+q.d+' × '+q.L+' · '+j,()=>spot(j)));
            for(const l of q.members)if(l!==p.key&&parts.has(l))box.append(button(l,()=>spot(l)));
        }
    }
    if(p.related.size){
        const box=links('Pièces liées',p.related.size);
        for(const [id,note] of p.related){
            const b=button(id,()=>spot(id));b.title=note;
            box.append(b);if(note)box.append(element('p','',note));
        }
    }
}
async function copyName(id){
    try{await navigator.clipboard.writeText(id);notice('Référence copiée')}
    catch{
        const r=document.createRange();r.selectNodeContents(document.querySelector('.ref'));
        const s=window.getSelection();s.removeAllRanges();s.addRange(r);notice('Référence sélectionnée');
    }
}
function notice(msg,delay=1550){
    clearTimeout(noticeTimer);value('feedback',msg);
    if(delay)noticeTimer=setTimeout(()=>value('feedback',''),delay);
}
const vs=`#version 300 es
precision highp float;
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
uniform mat4 transform;
uniform mat4 camera;
out vec3 N;
out vec3 P;
void main(){
    vec4 p = transform * vec4(position,1.0);
    P=p.xyz; N=mat3(transform)*normal;
    gl_Position=camera*p;
}`;
const fs=`#version 300 es
precision highp float;
in vec3 P;
in vec3 N;
out vec4 outColor;
uniform vec3 paint;
uniform vec4 props;
uniform vec4 plane;
uniform vec3 eye;
uniform vec3 side;
uniform float zmin;
uniform bool identify;
uniform float span;
const vec3 bronze=vec3(1.,.51,.1);
const vec3 zenith=vec3(.39,.45,.48);
const vec3 lower=vec3(.27,.29,.26);
float saturate(float x){return clamp(x,0.,1.);}
float panel(vec3 r,vec3 dir,vec3 h,float aspect,float blur){
    float facing=dot(r,dir);
    if(facing<=0.)return 0.;
    vec3 n=normalize(cross(dir,h));
    vec3 t=normalize(cross(n,dir));
    vec2 d=abs(vec2(dot(r,n),dot(r,t)))/max(.01,facing);
    return 1.-smoothstep(.68-blur,.69+blur,max(d.x*aspect,d.y));
}
vec3 environment(vec3 r,float rough){
    float a=smoothstep(-.28,.6,r.z);
    vec3 result=mix(lower,zenith,a);
    result += vec3(.38,.41,.42)*smoothstep(.57,.98,r.z);
    float d=.015+rough*rough*.83;
    vec3 top=vec3(0.,0.,1.);
    vec3 L=normalize(vec3(-.6,-.45,.82));
    vec3 R=normalize(vec3(.48,.8,.44));
    vec3 W=normalize(vec3(.8,-.52,.1));
    float refl=1.-.64*rough;
    result+=refl*(vec3(2.7,2.52,2.35)*panel(r,L,top,1.5,d)
              +vec3(2.3,2.55,2.8)*panel(r,R,top,2.5,d)
              +vec3(1.46,1.43,1.38)*panel(r,W,top,3.8,d)
              +vec3(2.2)*panel(r,top,vec3(.5,-.87,0.),2.55,d));
    result*=1.-.63*(1.-smoothstep(.013,.085+d*.12,abs(r.z+.14)));
    return result;
}
vec3 lumaMap(vec3 x){
    // Soft shoulder in scene-linear light, then sRGB transfer.
    x=clamp(x*(1.15+.09*x)/(1.+.99*x),0.,1.);
    return mix(12.92*x,1.055*pow(x,vec3(1./2.4))-.055,step(vec3(.0031308),x));
}
void main(){
    if(dot(P,plane.xyz)>plane.w)discard;
    if(identify){outColor=vec4(paint,1.);return;}
    vec3 n=normalize(N);
    if(dot(eye,n)<0.)n=-n;
    float metal=props.x,rough=props.y;
    float ink=props.z;
    vec3 base=mix(paint,vec3(.93,.32,.045),max(0.,ink));
    vec3 r=reflect(-eye,n);
    float nv=saturate(dot(n,eye));
    vec3 f0=mix(vec3(.037),base,metal);
    vec3 fres=f0+(vec3(1)-f0)*pow(1.-nv,5.);
    vec3 l=normalize(vec3(-.57,-.44,.91));
    float nl=saturate(dot(n,l));
    float rim=saturate(dot(n,normalize(vec3(.5,.82,.59))));
    float sky=saturate(.6+.4*n.z);
    vec3 diff=base*((.41+.34*sky+.61*nl+.13*rim)*vec3(1.,.99,.968)+.25*max(dot(n,side),0.));
    vec3 radiance=(1.-metal)*diff*(vec3(1.)-fres)+environment(r,rough)*fres;
    float floorLight=smoothstep(0.,max(.004,span*.16),P.z-zmin);
    radiance*=mix(.67,1.,floorLight);
    if(ink>0.)radiance+=vec3(.32,.058,.005)+bronze*.7*pow(1.-nv,2.);
    if(ink<0.)radiance*=.56;
    vec3 col=lumaMap(radiance);
    if(ink<0.)col=mix(col,vec3(dot(col,vec3(.21,.72,.07))),.55);
    if(length(plane.xyz)>.5 && abs(dot(P,plane.xyz)-plane.w)<.00125*span)col=mix(col,vec3(.95,.50,.10),.9);
    outColor=vec4(col,props.w);
}`;
function program(vertex,frag){
    const p=gl.createProgram();
    function attach(type,code){
        const s=gl.createShader(type);gl.shaderSource(s,code);gl.compileShader(s);
        if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))nan(gl.getShaderInfoLog(s));
        gl.attachShader(p,s);gl.deleteShader(s);
    }
    attach(gl.VERTEX_SHADER,vertex);attach(gl.FRAGMENT_SHADER,frag);gl.linkProgram(p);
    if(!gl.getProgramParameter(p,gl.LINK_STATUS))nan(gl.getProgramInfoLog(p));
    return p;
}
function buffer(kind,array){
    const b=gl.createBuffer();gl.bindBuffer(kind,b);gl.bufferData(kind,array,gl.STATIC_DRAW);
    if(gl.getError()!==gl.NO_ERROR)nan('Mémoire graphique insuffisante. Essaie la version légère.');
    return b;
}
function initScene(binary,alternate,table){
    const o=model.offsets,n=model.vertexCount;
    const pos=new Float32Array(binary,o.positions,3*n);
    const normals=new Float32Array(binary,o.normals,3*n);
    const ids=new Uint32Array(binary,o.indices,model.indexCount);
    matrices=new Float32Array(binary,o.matrices,model.frameCount*model.groupCount*16).slice();
    meshes=model.meshes;preview=table?table.meshes:null;
    shader=program(vs,fs);gl.useProgram(shader);
    g={};
    for (const name of ['paint','props','transform','plane','camera','eye','side','span','identify','zmin'])
        g[name]=gl.getUniformLocation(shader,name);
    buffers={};
    gl.bindVertexArray(gl.createVertexArray());
    for(const [i,arr] of [[0,pos],[1,normals]]){
        buffers[i]=buffer(gl.ARRAY_BUFFER,arr);gl.enableVertexAttribArray(i);
        gl.vertexAttribPointer(i,3,gl.FLOAT,false,0,0);
    }
    buffers.indices=buffer(gl.ELEMENT_ARRAY_BUFFER,ids);
    if(alternate)buffers.low=buffer(gl.ELEMENT_ARRAY_BUFFER,new Uint32Array(alternate));
    gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.disable(gl.DITHER);
    gl.disable(gl.CULL_FACE);
    // Exact IDs require one unblended sample. A multisampled colour buffer
    // can average two neighboring IDs into an unrelated part number.
    picker=gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER,picker);
    for(const [kind,type] of [[gl.COLOR_ATTACHMENT0,gl.RGBA8],[gl.DEPTH_ATTACHMENT,gl.DEPTH_COMPONENT24]]){
        const rb=gl.createRenderbuffer();
        gl.bindRenderbuffer(gl.RENDERBUFFER,rb);
        gl.renderbufferStorage(gl.RENDERBUFFER,type,1,1);
        gl.framebufferRenderbuffer(gl.FRAMEBUFFER,kind,gl.RENDERBUFFER,rb);
    }
    if(gl.checkFramebufferStatus(gl.FRAMEBUFFER)!==gl.FRAMEBUFFER_COMPLETE)nan('Sélection 3D indisponible.');
    gl.bindRenderbuffer(gl.RENDERBUFFER,null);
    gl.bindFramebuffer(gl.FRAMEBUFFER,null);
}
function instance(i,matrix,world){
    if(i<0)return null;
    const mesh=meshes[i],b=mesh.bounds;
    const c=[(b[0]+b[3])*.5,(b[1]+b[4])*.5,(b[2]+b[5])*.5];
    const half=[(b[3]-b[0])*.5,(b[4]-b[1])*.5,(b[5]-b[2])*.5];
    const a=matrix,mid=[],radius=[];
    for(let j=0;j<3;j++){
        mid.push(a[12+j]+a[j]*c[0]+a[j+4]*c[1]+a[j+8]*c[2]);
        radius.push(Math.abs(a[j])*half[0]+Math.abs(a[j+4])*half[1]+Math.abs(a[j+8])*half[2]);
    }
    return {i,mesh,matrix,mid,radius,world};
}
function union(data){
    const box=[Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity];
    for(const o of data){
        for(let k=0;k<3;k++){
            box[k]=Math.min(box[k],o.mid[k]-o.radius[k]);
            box[k+3]=Math.max(box[k+3],o.mid[k]+o.radius[k]);
        }
    }
    return box;
}
function frameMeshes(k){
    if(frameCache.has(k))return frameCache.get(k);
    const data=[];
    for(const o of model.objects){
        const pair=o.frames?o.frames[k]:[o.mesh,-1];
        const start=(k*model.groupCount+o.group)*16;
        if(pair[0]>=0)data.push(instance(pair[0],matrices.subarray(start,start+16),o));
        if(pair[1]>=0)data.push(instance(pair[1],identity,o));
    }
    if(frameCache.size>4)frameCache.delete(frameCache.keys().next().value);
    frameCache.set(k,data);return data;
}
function refresh(){
    const a=frameMeshes(state.frame);
    currentMeshes=a.filter(x=>shown(x.world.part,partsByIndex[x.world.id]));
    if(!currentMeshes.length){
        // Empty filter is a real result. Never present the entire robot as a
        // single isolated part while it is missing from this pose.
        notice('Aucune surface visible sur cette pose.');
    }
    bounds=(!currentMeshes.length||state.group==='all'&&!state.solo&&!state.screws)?model.frameBounds[state.frame]:union(currentMeshes);
    currentMeshes.sort((a,b)=>Number(a.world.clear)-Number(b.world.clear));
    readyFrame=state.frame;
}
function axes(){
    const a=state.azimuth,e=state.elevation;
    const eye=[Math.cos(a)*Math.cos(e),Math.sin(a)*Math.cos(e),Math.sin(e)];
    const side=unit(cross([0,0,1],eye)),up=cross(eye,side);
    return {eye,side,up};
}
function fitValues(b){
    const {side,up}=axes(),aspect=Math.max(.2,canvas.clientWidth/Math.max(1,canvas.clientHeight));
    const center=mul(add(b.slice(0,3),b.slice(3)),.5),dim=sub(b.slice(3),b.slice(0,3));
    const w=dot(side.map(Math.abs),dim),h=dot(up.map(Math.abs),dim);
    const size=Math.max(h*1.35,w*1.17/aspect,.001);
    return {center,size};
}
function recenter(smooth=false){
    if(!loaded)return;
    const shownSelection=state.followPart&&state.selected?currentMeshes.filter(x=>x.world.part===state.selected):[];
    const b=shownSelection.length?union(shownSelection):bounds;
    const next=fitValues(b);
    // The full robot fits inside the two near-spherical caps in the home shot.
    // Use its real diagonal in the viewing plane for tighter framing.
    if(!state.solo&&!state.followPart&&state.group==='all'&&state.frame>=206){
        next.size=Math.max(.85,.88/Math.max(.25,canvas.clientWidth/canvas.clientHeight));
    }
    if(smooth){
        state.center=compact(state.center,next.center,.34);
        state.size=Math.max(next.size*.9,.76*state.size+.24*next.size);
    }else{
        state.center=next.center;state.size=next.size;state.pan=[0,0];
    }
}
function camera(){
    const {eye,side,up}=axes();
    const aspect=canvas.width/canvas.height;
    const height=state.size,width=height*aspect;
    const center=sub(state.center,add(mul(side,state.pan[0]),mul(up,state.pan[1])));
    const right=mul(side,2/width),vertical=mul(up,2/height);
    const deep=mul(eye,-1/Math.max(2.2,height*1.8));
    const column=new Float32Array([
        right[0],vertical[0],deep[0],0,
        right[1],vertical[1],deep[1],0,
        right[2],vertical[2],deep[2],0,
        -dot(right,center),-dot(vertical,center),-dot(deep,center),1
    ]);
    return {eye,side,up,height,width,center,column};
}
function clipping(){
    if(!state.slice)return [0,0,0,1];
    const axis=state.axis,s=state.flip;
    const plane=[0,0,0,s*(bounds[axis]+state.shift*(bounds[axis+3]-bounds[axis]))];plane[axis]=s;
    return plane;
}
function visible(v,item){
    const m=sub(item.mid,v.center),r=item.radius;
    const width=dot(r,v.side.map(Math.abs)),height=dot(r,v.up.map(Math.abs));
    return Math.abs(dot(m,v.side))<v.width*.5+width && Math.abs(dot(m,v.up))<v.height*.5+height;
}
function draw(identify=false){
    if(!loaded)return;
    if(readyFrame!==state.frame)refresh();
    const quick=state.dragging||state.playing||state.spin||state.moving;
    if(!identify){
        const factor=quick?.93:Math.min(2,Math.max(1.32,devicePixelRatio));
        const w=Math.min(3000,Math.round(canvas.clientWidth*factor)),h=Math.min(2700,Math.round(canvas.clientHeight*factor));
        if(!w||!h)return;
        if(w!==canvas.width||h!==canvas.height){canvas.width=w;canvas.height=h}
        gl.viewport(0,0,w,h);
    }
    view=camera();gl.useProgram(shader);gl.clearColor(0,0,0,0);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,quick&&preview?buffers.low:buffers.indices);
    gl.uniformMatrix4fv(g.camera,false,view.column);
    gl.uniform3fv(g.eye,view.eye);gl.uniform3fv(g.side,view.side);
    gl.uniform4fv(g.plane,clipping());
    gl.uniform1f(g.zmin,bounds[2]);gl.uniform1f(g.span,state.size);gl.uniform1i(g.identify,identify);
    let translucent=false,number=0,count=0;
    gl.disable(gl.BLEND);gl.depthMask(true);
    for(const o of currentMeshes){
        const w=o.world;
        if(!visible(view,o))continue;
        if(state.slice){
            const ax=state.axis;
            const cut=bounds[ax]+state.shift*(bounds[ax+3]-bounds[ax]);
            if((o.mid[ax]-cut)*state.flip>o.radius[ax])continue;
        }
        if(!identify&&!translucent&&w.clear){
            translucent=true;gl.enable(gl.BLEND);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
            gl.depthMask(false);
        }
        gl.uniformMatrix4fv(g.transform,false,o.matrix);
        if(identify){
            const k=w.id+1;gl.uniform3f(g.paint,(k&255)/255,((k>>8)&255)/255,0.);
        }else{
            const active=state.selected===w.part;
            gl.uniform3fv(g.paint,w.rgb);
            gl.uniform4f(g.props,w.metallic,w.roughness,active?(state.solo?0:.72):(state.selected?-1:0),w.clear&&!active?.29:1);
        }
        const [first,cnt]=quick&&preview?preview[o.i]:[o.mesh.first,o.mesh.count];
        gl.drawElements(gl.TRIANGLES,cnt,gl.UNSIGNED_INT,4*first);
        count+=cnt/3;number++;
    }
    gl.disable(gl.BLEND);gl.depthMask(true);
    if(!identify){
        usingQuick=!!(preview&&quick);triangles=count;drawCount=number;
        value('fidelity',model.preview?'Aperçu allégé':usingQuick?'Aperçu en mouvement':'Maillages complets');
        widget();
        canvas.dataset.frame=state.frame;
        canvas.dataset.count=count;
    }
}
function widget(){
    const cvs=$('widget'),c=cvs.getContext('2d');c.clearRect(0,0,170,144);
    for(const [axis,i]of [[0,'X'],[1,'Y'],[2,'Z']]){
        const u=view.side[axis],v=view.up[axis],color=['#b85c47','#267760','#466aa0'][axis];
        c.beginPath();c.moveTo(85,71);c.lineTo(85+u*44,71-v*44);
        c.strokeStyle=color;c.lineWidth=3.1;c.lineCap='round';c.stroke();
        c.fillStyle=color;c.font='bold 20px system-ui';c.textAlign='center';c.textBaseline='middle';
        c.fillText(i,85+u*60,71-v*60);
    }
    const ratio=canvas.clientHeight/state.size;
    const mm=88/ratio*1000,base=Math.pow(10,Math.floor(Math.log10(mm)));
    const val=base*(mm/base>=5?5:mm/base>=2?2:1);
    $('scaleBar').style.width=val*ratio/1000+'px';
    value('scale',(val<1?fr(val,2):fr(val,0))+' mm');
}
function pick(x,y){
    if(!loaded)return null;
    const rect=canvas.getBoundingClientRect();
    const px=clamp(Math.floor((x-rect.left)*canvas.width/rect.width),0,canvas.width-1);
    const py=clamp(canvas.height-1-Math.floor((y-rect.top)*canvas.height/rect.height),0,canvas.height-1);
    const rgb=new Uint8Array(4);
    gl.bindFramebuffer(gl.FRAMEBUFFER,picker);
    try{
        gl.viewport(-px,-py,canvas.width,canvas.height);
        draw(true);
        gl.readPixels(0,0,1,1,gl.RGBA,gl.UNSIGNED_BYTE,rgb);
    }finally{
        gl.bindFramebuffer(gl.FRAMEBUFFER,null);
        gl.viewport(0,0,canvas.width,canvas.height);
    }
    const i=rgb[0]+rgb[1]*256-1;
    return rgb[3]&&partsByIndex[i]?partsByIndex[i].key:null;
}
let playOrigin=0,playStep=0,spinTime=0,orbitBuild=false;
function viewTitle(){
    const k=state.frame,sel=state.selected;
    let title=k===0?'Vue éclatée':k===215?'Robot assemblé':'Montage en cours';
    if(state.group!=='all')title=$('group').selectedOptions[0].textContent;
    if(state.solo&&sel)title=parts.get(sel).title;
    if(state.slice&&!state.solo)title='Coupe · '+title.toLowerCase();
    value('stageTitle',title);
    value('stageNumber','02  /  '+(state.solo&&sel?sel:'Assemblage'));
}
function updateLabels(){
    viewTitle();
    $('scrub').value=state.frame;
    $('scrub').setAttribute('aria-valuetext','Pose '+(state.frame+1)+' sur 216');
    $('number').innerHTML=String(state.frame+1)+' <span>/ 216</span>';
    toggle('spread',state.frame===0);toggle('built',state.frame===215);
    $('prev').disabled=state.frame===0;$('next').disabled=state.frame===215;
    toggle('rotate',state.spin);toggle('slice',state.slice);toggle('screws',state.screws);
    toggle('isolate',state.solo);$('cutbox').hidden=!state.slice;
    $('playIcon').innerHTML=state.playing?'<path d="M7 5v14M17 5v14" stroke-width="4"/>':'<path d="M7 4v16l13-8z" fill="currentColor" stroke="none"/>';
    $('play').setAttribute('aria-label',state.playing?'Pause':'Lecture');
}
function invalidate(){
    if(!loaded)return;
    dirty=true;
    if(!raf)raf=requestAnimationFrame(loop);
}
function moving(){
    state.moving=true;clearTimeout(settleTimer);
    settleTimer=setTimeout(()=>{state.moving=false;invalidate()},180);
}
function loop(t){
    raf=0;if(!loaded)return;
    if(state.spin){
        if(spinTime)state.azimuth+=Math.min(.075,(t-spinTime)*.00035);
        spinTime=t;dirty=true;
    }
    if(state.playing){
        const k=playStep+Math.floor(Math.max(0,t-playOrigin)*.024*Number($('speed').value));
        if(orbitBuild&&state.follow&&!state.spin){
            const u=clamp((k-42)/161,0,1);
            const ease=u*u*u*(10.+u*(-15.+6.*u));
            state.azimuth=-.24-.8*ease;state.elevation=1.38-1.06*ease;
        }
        if(k>=215){stop();seek(215)}
        else if(k!==state.frame)seek(k,true);
    }
    if(dirty){dirty=false;draw()}
    if(state.playing||state.spin)if(!raf)raf=requestAnimationFrame(loop);
}
function stop(){
    state.playing=false;state.spin=false;orbitBuild=false;spinTime=0;updateLabels();invalidate();
}
function seek(k,smooth=false){
    state.frame=clamp(Math.round(k),0,215);
    refresh();
    if(state.follow||state.followPart)recenter(smooth);
    updateLabels();invalidate();
}
function play(){
    if(state.playing){stop();return}
    state.follow=true;
    if(state.frame>=215){
        if(!state.selected&&state.group==='all'){state.azimuth=-.24;state.elevation=1.38;orbitBuild=true}
        seek(0);
    }
    playOrigin=performance.now();playStep=state.frame;
    state.playing=true;updateLabels();invalidate();
}
function resetGroup(){
    state.group='all';$('group').value='all';state.screws=false;
    state.filter='';$('query').value='';populate();
}
function allObjects(){
    stop();state.solo=false;state.selected=null;state.slice=false;
    state.follow=true;state.followPart=false;state.pan=[0,0];resetGroup();refresh();
    details();updateLabels();recenter();invalidate();
}
function home(){
    state.frame=215;state.azimuth=-1.04;state.elevation=.32;state.shift=.5;
    state.flip=1;state.axis=1;$('planeAxis').value='1';$('plane').value='500';allObjects();
}
function aimAtPart(){
    // Look along the thin dimension of the selected part. Offset the
    // normal slightly to retain a visible edge and reveal the thickness.
    const dims=bounds.slice(3).map((v,i)=>Math.max(0,v-bounds[i]));
    const i=dims.indexOf(Math.min(...dims));
    if(i===2){state.azimuth=-.92;state.elevation=1.18}
    else if(i===1){state.azimuth=state.selected.endsWith('_L')?1.9:-1.22;state.elevation=.25}
    else{state.azimuth=-.38;state.elevation=.31}
}
function selectPart(id,solo=false){
    stop();
    if(!id&&state.solo)return allObjects();
    const previous=state.solo;
    state.selected=id;state.solo=!!id&&solo;state.followPart=state.solo;
    if(id&&(!groupMatch(id,parts.get(id))||(state.screws&&parts.get(id).kind==='fastener')))resetGroup();
    if(solo){state.slice=false;state.follow=true}
    refresh();details();updateLabels();
    if(solo&&currentMeshes.length)aimAtPart();
    if(solo||previous)recenter();
    if(id&&!solo){
        const a=currentMeshes.filter(q=>q.world.part===id);
        if(!a.length)notice('Pièce sans surface sur cette pose.');
        else if(a.every(q=>!visible(view,q)))focusSelection();
        else notice(id+' · Isoler pour voir la pièce seule.');
    }
    invalidate();
}
function focusSelection(){
    stop();if(!state.selected)return;
    state.followPart=true;state.follow=true;recenter();invalidate();
}
function isolate(){
    if(state.selected)selectPart(state.selected,!state.solo);
}
function changeGroup(group){
    stop();state.group=group;
    if(group==='fasteners')state.screws=false;
    state.solo=false;state.followPart=false;state.follow=true;state.selected=null;
    refresh();details();populate();recenter();updateLabels();invalidate();
}
function fit(){
    state.follow=true;state.followPart=false;state.pan=[0,0];
    recenter();invalidate();
}
function zoom(f){
    state.followPart=false;state.follow=false;
    state.size=clamp(state.size*f,.0009,12);moving();invalidate();
}
function interaction(){
    $('rotate').onclick=()=>{orbitBuild=false;state.spin=!state.spin;spinTime=0;updateLabels();invalidate()};
    $('play').onclick=play;
    $('isolate').onclick=isolate;
    $('slice').onclick=()=>{
        state.slice=!state.slice;
        if(state.slice){
            state.flip=axes().eye[state.axis]>=0?1:-1;state.shift=.5;
            $('plane').value=500;
        }
        updateLabels();invalidate();
    };
    $('plane').oninput=e=>{state.shift=Number(e.target.value)/1000;moving();invalidate()};
    $('planeAxis').onchange=e=>{state.axis=Number(e.target.value);state.flip=axes().eye[state.axis]>=0?1:-1;invalidate()};
    $('flip').onclick=()=>{state.flip*=-1;invalidate()};
    $('prev').onclick=()=>{stop();seek(state.frame-1)};
    $('next').onclick=()=>{stop();seek(state.frame+1)};
    $('scrub').oninput=e=>{const target=Number(e.target.value);stop();moving();seek(target)};
    $('speed').onchange=()=>{playStep=state.frame;playOrigin=performance.now()};
    $('spread').onclick=()=>{
        stop();state.follow=true;state.followPart=state.solo;
        state.azimuth=-.24;state.elevation=1.38;seek(0);
    };
    $('built').onclick=()=>{stop();state.follow=true;state.followPart=state.solo;state.azimuth=-1.04;state.elevation=.32;seek(215)};
    $('fit').onclick=fit;$('zoomIn').onclick=()=>zoom(.76);$('zoomOut').onclick=()=>zoom(1/.76);
    $('reset').onclick=home;$('clear').onclick=allObjects;
    $('query').oninput=e=>{state.filter=e.target.value;populate()};
    $('group').onchange=e=>changeGroup(e.target.value);
    $('screws').onclick=()=>{
        state.screws=!state.screws;
        if(state.screws&&state.group==='fasteners')$('group').value='all';
        changeGroup($('group').value);
    };
    $('sort').onclick=()=>{state.sortMass=!state.sortMass;populate()};
    $('query').onkeydown=e=>{
        if(e.key==='Enter'){
            const q=$('query').value.trim(),key=parts.has(q)?q:$('list').querySelector('[data-id]')?.dataset.id;
            if(key)spot(key);
        }
    };
    for(let i=0;i<choices.length;i++){
        const [key,title]=choices[i];const b=button('',()=>spot(key));
        b.append(element('span','icon',String(i+1).padStart(2,'0')),title);
        b.title=key;b.dataset.key=key;$('shortcuts').append(b);
    }
    const pointers=new Map();
    let down=null,panMode=false,dist=0;
    const two=()=>{
        const [a,b]=Array.from(pointers.values());
        return Math.hypot(a.x-b.x,a.y-b.y);
    };
    canvas.onpointerdown=e=>{
        canvas.setPointerCapture(e.pointerId);
        if(!pointers.size){
            down={x:e.clientX,y:e.clientY};panMode=e.shiftKey||e.button===1||e.button===2;
        }
        pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});
        if(pointers.size===2){dist=two();down=null}
    };
    canvas.onpointermove=e=>{
        if(!pointers.has(e.pointerId))return;
        const old=pointers.get(e.pointerId),x=e.clientX,y=e.clientY;
        pointers.set(e.pointerId,{x,y});
        if(down&&!state.dragging&&Math.hypot(x-down.x,y-down.y)<4)return;
        state.dragging=true;orbitBuild=false;
        if(pointers.size===2){
            const d=two();if(d>4&&dist>4)zoom(dist/d);dist=d;
        }else{
            const dx=x-old.x,dy=y-old.y;
            if(panMode){
                state.pan[0]+=dx*state.size/canvas.clientHeight;
                state.pan[1]-=dy*state.size/canvas.clientHeight;
                state.follow=state.followPart=false;
            }else{
                state.azimuth-=dx*.007;state.elevation=clamp(state.elevation+dy*.007,-1.56,1.56);
            }
            moving();invalidate();
        }
    };
    canvas.onpointercancel=canvas.onlostpointercapture=canvas.onpointerup=e=>{
        if(!pointers.has(e.pointerId))return;
        pointers.delete(e.pointerId);
        if(!pointers.size){
            const click=e.type==='pointerup'&&e.button===0&&!state.dragging&&down;
            state.dragging=false;down=null;
            if(click){const id=pick(e.clientX,e.clientY);selectPart(id,id&&state.solo)}
            invalidate();
        }
    };
    canvas.ondblclick=e=>{
        const id=pick(e.clientX,e.clientY);
        if(id)selectPart(id,true);else fit();
    };
    canvas.oncontextmenu=e=>e.preventDefault();
    canvas.addEventListener('wheel',e=>{
        e.preventDefault();zoom(Math.exp(clamp(e.deltaY*.0011,-.38,.38)));
    },{passive:false});
    window.addEventListener('keydown',e=>{
        if(e.target.matches('input,select,summary')||$('info').open||e.altKey||e.ctrlKey||e.metaKey)return;
        if(e.target.matches('button')&&(e.key===' '||e.key==='Enter'))return;
        switch(e.key.toLowerCase()){
            case ' ':play();break;
            case 'arrowright':stop();seek(state.frame+1);break;
            case 'arrowleft':stop();seek(state.frame-1);break;
            case 'f':fit();break;
            case 'r':home();break;
            case 'i':isolate();break;
            case '+':zoom(.8);break;
            case '-':zoom(1.25);break;
            case 'escape':allObjects();break;
            default:return;
        }
        e.preventDefault();
    });
    new ResizeObserver(()=>{if(state.follow||state.followPart)recenter();invalidate()}).observe($('viewport'));
    document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
}
function failure(e){
    loaded=false;if(raf)cancelAnimationFrame(raf);
    $('loadscreen').hidden=false;
    document.querySelector('.orb').style.display='none';$('progress').hidden=true;
    value('loading','Affichage interrompu');value('loadMsg',e.message||String(e));
    console.error(e);
}
function progress(percent,text){
    $('progress').value=percent;value('loadMsg',text);
}
async function unzip(id){
    const tag=$(id);
    let s=tag.textContent;tag.remove();
    if(!s)return null;
    const pieces=[];
    for(let i=0;i<s.length;i+=524288){
        const chars=atob(s.slice(i,i+524288)),a=new Uint8Array(chars.length);
        for(let j=0;j<a.length;j++)a[j]=chars.charCodeAt(j);
        pieces.push(a);
    }
    s='';
    const raw=new Blob(pieces).stream().pipeThrough(new DecompressionStream('gzip'));
    return new Response(raw).arrayBuffer();
}
async function checked(data,sha){
    if(!globalThis.crypto?.subtle)return;
    const value=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',data)))
        .map(n=>n.toString(16).padStart(2,'0')).join('');
    if(value!==sha)nan('Les données 3D ont été modifiées.');
}
async function init(){
    $('help').onclick=$('about').onclick=()=>{if(loaded)stop();$('info').showModal()};
    $('close').onclick=()=>$('info').close();
    canvas.addEventListener('webglcontextlost',e=>{
        e.preventDefault();failure(Error('Mémoire graphique indisponible. Recharge la page ou essaie l’édition légère.'));
    });
    gl=canvas.getContext('webgl2',{alpha:true,antialias:true,premultipliedAlpha:true,preserveDrawingBuffer:false});
    if(!gl)nan('WebGL 2 est nécessaire. Ouvre ce fichier dans un navigateur récent avec l’accélération graphique activée.');
    if(typeof DecompressionStream==='undefined')nan('La décompression intégrée exige un navigateur récent.');
    const json=data=>JSON.parse(new TextDecoder().decode(data));
    model=json(await unzip('dataMeta'));partIndex();populate();
    progress(15,'Nomenclature vérifiée · '+fr(model.objects.length,0)+' objets');
    const data=await unzip('dataMesh');
    await checked(data,model.sha256);
    progress(70,'Décodage des trajectoires et des câbles');
    const motion=await unzip('dataMotion'),table=await unzip('dataTable');
    let alternate=table?json(table):null;
    if(motion){
        await checked(motion,alternate.sha256);
        if(alternate.source!==model.sha256)nan('Aperçu associé à une autre édition.');
    }
    value('description',model.preview?
        'Édition légère. Les surfaces sont simplifiées pour la navigation. Les 1 261 références, les 216 poses et les 35 câbles sont conservés. Les valeurs de la fiche proviennent du modèle CAO complet.':
        'Édition intégrale. Au repos, le lecteur restitue les maillages originaux. Une géométrie temporairement simplifiée rend les déplacements plus fluides. La lecture peut sauter des poses en fonction de la puissance graphique. Utilise les flèches pour voir chacune des 216 poses.');
    value('fingerprint','Géométrie · SHA-256 '+model.sha256);
    progress(85,'Transfert des maillages à la carte graphique');
    initScene(data,motion,alternate);
    interaction();loaded=true;refresh();recenter();updateLabels();draw();
    $('loadscreen').hidden=true;document.body.dataset.ready='true';
}
init().catch(failure);
