// Film renderer: plays recordings (demo/record.py) of the physics simulation with the CAD model (cad/mesh.py) in them.
// Nothing here moves the robot: every pose comes from a recording.
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { Sky } from 'three/addons/objects/Sky.js';
const film = await (await fetch('out/baked.json')).json();       // film.json + camera path, written by filmspec.py (shoot.mjs runs it)

const q = new URLSearchParams(location.search), W = +(q.get('w') || 1920), H = +(q.get('h') || 1080);
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const $ = id => document.getElementById(id);
$('hud').style.transformOrigin = '0 0'; $('hud').style.transform = `scale(${W / 1920})`;
const R = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
R.setSize(W, H); $('gl').appendChild(R.domElement);
R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.toneMapping = THREE.AgXToneMapping; R.toneMappingExposure = 1.35;
const scene = new THREE.Scene(), cam = new THREE.PerspectiveCamera(34, W / H, .04, 300);

// ---------------------------------------------------------------- light: one sun, sky as image-based light
const sunDir = new THREE.Vector3(-.55, -.62, .72).normalize();
{
  const sky = new Sky(); sky.scale.setScalar(500); const u = sky.material.uniforms;
  u.up.value.set(0, 0, 1); u.turbidity.value = 2.2; u.rayleigh.value = .9; u.mieCoefficient.value = .003; u.mieDirectionalG.value = .8; u.sunPosition.value.copy(sunDir);
  const s2 = new THREE.Scene(); s2.add(sky); const pm = new THREE.PMREMGenerator(R);
  const g = new THREE.Mesh(new THREE.CircleGeometry(400, 24), new THREE.MeshBasicMaterial({ color: 0x55564f })); g.position.z = -3; s2.add(g);
  const env = pm.fromScene(s2, .02, .1, 1000); scene.environment = env.texture; scene.environmentIntensity = .42;
  const c = document.createElement('canvas'); c.width = 4; c.height = 256; const x = c.getContext('2d'), gr = x.createLinearGradient(0, 0, 0, 256);
  gr.addColorStop(0, '#5f94c9'); gr.addColorStop(.42, '#a9c8e2'); gr.addColorStop(.52, '#dfe8ec'); gr.addColorStop(1, '#cfd5d5'); x.fillStyle = gr; x.fillRect(0, 0, 4, 256);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace;
  const dome = new THREE.Mesh(new THREE.SphereGeometry(150, 32, 20), new THREE.MeshBasicMaterial({ map: t, side: THREE.BackSide, fog: false, toneMapped: false })); dome.rotation.x = Math.PI / 2; scene.add(dome); window.dome = dome;
}
const sun = new THREE.DirectionalLight(0xfff1dc, 3.4); sun.castShadow = true; sun.shadow.mapSize.set(3072, 3072); sun.shadow.bias = -.0004; sun.shadow.normalBias = .012; sun.shadow.radius = 3;
scene.add(sun, sun.target);
function aimSun(p, size) { const c = sun.shadow.camera; c.left = c.bottom = -size; c.right = c.top = size; c.near = 1; c.far = 60; c.updateProjectionMatrix(); sun.target.position.copy(p); sun.position.copy(p).addScaledVector(sunDir, 30); }

// ---------------------------------------------------------------- procedural materials, textured in world metres
let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
function tex(size, metres, paint) {
  const c = document.createElement('canvas'); c.width = c.height = size; const x = c.getContext('2d'); paint(x, size);
  const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(1 / metres, 1 / metres); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
}
const grain = (x, n, base, amp, k = 26000) => { x.fillStyle = base; x.fillRect(0, 0, n, n); for (let i = 0; i < k; i++) { const v = (rnd() - .5) * amp; x.fillStyle = v > 0 ? `rgba(255,255,255,${v})` : `rgba(0,0,0,${-v})`; const s = 1 + rnd() * 2.2; x.fillRect(rnd() * n, rnd() * n, s, s); } };
const slabs = (nx, ny, base, joint, amp) => (x, n) => { grain(x, n, base, .1); for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) { const v = (rnd() - .5) * amp; x.fillStyle = v > 0 ? `rgba(255,250,240,${v})` : `rgba(0,0,0,${-v})`; x.fillRect(i * n / nx, j * n / ny, n / nx, n / ny); } x.fillStyle = joint; for (let i = 0; i < nx; i++) x.fillRect(i * n / nx, 0, 3, n); for (let j = 0; j < ny; j++) x.fillRect(0, j * n / ny, n, 3); };
const std = (o) => new THREE.MeshStandardMaterial(o);
const MAT = {
  asphalt: std({ map: tex(1024, 4, (x, n) => grain(x, n, '#5c5f62', .34, 60000)), roughness: .95 }),
  paving: std({ map: tex(1024, 2.4, slabs(4, 4, '#a9a59c', 'rgba(60,56,50,.55)', .13)), roughness: .9 }),
  paving2: std({ map: tex(1024, 2.4, slabs(3, 6, '#bdb3a2', 'rgba(70,62,52,.5)', .15)), roughness: .88 }),
  granite: std({ map: tex(512, 1, (x, n) => grain(x, n, '#97999a', .42)), roughness: .75 }),
  concrete: std({ map: tex(512, 2, (x, n) => grain(x, n, '#b4b3ae', .14)), roughness: .9 }),
  facade: std({ map: tex(1024, 3, (x, n) => { grain(x, n, '#d9d3c7', .08); x.fillStyle = 'rgba(80,70,60,.28)'; for (let i = 0; i < 6; i++) x.fillRect(0, i * n / 6, n, 2); }), roughness: .95 }),
  window: new THREE.MeshPhysicalMaterial({ color: 0x20303c, roughness: .06, metalness: .2, envMapIntensity: 2 }),
  steel_dark: std({ color: 0x2b2f33, roughness: .5, metalness: .7 }), corten: std({ map: tex(512, 1, (x, n) => grain(x, n, '#7a4a30', .3)), roughness: .85 }),
  wood: std({ map: tex(512, 1, (x, n) => { grain(x, n, '#b28452', .08); for (let i = 0; i < 40; i++) { x.fillStyle = `rgba(70,40,15,${.05 + .1 * rnd()})`; x.fillRect(0, rnd() * n, n, 1 + 4 * rnd()); } for (let i = 0; i < 6; i++) { x.fillStyle = 'rgba(40,25,10,.6)'; x.fillRect(0, i * n / 6, n, 3); } }), roughness: .6 }),
  bark: std({ color: 0x5a4636, roughness: 1 }), leaf: std({ map: tex(512, .8, (x, n) => { x.fillStyle = '#4b7038'; x.fillRect(0, 0, n, n); for (let i = 0; i < 5000; i++) { x.fillStyle = ['#3c5f2c', '#5f8a45', '#6d9850', '#2f4d24'][i % 4]; x.beginPath(); x.ellipse(rnd() * n, rnd() * n, 9, 4, rnd() * 6, 0, 7); x.fill(); } }), roughness: 1 }),
  orange: std({ color: 0xe8590c, roughness: .55 }), rubber: std({ color: 0x141416, roughness: .95 }), carpaint: new THREE.MeshPhysicalMaterial({ color: 0x35607e, roughness: .35, metalness: .4, clearcoat: 1, clearcoatRoughness: .08 }),
  studio: std({ color: 0xc9cdd0, roughness: .8 }),
};
function worldUV(geo, pos) {            // planar projection along the dominant normal, in metres
  const g = geo.toNonIndexed(), p = g.attributes.position, n = g.attributes.normal, uv = new Float32Array(p.count * 2);
  for (let i = 0; i < p.count; i++) { const a = [Math.abs(n.getX(i)), Math.abs(n.getY(i)), Math.abs(n.getZ(i))], x = p.getX(i) + pos[0], y = p.getY(i) + pos[1], z = p.getZ(i) + pos[2];
    const [u, v] = a[2] >= a[0] && a[2] >= a[1] ? [x, y] : a[0] > a[1] ? [y, z] : [x, z]; uv[2 * i] = u; uv[2 * i + 1] = v; }
  g.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); return g;
}
function solid(g) {
  let geo; const s = g.size;
  if (g.type === 'box') geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]); else if (g.type === 'cylinder') { geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 40); geo.rotateX(Math.PI / 2); } else if (g.type === 'capsule') { geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 6, 20); geo.rotateX(Math.PI / 2); } else geo = new THREE.IcosahedronGeometry(s[0], 4);
  if (g.mat === 'leaf') { const p = geo.attributes.position; for (let i = 0; i < p.count; i++) { const v = new THREE.Vector3().fromBufferAttribute(p, i), k = 1 + .13 * Math.sin(v.x * 23 + v.y * 17) * Math.sin(v.z * 21 + v.x * 9); p.setXYZ(i, v.x * k, v.y * k, v.z * k); } geo.computeVertexNormals(); }
  const m = new THREE.Mesh(worldUV(geo, g.pos), MAT[g.mat] || MAT.concrete); m.position.set(...g.pos);
  if (g.quat) m.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]); else m.quaternion.setFromEuler(new THREE.Euler(0, g.pitch || 0, g.yaw || 0, 'ZYX')); m.castShadow = m.receiveShadow = true; m.name = g.name; return m;
}

// ---------------------------------------------------------------- robot
const robot = { bodies: {}, nodes: [], meta: null };
async function loadRobot() {
  let meta, glb;
  try { meta = await (await fetch('../../out/robot.json')).json(); glb = await new GLTFLoader().loadAsync('../../out/robot.glb'); } catch (e) { console.log('no CAD model yet: primitives'); return primitives(); }
  robot.meta = meta; const items = []; glb.scene.traverse(o => { if (o.isMesh) items.push(o); });
  const glass = new THREE.MeshPhysicalMaterial({ color: 0xdfeaf2, transparent: true, opacity: .16, roughness: .03, metalness: 0, envMapIntensity: 2.6, side: THREE.DoubleSide, depthWrite: false, clearcoat: 1 });
  for (const o of items) { const k = meta.nodes[o.name] ? o.name : (o.parent && meta.nodes[o.parent.name] ? o.parent.name : null); if (!k) { console.log('unknown node', o.name); continue; }
    const m = meta.nodes[k], mesh = new THREE.Mesh(o.geometry, m.look === 'polycarb' ? glass : o.material); mesh.castShadow = m.look !== 'polycarb'; mesh.receiveShadow = true; mesh.name = k; mesh.userData = m;
    robot.nodes.push(mesh); }
}
function primitives() {
  const add = (geo, mat, body, c = [0, 0, 0]) => { const m = new THREE.Mesh(geo, mat); m.position.set(...c); m.castShadow = m.receiveShadow = true; m.userData = { body, centre: c, sub: 'x', kind: 'custom' }; robot.nodes.push(m); };
  for (const s of [1, -1]) { const g = new THREE.TorusGeometry(.248, .049, 24, 80); g.rotateX(Math.PI / 2); add(g, MAT.rubber, s > 0 ? 'wheelL' : 'wheelR', [0, s * .122, 0]); }
  const c = new THREE.CylinderGeometry(.22, .22, .13, 60); add(c, MAT.concrete, 'base'); const b = new THREE.BoxGeometry(.36, .09, .11); add(b, MAT.steel_dark, 'base', [0, 0, -.12]);
}
function mount(rec) {                     // hang every node on its kinematic body
  for (const k in robot.bodies) scene.remove(robot.bodies[k]); robot.bodies = {};
  for (const m of robot.nodes) { const b = m.userData.body, key = b === 'mast' ? 'mast' : b; let g = robot.bodies[key]; if (!g) { g = robot.bodies[key] = new THREE.Group(); scene.add(g); }
    const h = rec.home[b] || [0, 0, 0]; if (!m.userData.p0) m.userData.p0 = m.position.clone(); m.position.set(m.userData.p0.x - h[0], m.userData.p0.y - h[1], m.userData.p0.z - h[2]); m.userData.rest = m.position.clone(); g.add(m); }
}

// ---------------------------------------------------------------- people: simple walking figures
const skin = std({ color: 0xc08e6c, roughness: .8 }), cloth = [0x2f4858, 0x9c4a3c, 0xd6c9a8, 0x47614a, 0x5b5670, 0xb98b3e].map(c => std({ color: c, roughness: .95 })), jeans = [0x2b3242, 0x3b3a38, 0x57503f].map(c => std({ color: c, roughness: .95 }));
function person(i) {
  const g = new THREE.Group(), caps = (r, l, m, p, z) => { const a = new THREE.CapsuleGeometry(r, l, 6, 14); a.rotateX(Math.PI / 2); a.translate(0, 0, z); const o = new THREE.Mesh(a, m); o.position.set(...p); o.castShadow = true; g.add(o); return o; };
  const top = cloth[i % 6], leg = jeans[i % 3]; const t = caps(.145, .34, top, [0, 0, 1.17], 0); t.scale.set(.78, 1.12, 1); const h = new THREE.Mesh(new THREE.SphereGeometry(.105, 24, 18), skin); h.scale.set(1, .88, 1.18); h.position.z = 1.62; h.castShadow = true; g.add(h);
  const hair = new THREE.Mesh(new THREE.SphereGeometry(.112, 24, 14, 0, 7, 0, 1.75), std({ color: [0x2a1d14, 0x5b4025, 0x151515][i % 3], roughness: 1 })); hair.rotation.x = Math.PI / 2; hair.scale.set(1, 1.15, .9); hair.position.set(-.012, 0, 1.645); g.add(hair);
  const L = [], A = []; for (const s of [1, -1]) { const th = caps(.072, .32, leg, [0, s * .085, .88], -.2), sh = caps(.055, .32, leg, [0, 0, -.42], -.2); th.add(sh); const f = new THREE.Mesh(new THREE.BoxGeometry(.24, .085, .07), MAT.rubber); f.position.set(.05, 0, -.425); f.castShadow = true; sh.add(f); L.push([th, sh]); const ar = caps(.046, .5, top, [0, s * .21, 1.38], -.27); A.push(ar); }
  g.userData = { L, A, d: 0 }; return g;
}
function walk(g, x, y, z, yaw, dist, v) {
  g.position.set(x, y, z); g.rotation.z = yaw; const ph = dist * 2 * Math.PI / 1.42, k = Math.min(1, v / .8);
  g.userData.L.forEach(([th, sh], i) => { const a = ph + i * Math.PI; th.rotation.y = -.46 * k * Math.sin(a); sh.rotation.y = k * Math.max(0, .75 * Math.sin(a + 1.9) + .12); }); g.userData.A.forEach((a, i) => a.rotation.y = .42 * k * Math.sin(ph + i * Math.PI)); g.position.z += .018 * k * Math.cos(2 * ph);
}

// ---------------------------------------------------------------- recordings
const recs = {}; let live = null;
async function use(name) {
  if (live && live.name === name) return live;
  if (!recs[name]) { const d = await (await fetch(`../rec/${name}.json`)).json(); d.name = name; recs[name] = d; d.world = new THREE.Group(); d.loose = {}; for (const g of d.geoms) { const m = solid(g); if (!g.dyn || !(d.dyn || {})[g.body]) { d.world.add(m); continue; }        // movable thing: hangs on its recorded body
      let b = d.loose[g.body]; if (!b) { b = d.loose[g.body] = new THREE.Group(); b.position.set(...g.body_pos); b.quaternion.set(g.body_quat[1], g.body_quat[2], g.body_quat[3], g.body_quat[0]); d.world.add(b); b.updateMatrixWorld(); } b.attach(m); }
    const fl = new THREE.Mesh(worldUV(new THREE.PlaneGeometry(160, 160), [0, 0, 0]), MAT[d.info.floor || 'asphalt']); fl.receiveShadow = true; d.world.add(fl);
    d.crowd = (d.people[0] || []).map((_, i) => person(i)); d.crowd.forEach(p => d.world.add(p)); d.walked = d.crowd.map((_, i) => { let s = 0; return d.people.map((P, k) => s += k ? Math.hypot(P[i][0] - d.people[k - 1][i][0], P[i][1] - d.people[k - 1][i][1]) : 0); }); }
  if (live) scene.remove(live.world); live = recs[name]; scene.add(live.world); mount(live); return live;
}
const A = new THREE.Vector3(), B = new THREE.Vector3(), qa = new THREE.Quaternion(), qb = new THREE.Quaternion();
function bodyAt(rec, b, f, pos, quat) { const n = rec.t.length, i = Math.min(n - 1, Math.max(0, Math.floor(f))), j = Math.min(n - 1, i + 1), u = Math.min(1, Math.max(0, f - i)), L = rec.bodies[b];
  A.fromArray(L, 7 * i); B.fromArray(L, 7 * j); pos.lerpVectors(A, B, u); qa.set(L[7 * i + 4], L[7 * i + 5], L[7 * i + 6], L[7 * i + 3]); qb.set(L[7 * j + 4], L[7 * j + 5], L[7 * j + 6], L[7 * j + 3]); quat.slerpQuaternions(qa, qb, u);
  if (rec.shift) { const [x, y, z, a] = rec.shift; pos.sub(A.set(x, y, z)); qa.setFromAxisAngle(B.set(0, 0, 1), -a); pos.applyQuaternion(qa); quat.premultiply(qa); } return pos; }
const near = (rec, a, f) => a[Math.min(a.length - 1, Math.max(0, Math.round(f)))];
const latest = (L, f) => { let v = null; for (const [k, x] of L) { if (k <= f) v = x; else break; } return v; };
function play(rec, f, o) {
  rec.shift = o.shift; rec.crowd.forEach(p => p.visible = !o.shift);                             // studio: the robot as recorded, moved to the origin
  for (const b in robot.bodies) { const g = robot.bodies[b]; if (b === 'mast') { bodyAt(rec, 'base', f, g.position, g.quaternion); g.position.add(new THREE.Vector3(0, 0, near(rec, rec.mast, f)).applyQuaternion(g.quaternion)); } else if (rec.bodies[b]) bodyAt(rec, b, f, g.position, g.quaternion); }
  for (const b in rec.loose) { const L = rec.dyn[b], g = rec.loose[b], k = 7 * Math.min(L.length / 7 - 1, Math.max(0, Math.round(f))); g.position.set(L[k], L[k + 1], L[k + 2]); g.quaternion.set(L[k + 4], L[k + 5], L[k + 6], L[k + 3]); }
  const n = rec.people.length, i = Math.min(n - 1, Math.max(0, Math.floor(f))), j = Math.min(n - 1, i + 1), u = f - i;
  rec.crowd.forEach((p, k) => { const a = rec.people[i][k], b = rec.people[j][k]; walk(p, a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, a[3], rec.walked[k][i], a[4]); });
  const X = o.explode || 0; for (const m of robot.nodes) { const c = m.userData.centre, d = m.userData; m.position.copy(d.rest); if (X && d.centre) { const w = d.body.startsWith('wheel'), a = d.body.startsWith('arm') || d.body.startsWith('tip'); m.position.y += X * (w ? c[1] * 3.4 + Math.sign(c[1]) * .22 : a ? c[1] * 2.0 : c[1] * 2.4); if (!w && !a) { m.position.x += X * c[0] * .9; m.position.z += X * c[2] * 1.5; } if (a) { m.position.z += X * .42; m.position.x += X * Math.sign(c[0] || 1) * .1; } } }
}
// ---------------------------------------------------------------- what the robot sees and plans
const see = new THREE.Group(); scene.add(see); let seeKey = {};
function overlay(rec, f, o) {
  const want = Object.fromEntries((o.see || []).map(k => [k, true])); const set = (k, val, make) => { const old = seeKey[k]; if (old && old.val === val) return; if (old && old.obj) { see.remove(old.obj); old.obj.geometry.dispose(); } const obj = val ? make(val) : null; if (obj) see.add(obj); seeKey[k] = { val, obj }; };
  set('path', want.path ? latest(rec.path, f) : null, P => { if (P.length < 2) return null; const c = new THREE.CatmullRomCurve3(P.map(p => new THREE.Vector3(p[0], p[1], (p[2] || 0) + .035)), false, 'centripetal'), n = Math.min(300, P.length * 4), v = [], ix = []; for (let i = 0; i <= n; i++) { const p = c.getPoint(i / n), t = c.getTangent(i / n), s = new THREE.Vector3(-t.y, t.x, 0).normalize().multiplyScalar(.035); v.push(p.x + s.x, p.y + s.y, p.z, p.x - s.x, p.y - s.y, p.z); if (i < n) ix.push(2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2); } const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); g.setIndex(ix); return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0xff6a13, transparent: true, opacity: .92, side: THREE.DoubleSide, depthWrite: false })); });
  set('points', want.points ? latest(rec.points, f) : null, P => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(P.flat(), 3)); return new THREE.Points(g, new THREE.PointsMaterial({ color: 0x19c3ff, size: .035, sizeAttenuation: true, transparent: true, opacity: .9 })); });
  set('grid', want.grid ? latest(rec.grid, f) : null, G => { const [nx, ny] = G.n, v = [], col = [], ix = [], id = {}, c = new THREE.Color(); let k = 0; const z0 = G.z.filter(z => z !== null).sort((a, b) => a - b), lo = z0[Math.floor(z0.length * .02)] || 0; for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) { const z = G.z[i * ny + j]; if (z === null) continue; id[i * ny + j] = k++; v.push(G.x0 + i * G.d, G.y0 + j * G.d, z + .02); c.setHSL(.56 - .5 * Math.min(1, Math.max(0, (z - lo) / 1.2)), .85, .52); col.push(c.r, c.g, c.b); }
    for (let i = 0; i < nx - 1; i++) for (let j = 0; j < ny - 1; j++) { const a = id[i * ny + j], b = id[(i + 1) * ny + j], d = id[i * ny + j + 1], e = id[(i + 1) * ny + j + 1]; if ([a, b, d, e].every(t => t !== undefined)) ix.push(a, b, d, b, e, d); } const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3)); g.setIndex(ix); return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, wireframe: true, transparent: true, opacity: .5, depthWrite: false })); });
  set('goal', want.goal ? latest(rec.goal, f) : null, P => { const g = new THREE.RingGeometry(.3, .38, 48); g.translate(P[0], P[1], (P[2] || 0) + .04); return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0xff6a13, side: THREE.DoubleSide })); });
}
// ---------------------------------------------------------------- camera: the baked path of filmspec.camera(): pos, right, up, back, lens (mm), focus
const mix = (a, b, u) => a + (b - a) * u, ease = u => u * u * (3 - 2 * u);
const val = (x, u) => { if (typeof x !== 'object') return x; const K = x.k; if (u <= K[0][0]) return K[0][1]; for (let i = 1; i < K.length; i++) if (u <= K[i][0]) return mix(K[i - 1][1], K[i][1], ease((u - K[i - 1][0]) / (K[i][0] - K[i - 1][0]))); return K[K.length - 1][1]; };
const M4 = new THREE.Matrix4();
function aim(rec, f, s, k) {
  const c = s.cams[Math.min(s.cams.length - 1, Math.max(0, k))], v = i => new THREE.Vector3(c[i], c[i + 1], c[i + 2]);
  cam.position.copy(v(0)); cam.quaternion.setFromRotationMatrix(M4.makeBasis(v(3), v(6), v(9))); cam.fov = 2 * Math.atan(18 / c[12] * H / W) * 180 / Math.PI; cam.updateProjectionMatrix(); cam.updateMatrixWorld(); aimSun(bodyAt(rec, 'base', f, new THREE.Vector3(), new THREE.Quaternion()), 9);
}
// ---------------------------------------------------------------- frames
const FPS = film.fps; let T0 = 0; for (const s of film.shots) { s.first = s.start; s.start = T0 / FPS; T0 += s.n; }
window.total = T0; window.recordings = [...new Set(film.shots.map(s => s.rec))];
const html = (id, h) => { const e = $(id); if (e._h !== h) { e.innerHTML = h || ''; e._h = h; } e.style.display = h ? '' : 'none'; };
const tele = (r, i, q) => ({ speed: () => Math.abs(r.v[i]), pitch: () => r.pitch[i], mast: () => 1000 * r.mast[i], yaw: () => r.w[i], time: () => r.t[i], height: () => r.bodies.base[7 * i + 2], torque: () => Math.max(...r.tau[i].map(Math.abs)) }[q.v] || (() => 0))().toFixed(q.digits === undefined ? 1 : q.digits);
window.frame = async i => {
  const t = i / FPS; let s = film.shots[0]; for (const x of film.shots) if (t >= x.start - 1e-9) s = x; const tl = t - s.start, u = Math.min(1, tl / s.dur), rec = await use(s.rec);
  const f = Math.min(rec.t.length - 1, ((s.from || 0) + tl * (s.speed === undefined ? 1 : s.speed)) * rec.hz), o = { explode: s.explode ? val(s.explode, u) : 0, see: s.overlays };
  play(rec, f, o); overlay(rec, f, o); aim(rec, f, s, i - s.first);
  const fade = Math.min(1, tl / .35, (s.dur - tl) / .35 + .001), k = s.hold ? 1 : fade; html('cap', s.title ? `<b>${s.title}</b>${s.text ? `<span>${s.text}</span>` : ''}` : ''); $('cap').style.opacity = k; $('shade').style.display = s.title || s.telemetry ? '' : 'none';
  html('tele', (s.telemetry || []).map(q => `<span style="display:inline-block;margin-left:54px">${tele(rec, Math.round(f), q)} <small style="display:inline;font-size:26px">${q.unit}</small><small>${q.label}</small></span>`).join('')); const say = s.say ? latest(rec.say, f) : null; html('say', say || ''); html('card', s.card ? `<h1>${s.card.title}</h1><p>${s.card.text || ''}</p>${s.card.rows ? '<table>' + s.card.rows.map(r => '<tr>' + r.map(c => `<td>${c}</td>`).join('') + '</tr>').join('') + '</table>' : ''}` : ''); $('card').style.opacity = Math.min(1, tl / .5, (s.dur - tl) / .5 + .001);
  let L = '', G = ''; if (s.tags) for (const g of s.tags) { const m = robot.nodes.find(m => m.name === g.node); if (!m) { if (!i) console.log('no node', g.node); continue; } const v = new THREE.Vector3(...(m.userData.centre)).sub(new THREE.Vector3(...(rec.home[m.userData.body] || [0, 0, 0]))).add(m.position).sub(m.userData.rest); m.parent.updateMatrixWorld(); v.applyMatrix4(m.parent.matrixWorld).project(cam); const x = (v.x + 1) * 960, y = (1 - v.y) * 540; L += `<path d="M${x} ${y}L${g.at[0]} ${g.at[1]}" stroke="#fff" stroke-width="2" fill="none"/><circle cx="${x}" cy="${y}" r="5" fill="#ff6a13"/>`; G += `<div class="tag" style="left:${g.at[0] + (g.left ? 0 : 12)}px;top:${g.at[1] - 17}px;${g.left ? 'transform:translateX(calc(-100% - 12px));text-align:right' : ''}">${g.text}<i>${g.sub || ''}</i></div>`; }
  html('lines', L); html('tags', G); const op = Math.min(1, Math.max(0, (u - .3) / .12)); $('lines').style.opacity = $('tags').style.opacity = op;
  R.render(scene, cam); return R.info.render.triangles;
};
await document.fonts.load('600 40px P'); await document.fonts.load('400 24px P'); await document.fonts.load('300 24px P'); await document.fonts.load('500 24px P');
await loadRobot(); window.ready = true;
