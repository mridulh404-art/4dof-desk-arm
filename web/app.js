// 4 DOF arm control page: 3D view of the Fusion parts + control of the real arm through the ESP32.
// Same maths as the MATLAB files (arm_params, fk_4dof, ik_4dof, fusion_frames, pick_place_plan).
import * as THREE from 'three';
import { STLLoader } from 'three/addons/STLLoader.js';
import { OrbitControls } from 'three/addons/OrbitControls.js';

// ---------------------------------------------------------------- arm numbers (arm_params.m)
const P = {
  d1: 80, L2: 105, L3: 100, L4: 70,                 // mm (overwritten by fusion_model/layout.csv)
  qmin: [-90, 0, -165, -90], qmax: [90, 180, 15, 90],
  offset: [90, 0, 165, 90],                          // servo angle = q + offset
  speed: [70, 60, 70, 120],                          // deg/s used to time the planned moves
  pinionR: 9, gripH0: 12.5, cube: 25, gapMin: 10, gapMax: 40,
};
const NAMES = ['Base', 'Shoulder', 'Elbow', 'Wrist'];
const HOME = [0, 90, -90, 0];
const A = [160, 70, 12.5], B = [80, -160, 12.5];    // pick_place_plan.m

// ---------------------------------------------------------------- state
let q = HOME.slice(), gap = 40;                      // joint angles (deg), finger gap (mm)
let motion = null;                                   // running planned move
let queue = [];                                      // planned program steps
let cube = { M: new THREE.Matrix4(), held: false, rel: new THREE.Matrix4() };
const trims = JSON.parse(localStorage.getItem('arm_trims') || '[0,0,0,0,0]');
let gripDir = localStorage.getItem('arm_gripdir') === '1' ? -1 : 1;

// ---------------------------------------------------------------- kinematics
const D2R = Math.PI / 180;
const Tr = (x, y, z) => new THREE.Matrix4().makeTranslation(x, y, z);
const Rz = d => new THREE.Matrix4().makeRotationZ(d * D2R);
const Ry = d => new THREE.Matrix4().makeRotationY(d * D2R);
const Rx = d => new THREE.Matrix4().makeRotationX(d * D2R);
const mul = (...ms) => ms.reduce((a, b) => a.clone().multiply(b));

function frames(q, gap) {                            // fusion_frames.m
  const d = gap / 2 - P.gripH0;
  const F = {};
  F.Base = new THREE.Matrix4();
  F.Turntable = Rz(q[0]);
  F.UpperArm = mul(Rz(q[0]), Tr(0, 0, P.d1), Ry(-q[1]));
  F.Forearm = mul(F.UpperArm, Tr(P.L2, 0, 0), Ry(-q[2]));
  F.Hand = mul(F.Forearm, Tr(P.L3, 0, 0), Ry(-q[3]));
  F.GripperCover = F.Hand;
  F.Pinion = mul(F.Hand, Rx(-(d / P.pinionR) / D2R));
  F.RackLeft = mul(F.Hand, Tr(0, d, 0));
  F.RackRight = mul(F.Hand, Tr(0, -d, 0));
  F.Tool = mul(F.Hand, Tr(P.L4, 0, 0));
  return F;
}

function tipOf(q) {                                  // fk_4dof.m
  const r = x => x * D2R, c = Math.cos, s = Math.sin;
  const a2 = r(q[1]), a3 = r(q[1] + q[2]), a4 = r(q[1] + q[2] + q[3]);
  const rr = P.L2 * c(a2) + P.L3 * c(a3) + P.L4 * c(a4);
  const z = P.d1 + P.L2 * s(a2) + P.L3 * s(a3) + P.L4 * s(a4);
  return { x: rr * c(r(q[0])), y: rr * s(r(q[0])), z, pitch: q[1] + q[2] + q[3] };
}

function ik(x, y, z, pitch) {                        // ik_4dof.m (elbow up)
  const phi = pitch * D2R;
  const q1 = Math.atan2(y, x), r = Math.hypot(x, y);
  const rw = r - P.L4 * Math.cos(phi), zw = z - P.d1 - P.L4 * Math.sin(phi);
  let c3 = (rw * rw + zw * zw - P.L2 * P.L2 - P.L3 * P.L3) / (2 * P.L2 * P.L3);
  if (Math.abs(c3) > 1) return { ok: false, why: 'out of reach' };
  const q3 = -Math.acos(c3);
  const q2 = Math.atan2(zw, rw) - Math.atan2(P.L3 * Math.sin(q3), P.L2 + P.L3 * Math.cos(q3));
  let q4 = phi - q2 - q3;
  let out = [q1, q2, q3, q4].map(v => v / D2R);
  out[3] = ((out[3] + 180) % 360 + 360) % 360 - 180;
  for (let i = 0; i < 4; i++)
    if (out[i] < P.qmin[i] - 1e-6 || out[i] > P.qmax[i] + 1e-6)
      return { ok: false, why: `${NAMES[i].toLowerCase()} joint limit (${out[i].toFixed(0)}°)` };
  return { ok: true, q: out };
}

function servoAngles(q, gap) {
  const s = q.map((v, i) => v + P.offset[i] + trims[i]);
  const turn = ((gap / 2 - P.gripH0) / P.pinionR) / D2R;   // pinion turn for this opening
  s.push(90 + gripDir * turn + trims[4]);
  return s.map(v => Math.max(0, Math.min(180, v)));
}

// ---------------------------------------------------------------- 3D scene
const view = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf4f4f2);
const camera = new THREE.PerspectiveCamera(40, 1, 1, 5000);
camera.up.set(0, 0, 1);
camera.position.set(420, -380, 330);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(60, -20, 90); controls.update();
scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(300, -200, 600); scene.add(sun);
const table = new THREE.Mesh(new THREE.PlaneGeometry(700, 700), new THREE.MeshStandardMaterial({ color: 0xe6e3dc }));
table.position.set(80, -40, -0.2); scene.add(table);
const gridH = new THREE.GridHelper(700, 28, 0xcfcac0, 0xdcd8cf); gridH.rotation.x = Math.PI / 2; gridH.position.set(80, -40, 0); scene.add(gridH);
function marker(p, color) {
  const m = new THREE.Mesh(new THREE.RingGeometry(14, 18, 40), new THREE.MeshBasicMaterial({ color }));
  m.position.set(p[0], p[1], 0.3); scene.add(m);
}
marker(A, 0x2e8b57); marker(B, 0xc0392b);
const trailGeo = new THREE.BufferGeometry();
const trailPts = [];
scene.add(new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0x3b7dd8 })));

const parts = [];                                    // { name, frame, obj, kind }
async function loadModel() {
  const base = '../fusion_model/';
  const txt = async f => (await fetch(base + f)).text();
  const lay = (await txt('layout.csv')).trim().split(/\r?\n/).slice(1).map(l => l.split(','));
  const L = Object.fromEntries(lay.map(([k, v]) => [k, parseFloat(v)]));
  Object.assign(P, { d1: L.D1, L2: L.L2, L3: L.L3, L4: L.L4, pinionR: L.pinion_R, gripH0: L.grip_h0,
                     cube: L.cube, gapMin: 2 * L.grip_min, gapMax: 2 * L.grip_max });
  const rows = (await txt('parts.csv')).trim().split(/\r?\n/).slice(1).map(l => l.split(','));
  const loader = new STLLoader();
  await Promise.all(rows.map(async ([name, file, r, g, b, frame]) => {
    const geo = loader.parse(await (await fetch(base + file)).arrayBuffer());
    geo.computeVertexNormals();
    const kind = name.startsWith('Servo') ? 'servo' : name.startsWith('Horn') ? 'horn' : 'part';
    const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(r / 255, g / 255, b / 255),
      roughness: 0.55, metalness: 0.05, transparent: kind === 'servo', opacity: kind === 'servo' ? 0.9 : 1 });
    const obj = new THREE.Mesh(geo, mat);
    obj.matrixAutoUpdate = false;
    scene.add(obj);
    parts.push({ name, frame: frame.replace(/ /g, ''), obj, kind,
                 pos: geo.getAttribute('position') });
  }));
  document.getElementById('gripv').parentElement.querySelector('input').min = P.gapMin;
  document.getElementById('grip').max = P.gapMax;
  document.getElementById('loading').remove();
}

function cubeOnTable(p, yaw) { cube.M = mul(Tr(p[0], p[1], P.cube / 2), Rz(yaw)); cube.held = false; }

// lowest point of the moving parts (to keep them off the table)
const _v = new THREE.Vector3();
function lowestPoint(F) {
  let zmin = Infinity;
  for (const p of parts) {
    if (p.frame === 'Base' || p.frame === 'Turntable' || p.name === 'Test Cube') continue;
    const M = F[p.frame], a = p.pos;
    for (let i = 0; i < a.count; i += 3) {     // every 3rd vertex is plenty for a warning
      _v.fromBufferAttribute(a, i).applyMatrix4(M);
      if (_v.z < zmin) zmin = _v.z;
    }
  }
  return zmin;
}

let lastSafe = true;
function update() {
  const F = frames(q, gap);
  // cube: picked up when the fingers close on it, put down when they open
  const tool = F.Tool, toolPos = new THREE.Vector3().setFromMatrixPosition(tool);
  const cubePos = new THREE.Vector3().setFromMatrixPosition(cube.M);
  if (!cube.held && gap <= P.cube + 0.6 && toolPos.distanceTo(cubePos) < 6) {
    cube.held = true; cube.rel = tool.clone().invert().multiply(cube.M);
  } else if (cube.held && gap > P.cube + 1.5) {
    const M = tool.clone().multiply(cube.rel), p = new THREE.Vector3().setFromMatrixPosition(M);
    const xAxis = new THREE.Vector3().setFromMatrixColumn(M, 0);
    cubeOnTable([p.x, p.y], Math.atan2(xAxis.y, xAxis.x) / D2R);
  }
  if (cube.held) cube.M = tool.clone().multiply(cube.rel);
  for (const p of parts) p.obj.matrix.copy(p.name === 'Test Cube' ? cube.M : F[p.frame]);

  const t = tipOf(q);
  trailPts.push(new THREE.Vector3(t.x, t.y, t.z)); if (trailPts.length > 600) trailPts.shift();
  trailGeo.setFromPoints(trailPts);
  const zlow = lowestPoint(F);
  lastSafe = zlow > -0.5;
  const w = document.getElementById('warn');
  w.style.display = lastSafe ? 'none' : 'block';
  w.textContent = `The gripper would hit the table (${zlow.toFixed(0)} mm): not sent to the real arm`;

  const s = servoAngles(q, gap);
  document.getElementById('tip').innerHTML =
    `x ${t.x.toFixed(0)} &nbsp; y ${t.y.toFixed(0)} &nbsp; z ${t.z.toFixed(0)} mm &nbsp; pitch ${t.pitch.toFixed(0)}°<br>` +
    `<span class="small">servo commands: ${s.map(v => v.toFixed(0)).join(' / ')}</span>`;
  document.getElementById('hud').textContent =
    `${cube.held ? 'holding the cube' : 'cube on the table'}  ·  finger gap ${gap.toFixed(1)} mm`;
  syncSliders(s);
}

// ---------------------------------------------------------------- UI
const jointBox = document.getElementById('joints');
const sliders = [];
NAMES.forEach((n, i) => {
  const d = document.createElement('div'); d.className = 'joint';
  d.innerHTML = `<label>${n}</label><input type="range" min="${P.qmin[i]}" max="${P.qmax[i]}" step="0.5">` +
                `<span class="val"></span><span class="servo"></span>`;
  jointBox.appendChild(d);
  const el = d.querySelector('input');
  el.addEventListener('input', () => { stopProgram(); q[i] = parseFloat(el.value); update(); });
  sliders.push({ el, val: d.querySelector('.val'), servo: d.querySelector('.servo') });
});
const gripEl = document.getElementById('grip');
gripEl.addEventListener('input', () => { stopProgram(); gap = parseFloat(gripEl.value); update(); });

function syncSliders(s) {
  sliders.forEach((sl, i) => {
    if (document.activeElement !== sl.el) sl.el.value = q[i];
    sl.val.textContent = q[i].toFixed(0) + '°';
    sl.servo.textContent = `servo ${s[i].toFixed(0)}°`;
  });
  if (document.activeElement !== gripEl) gripEl.value = gap;
  document.getElementById('gripv').textContent = gap.toFixed(0) + ' mm';
  document.getElementById('grips').textContent = `servo ${s[4].toFixed(0)}°`;
}

// trims
const trimBox = document.getElementById('trims');
['Base', 'Shoulder', 'Elbow', 'Wrist', 'Gripper'].forEach((n, i) => {
  const d = document.createElement('div'); d.className = 'joint';
  d.innerHTML = `<label>${n}</label><input type="range" min="-20" max="20" step="1" value="${trims[i]}"><span class="val">${trims[i]}°</span>`;
  trimBox.appendChild(d);
  const el = d.querySelector('input');
  el.addEventListener('input', () => {
    trims[i] = parseInt(el.value); d.querySelector('.val').textContent = trims[i] + '°';
    localStorage.setItem('arm_trims', JSON.stringify(trims)); update();
  });
});
const gd = document.getElementById('gripdir'); gd.checked = gripDir < 0;
gd.addEventListener('change', () => { gripDir = gd.checked ? -1 : 1; localStorage.setItem('arm_gripdir', gd.checked ? '1' : '0'); update(); });

// ---------------------------------------------------------------- planned motion (quintic, like quinticpolytraj)
function moveTo(qT, gapT, minTime = 0.4) {
  return new Promise(res => {
    const q0 = q.slice(), g0 = gap;
    let T = minTime;
    for (let i = 0; i < 4; i++) T = Math.max(T, Math.abs(qT[i] - q0[i]) / P.speed[i] * 1.875);
    T = Math.max(T, Math.abs(gapT - g0) / 40);
    motion = { q0, g0, qT, gapT, T, t0: performance.now(), res };
  });
}
function stepMotion(now) {
  if (!motion) return;
  const m = motion, u = Math.min(1, (now - m.t0) / 1000 / m.T);
  const s = u * u * u * (10 - 15 * u + 6 * u * u);
  q = m.q0.map((v, i) => v + (m.qT[i] - v) * s);
  gap = m.g0 + (m.gapT - m.g0) * s;
  update();
  if (u >= 1) { motion = null; m.res(true); }
}
let programId = 0;
function stopProgram() { programId++; if (motion) { const r = motion.res; motion = null; r(false); } }
const wait = ms => new Promise(r => setTimeout(r, ms));
const say = (id, text, cls = '') => { const e = document.getElementById(id); e.textContent = text; e.className = 'msg ' + cls; };

async function runSteps(steps, label) {
  stopProgram(); const my = programId;
  for (const [txt, qT, g] of steps) {
    if (my !== programId) return;
    say('progmsg', `${label}: ${txt}`, 'warn');
    const done = await moveTo(qT, g);
    if (!done || my !== programId) return;
    await wait(120);
  }
  say('progmsg', `${label}: done`, 'ok');
}

function need(p, pitch) {
  const r = ik(p[0], p[1], p[2], pitch);
  if (!r.ok) throw new Error(`(${p.map(v => v.toFixed(0)).join(', ')}) ${r.why}`);
  return r.q;
}

document.getElementById('home').onclick = () => runSteps([['home', HOME, gap]], 'Home');
document.getElementById('open').onclick = () => runSteps([['open', q.slice(), P.gapMax]], 'Gripper');
document.getElementById('close').onclick = () => runSteps([['close', q.slice(), P.cube]], 'Gripper');
document.getElementById('cube').onclick = () => { cubeOnTable(A, Math.atan2(A[1], A[0]) / D2R); update(); };
document.getElementById('demo').onclick = () => {
  try {
    const up = 60, down = -90, up3 = p => [p[0], p[1], p[2] + up];
    if (cube.held || new THREE.Vector3().setFromMatrixPosition(cube.M).distanceTo(new THREE.Vector3(...A)) > 1)
      cubeOnTable(A, Math.atan2(A[1], A[0]) / D2R);
    const qa = need(A, down), qaUp = need(up3(A), down), qb = need(B, down), qbUp = need(up3(B), down);
    runSteps([['home', HOME, P.gapMax], ['above A', qaUp, P.gapMax], ['down to A', qa, P.gapMax],
              ['grip', qa, P.cube], ['lift', qaUp, P.cube], ['above B', qbUp, P.cube], ['down to B', qb, P.cube],
              ['release', qb, P.gapMax], ['leave', qbUp, P.gapMax], ['home', HOME, P.gapMax]], 'Pick & place');
  } catch (e) { say('progmsg', e.message, 'bad'); }
};
document.getElementById('go').onclick = () => {
  const v = ['tx', 'ty', 'tz', 'tp'].map(id => parseFloat(document.getElementById(id).value));
  const r = ik(...v);
  if (!r.ok) { say('ikmsg', `Can't reach that: ${r.why}`, 'bad'); return; }
  say('ikmsg', `Moving: base ${r.q[0].toFixed(0)}°, shoulder ${r.q[1].toFixed(0)}°, elbow ${r.q[2].toFixed(0)}°, wrist ${r.q[3].toFixed(0)}°`, 'ok');
  runSteps([['move', r.q, gap]], 'Move');
};

// ---------------------------------------------------------------- ESP32 link (HTTP)
const ipEl = document.getElementById('ip'), liveEl = document.getElementById('live');
ipEl.value = localStorage.getItem('arm_ip') || '';
let connected = false, inFlight = false, lastSent = '';
const url = p => `http://${ipEl.value.trim().replace(/^https?:\/\//, '').replace(/\/$/, '')}${p}`;
function setConn(state, text) {
  connected = state === 'on';
  document.getElementById('dot').className = 'dot' + (state === 'on' ? ' on' : state === 'err' ? ' err' : '');
  document.getElementById('conn').textContent = text;
}
async function call(path, ms = 1500) {
  const c = new AbortController(); const t = setTimeout(() => c.abort(), ms);
  try { const r = await fetch(url(path), { signal: c.signal, cache: 'no-store' }); return await r.json(); }
  finally { clearTimeout(t); }
}
document.getElementById('connect').onclick = async () => {
  localStorage.setItem('arm_ip', ipEl.value.trim());
  setConn('off', 'Connecting...');
  try {
    const s = await call('/state');
    setConn('on', `Connected to ${s.name || 'arm'}: servos ${s.attached ? 'on' : 'off (limp)'}`);
    say('netmsg', 'Tick "Move the real arm" to drive it. It moves smoothly to the picture.', 'ok');
  } catch (e) { setConn('err', 'No answer from that address'); say('netmsg', 'Check the IP (ESP32 serial monitor shows it) and that the laptop is on the same WiFi.', 'bad'); }
};
document.getElementById('estop').onclick = async () => {
  stopProgram(); liveEl.checked = false;
  try { await call('/stop'); say('netmsg', 'Stopped: servos are limp. Tick "Move the real arm" again to continue.', 'warn'); }
  catch (e) { say('netmsg', 'STOP not delivered: unplug the servo power!', 'bad'); }
};
liveEl.addEventListener('change', () => {
  if (liveEl.checked && !connected) { liveEl.checked = false; say('netmsg', 'Connect first.', 'bad'); }
  lastSent = '';
});
setInterval(async () => {                            // send the pose ~15 times a second
  if (!connected || !liveEl.checked || inFlight || !lastSafe) return;
  const a = servoAngles(q, gap).map(v => v.toFixed(1)).join(',');
  const v = document.getElementById('speed').value;
  if (a + v === lastSent) return;
  inFlight = true;
  try { await call(`/set?a=${a}&v=${v}`, 1000); lastSent = a + v; }
  catch (e) { setConn('err', 'Lost the arm: check WiFi / power'); liveEl.checked = false; }
  finally { inFlight = false; }
}, 66);

// ---------------------------------------------------------------- go
function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize); resize();
function loop() { controls.update(); renderer.render(scene, camera); requestAnimationFrame(loop); }
loadModel().then(() => {
  cubeOnTable(A, Math.atan2(A[1], A[0]) / D2R);
  update(); requestAnimationFrame(loop);
  setInterval(() => stepMotion(performance.now()), 16);   // own timer: keeps moving when the tab is in the background
}).catch(e => {
  document.getElementById('loading').textContent =
    'Could not load ../fusion_model. Start the page with  python web\\serve.py  (not by double-clicking the file).';
  console.error(e);
});

// open the page as .../web/#demo to start the pick & place demo straight away
if (location.hash === '#demo') setTimeout(() => document.getElementById('demo').click(), 1500);
