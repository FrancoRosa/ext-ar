// Connects to the backend, draws the video, and renders a Three.js scene on top of it with a
// virtual camera that uses the real camera's intrinsics and the orientation sent with each frame.
// The camera stays at the origin: the GNSS alignment moves the survey points around it.

import * as THREE from 'three';
import GUI from 'lil-gui';
import { applyIntrinsics, fovDegrees } from './camera.js';
import { VideoBackground } from './background.js';
import { createScene } from './scene.js';
import { GeoPoints, band } from './geo.js';

const stage = document.getElementById('stage');
const hud = document.getElementById('hud');
const gDist = document.getElementById('g-dist');
const gAngle = document.getElementById('g-angle');
const FT = 0.3048;

const stats = { frames: 0, fps: 0, latency: 0, dropped: 0, lastSeq: -1, tracking: '-', imuDt: 0 };
let intrinsics = null;

const renderer = new THREE.WebGLRenderer({ canvas: document.getElementById('gl'), alpha: true, antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setClearColor(0x000000, 0);

const camera = new THREE.PerspectiveCamera(50, 16 / 9, 0.01, 100);
const world = createScene(camera);

// Content in the backend's world frame (survey points): turned with the recenter transform.
const root = new THREE.Group();
world.scene.add(root);
const geo = new GeoPoints(root);
let gnss = null, gnssAt = 0;  // last GNSS message and when it arrived
let ws = null;
let session = null;  // server session id; a new one means the server restarted
let notice = '', noticeUntil = 0;

function showNotice(text, seconds = 6) {
  notice = text;
  noticeUntil = performance.now() + seconds * 1000;
}

// `session` (camera message) changes whenever the backend's IMU world does (camera restarted)
function onCamera(msg) {
  if (session !== null && msg.session !== session) {
    // New IMU world (arbitrary heading): the old alignment no longer applies.
    geo.update(null);
    havePose = false;  // recenter on the first new pose
    showNotice('tracking restarted: re-aligning with the GNSS');
  }
  session = msg.session;
}

// --- pose: the backend's world has an arbitrary heading. "Recenter" turns the world so the
// camera faces -Z right now.
const rawQuat = new THREE.Quaternion();
const yawOffset = new THREE.Quaternion();
let havePose = false;

function recenter() {
  const yaw = new THREE.Euler().setFromQuaternion(rawQuat, 'YXZ').y;
  yawOffset.setFromAxisAngle(new THREE.Vector3(0, 1, 0), -yaw);
  applyPose();
}

function applyPose() {
  camera.quaternion.multiplyQuaternions(yawOffset, rawQuat);
  root.quaternion.copy(yawOffset);
}

// The test grid and the survey cubes stand `camera height` below the camera.
function applyFloor() {
  world.applyHeight();
  geo.setGround(-p.height);
}

// Apply the pose that belongs to the frame being drawn, so video and 3D stay in sync.
const background = new VideoBackground(document.getElementById('video'), (header) => {
  stats.frames++;
  stats.latency = Date.now() - header.wall * 1000;
  if (stats.lastSeq >= 0 && header.seq > stats.lastSeq + 1) stats.dropped += header.seq - stats.lastSeq - 1;
  stats.lastSeq = header.seq;
  stats.tracking = header.tracking ?? '-';
  stats.imuDt = header.imu_dt ?? 0;
  if (header.pose && header.tracking !== 'lost') {
    rawQuat.fromArray(header.pose.q);
    if (!havePose) {
      havePose = true;
      recenter();
    }
    applyPose();
  }
});

// --- layout: keep the stage at the video's aspect ratio, as large as fits the window ---
function layout() {
  const aspect = intrinsics ? intrinsics.width / intrinsics.height : 16 / 9;
  const w = Math.min(window.innerWidth, window.innerHeight * aspect);
  const h = w / aspect;
  stage.style.width = `${w}px`;
  stage.style.height = `${h}px`;
  renderer.setSize(w, h, false);
}
window.addEventListener('resize', layout);
layout();

// --- debug GUI ---
const p = world.params;
const gui = new GUI({ title: 'settings', container: document.getElementById('gui') });
gui.add(p, 'mode', ['world', 'calibration']).name('view').onChange(world.applyMode);
gui.add({ recenter }, 'recenter').name('recenter (R)');
gui.add(p, 'showTest').name('test objects').onChange(world.applyMode);

// Calibration (saved by the backend, shared with every client): camera height, camera position
// relative to the main antenna, heading offset. See /api/calibration/diagram.svg.
const c = { height: p.height, x: 0, y: 0, z: 0, headingOffset: 0 };
const sendCalibration = () => ws?.send(JSON.stringify({
  type: 'calibration', camera_height: c.height, camera_offset: { x: c.x, y: c.y, z: c.z }, heading_offset: c.headingOffset,
}));
const calib = gui.addFolder('calibration');
const calibCtrls = [
  calib.add(c, 'height', 0, 3, 0.01).name('H camera height (m)')
    .onChange((v) => { p.height = v; applyFloor(); }).onFinishChange(sendCalibration),
  calib.add(c, 'x', -2, 2, 0.005).name('X camera right of antenna (m)').onFinishChange(sendCalibration),
  calib.add(c, 'y', -2, 2, 0.005).name('Y camera ahead of antenna (m)').onFinishChange(sendCalibration),
  calib.add(c, 'z', -2, 2, 0.005).name('Z camera above antenna (m)').onFinishChange(sendCalibration),
  calib.add(c, 'headingOffset', -180, 180, 0.1).name('θ heading offset (°)').onFinishChange(sendCalibration),
];
calib.add({ diagram: () => window.open('/api/calibration/diagram.svg', '_blank') }, 'diagram').name('show diagram');

function onCalibration(msg) {
  Object.assign(c, { height: msg.camera_height, ...msg.camera_offset, headingOffset: msg.heading_offset });
  calibCtrls.forEach((ctrl) => ctrl.updateDisplay());
  p.height = c.height;
  applyFloor();
}

// GNSS: survey points as cubes.
const g = { show: true };
const geoFolder = gui.addFolder('survey points (GNSS)');
geoFolder.add(g, 'show').name('show cubes').onChange((v) => { geo.cubes.visible = v; });
geoFolder.add(geo.line, 'visible').name('show guide line');
geoFolder.add({ reset: () => ws?.send(JSON.stringify({ type: 'geo_config', reset: true })) }, 'reset').name('reset alignment');

const cal = gui.addFolder('calibration board').close();
cal.add(p, 'distance', 0.1, 3, 0.005).name('distance (m)').onChange(world.placeBoard);
cal.add(p, 'offsetX', -1, 1, 0.005).name('offset x (m)').onChange(world.placeBoard);
cal.add(p, 'offsetY', -1, 1, 0.005).name('offset y (m)').onChange(world.placeBoard);
cal.add(p, 'cols', 2, 20, 1).onChange(world.rebuildBoard);
cal.add(p, 'rows', 2, 20, 1).onChange(world.rebuildBoard);
cal.add(p, 'square', 0.005, 0.2, 0.001).name('square (m)').onChange(world.rebuildBoard);
cal.add(p, 'opacity', 0, 1, 0.05).onChange(world.rebuildBoard);
cal.add(p, 'showCube').name('cube');
window.addEventListener('keydown', (e) => { if (e.key === 'r' || e.key === 'R') recenter(); });
applyFloor();

// --- network ---
function connect() {
  ws = new WebSocket(`ws://${location.host}/ar`);
  ws.binaryType = 'arraybuffer';
  ws.onmessage = (ev) => {
    if (typeof ev.data === 'string') {
      const msg = JSON.parse(ev.data);
      if (msg.type === 'camera') onCamera(msg);
      if (msg.type === 'calibration') onCalibration(msg);
      if (msg.type === 'layers') {
        geo.setPoints(msg.points.map((p) => ({ ...p, id: p.label ?? p.id })));
        geo.setLine(msg.lines[0]?.points ?? []);  // this page guides along the first line only
      }
      if (msg.type === 'gnss') {
        gnss = msg;
        gnssAt = performance.now();
        geo.update(msg.align);
      }
      if (msg.type === 'intrinsics') {
        intrinsics = msg;
        applyIntrinsics(camera, intrinsics);
        layout();
      }
      return;
    }
    const buf = ev.data;
    const len = new DataView(buf).getUint32(0);
    const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, len)));
    background.push(header, new Blob([new Uint8Array(buf, 4 + len)], { type: 'image/jpeg' }));
  };
  ws.onclose = () => {
    hud.textContent = 'disconnected, retrying…';
    showGuide(gDist, 'idle', 'disconnected', 'retrying…');
    showGuide(gAngle, 'idle', '–');
    setTimeout(connect, 1000);
  };
}
connect();

// --- render loop ---
const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  world.update(clock.getDelta());
  updateGuidance();
  if (intrinsics) renderer.render(world.scene, camera);
});

// --- guidance: distance from the centre of the view to the guide line, and heading error ---
function showGuide(el, cls, text, sub = '') {
  const html = sub ? `${text}<small>${sub}</small>` : text;
  if (el.className !== cls) el.className = cls;
  if (el.innerHTML !== html) el.innerHTML = html;
}

function updateGuidance() {
  if (ws?.readyState !== WebSocket.OPEN) return;
  if (!geo.linePts.length) {
    showGuide(gDist, 'idle', 'no guide line', 'send layers (PUT /api/layers) or --lines');
    showGuide(gAngle, 'idle', '–');
    return;
  }
  const gd = geo.guide(camera);
  if (!gd) {
    const why = !gnss || performance.now() - gnssAt > 5000 ? 'no data from the receiver'
      : gnss.pos_ok ? 'waiting for the dual-antenna heading' : 'waiting for a position fix';
    showGuide(gDist, 'idle', 'aligning…', why);
    showGuide(gAngle, 'idle', '–');
    return;
  }
  const ft = gd.dist / FT;
  const dBand = band(ft);
  const arrow = gd.side === 'left' ? '←' : '→';
  const where = gd.hit ? '' : 'aim the centre at the ground · from the camera';
  if (dBand === 'green') showGuide(gDist, 'green', `on the line · ${ft.toFixed(1)} ft`, where);
  else showGuide(gDist, dBand, `${arrow} ${ft.toFixed(1)} ft ${gd.side}`,
    where || (dBand === 'red' ? 'far from the line' : dBand === 'orange' ? 'off the line' : 'close'));

  const deg = Math.abs(gd.angle);
  const aBand = band(deg);
  geo.setLineColor(aBand);
  if (aBand === 'green') showGuide(gAngle, 'green', `aligned · ${deg.toFixed(1)}°`, `segment ${gd.segment + 1}`);
  else showGuide(gAngle, aBand, `${gd.angle > 0 ? '↶ turn left' : 'turn right ↷'} ${deg.toFixed(1)}°`, `segment ${gd.segment + 1}`);
}

setInterval(() => {
  stats.fps = stats.frames;
  stats.frames = 0;
  const k = intrinsics;
  const fov = k && fovDegrees(k);
  const e = new THREE.Euler().setFromQuaternion(camera.quaternion, 'YXZ');
  const deg = THREE.MathUtils.radToDeg;
  hud.textContent =
    (performance.now() < noticeUntil ? `⚠ ${notice}\n` : '') +
    `fps      ${stats.fps}\n` +
    `latency  ${stats.latency.toFixed(0)} ms\n` +
    `dropped  ${stats.dropped}\n` +
    `tracking ${stats.tracking} (IMU Δt ${(stats.imuDt * 1000).toFixed(1)} ms)\n` +
    gnssHud() +
    `yaw/pitch/roll ${deg(e.y).toFixed(1)}° ${deg(e.x).toFixed(1)}° ${deg(e.z).toFixed(1)}°\n` +
    (k ? `K        fx=${k.fx.toFixed(1)} fy=${k.fy.toFixed(1)} cx=${k.cx.toFixed(1)} cy=${k.cy.toFixed(1)}\n` +
         `FOV      ${fov.h.toFixed(1)}° x ${fov.v.toFixed(1)}°` : '');
}, 1000);

function gnssHud() {
  if (!gnss || performance.now() - gnssAt > 5000) return 'gnss     no data from the receiver bridge\n';
  let s = `gnss     ${gnss.fix}`;
  if (gnss.pos_ok) {
    s += ` · ${gnss.lat.toFixed(8)}, ${gnss.lon.toFixed(8)} h ${gnss.height.toFixed(2)} m`;
    if (gnss.hAcc != null) s += ` ±${Number(gnss.hAcc).toFixed(3)}`;
  }
  if (gnss.att_ok) s += ` · hdg ${gnss.heading.toFixed(1)}° pitch ${gnss.pitch.toFixed(1)}°`;
  s += ` · ${(gnss.latency * 1000).toFixed(0)} ms late\n`;
  const a = gnss.align;
  s += a
    ? `geo      aligned · yaw ${THREE.MathUtils.radToDeg(a.yaw).toFixed(1)}°\n`
    : `geo      ${gnss.pos_ok ? 'aligning: waiting for the dual-antenna heading' : 'waiting for a position fix'}\n`;
  return s;
}
