// Connects to the backend, draws the video, and renders a Three.js scene on top of it with a
// virtual camera that uses the real camera's intrinsics and the pose sent with each frame.

import * as THREE from 'three';
import GUI from 'lil-gui';
import { applyIntrinsics, fovDegrees } from './camera.js';
import { VideoBackground } from './background.js';
import { createScene } from './scene.js';

const stage = document.getElementById('stage');
const hud = document.getElementById('hud');

const stats = { frames: 0, fps: 0, latency: 0, dropped: 0, lastSeq: -1, tracking: '-', imuDt: 0 };
let intrinsics = null;

const renderer = new THREE.WebGLRenderer({ canvas: document.getElementById('gl'), alpha: true, antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setClearColor(0x000000, 0);

const camera = new THREE.PerspectiveCamera(50, 16 / 9, 0.01, 100);
const world = createScene(camera);

// --- pose: the backend's world has an arbitrary heading and its origin where tracking started.
// "Recenter" moves the world so the camera is at the origin, facing -Z, right now.
const rawQuat = new THREE.Quaternion();
const rawPos = new THREE.Vector3();
const yawOffset = new THREE.Quaternion();
const posOffset = new THREE.Vector3();
let havePose = false;

function recenter() {
  const yaw = new THREE.Euler().setFromQuaternion(rawQuat, 'YXZ').y;
  yawOffset.setFromAxisAngle(new THREE.Vector3(0, 1, 0), -yaw);
  posOffset.copy(rawPos);
  world.clearTrail();
  applyPose();
}

function applyPose() {
  camera.quaternion.multiplyQuaternions(yawOffset, rawQuat);
  camera.position.copy(rawPos).sub(posOffset).applyQuaternion(yawOffset);
  world.addTrail(camera.position);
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
    rawPos.fromArray(header.pose.p);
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
const gui = new GUI({ title: 'ext-ar' });
gui.add(p, 'mode', ['world', 'calibration']).onChange(world.applyMode);
gui.add({ recenter }, 'recenter').name('recenter (R)');
gui.add(p, 'height', 0, 3, 0.01).name('camera height (m)').onChange(world.applyHeight);
gui.add(p, 'showTrail').name('trajectory').onChange(world.applyMode);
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

// --- network ---
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onmessage = (ev) => {
    if (typeof ev.data === 'string') {
      const msg = JSON.parse(ev.data);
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
    setTimeout(connect, 1000);
  };
}
connect();

// --- render loop ---
const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  world.update(clock.getDelta());
  if (intrinsics) renderer.render(world.scene, camera);
});

setInterval(() => {
  stats.fps = stats.frames;
  stats.frames = 0;
  const k = intrinsics;
  const fov = k && fovDegrees(k);
  const e = new THREE.Euler().setFromQuaternion(camera.quaternion, 'YXZ');
  const deg = THREE.MathUtils.radToDeg;
  hud.textContent =
    `fps      ${stats.fps}\n` +
    `latency  ${stats.latency.toFixed(0)} ms\n` +
    `dropped  ${stats.dropped}\n` +
    `tracking ${stats.tracking} (pose Δt ${(stats.imuDt * 1000).toFixed(1)} ms)\n` +
    `position ${camera.position.toArray().map((v) => v.toFixed(2).padStart(6)).join(' ')} m\n` +
    `yaw/pitch/roll ${deg(e.y).toFixed(1)}° ${deg(e.x).toFixed(1)}° ${deg(e.z).toFixed(1)}°\n` +
    (k ? `K        fx=${k.fx.toFixed(1)} fy=${k.fy.toFixed(1)} cx=${k.cx.toFixed(1)} cy=${k.cy.toFixed(1)}\n` +
         `FOV      ${fov.h.toFixed(1)}° x ${fov.v.toFixed(1)}°` : '');
}, 1000);
