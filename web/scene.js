// Test content.
//
// World-anchored (Three.js world, +Y up, the camera at the origin at `height` above the floor):
// - a floor grid, a horizon ring at eye level and four colored markers 3 m away in ±X / ±Z.
// - a small cube 1 m ahead: near objects show parallax, so it reveals position errors quickly.
// - the camera trajectory since the last recenter.
//
// Camera-anchored (child of the camera, from step 2):
// - a checkerboard to match against a printed one, a cross on the optical axis, a cube.

import * as THREE from 'three';

export function createScene(camera) {
  const scene = new THREE.Scene();
  scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 2));
  scene.add(camera);

  const params = {
    mode: 'world',  // 'world' | 'calibration'
    height: 1.0,    // m, camera above the floor
    // calibration board
    distance: 0.5,
    offsetX: 0,
    offsetY: 0,
    cols: 9,
    rows: 6,
    square: 0.025,
    opacity: 0.5,
    showCube: true,
    showTrail: true,
  };

  // --- world content ---
  const world = new THREE.Group();
  scene.add(world);

  const floor = new THREE.Group();
  const grid = new THREE.GridHelper(20, 40, 0x00ff88, 0x2a6f55);
  grid.material.transparent = true;
  grid.material.opacity = 0.6;
  floor.add(grid);
  world.add(floor);

  const horizon = new THREE.Mesh(
    new THREE.TorusGeometry(3, 0.004, 4, 128),
    new THREE.MeshBasicMaterial({ color: 0xffcc00 }),
  );
  horizon.rotation.x = Math.PI / 2;
  world.add(horizon);

  const markers = [
    { label: '-Z', color: 0xff4444, pos: [0, 0, -3] },  // initial forward
    { label: '+X', color: 0x44ff44, pos: [3, 0, 0] },
    { label: '+Z', color: 0x4488ff, pos: [0, 0, 3] },
    { label: '-X', color: 0xffff44, pos: [-3, 0, 0] },
  ];
  for (const m of markers) {
    const box = new THREE.Mesh(
      new THREE.BoxGeometry(0.3, 0.3, 0.3),
      new THREE.MeshStandardMaterial({ color: m.color, transparent: true, opacity: 0.85 }),
    );
    box.position.set(...m.pos);
    box.add(labelSprite(m.label));
    world.add(box);
  }

  const nearCube = new THREE.Mesh(
    new THREE.BoxGeometry(0.15, 0.15, 0.15),
    new THREE.MeshStandardMaterial({ color: 0xff66cc }),
  );
  nearCube.position.set(0, 0, -1);
  nearCube.add(new THREE.LineSegments(
    new THREE.EdgesGeometry(nearCube.geometry),
    new THREE.LineBasicMaterial({ color: 0xffffff }),
  ));
  world.add(nearCube);

  const TRAIL_MAX = 5000;
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_MAX * 3), 3));
  trailGeo.setDrawRange(0, 0);
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xff00ff }));
  trail.frustumCulled = false;
  scene.add(trail);
  let trailCount = 0;
  const lastTrail = new THREE.Vector3(Infinity, 0, 0);

  // --- camera-anchored calibration board (step 2) ---
  const calib = new THREE.Group();
  camera.add(calib);
  const board = new THREE.Group();
  calib.add(board);

  const crossMat = new THREE.LineBasicMaterial({ color: 0xff3366, depthTest: false });
  const c = 0.01;
  const cross = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-c, 0, 0), new THREE.Vector3(c, 0, 0),
    new THREE.Vector3(0, -c, 0), new THREE.Vector3(0, c, 0),
  ]), crossMat);
  cross.position.set(0, 0, -1);
  cross.renderOrder = 10;
  calib.add(cross);

  const cube = new THREE.Mesh(
    new THREE.BoxGeometry(0.1, 0.1, 0.1),
    new THREE.MeshStandardMaterial({ color: 0x33ccff, wireframe: true }),
  );
  cube.position.set(0.15, 0.05, -0.6);
  calib.add(cube);

  function rebuildBoard() {
    board.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
    board.clear();
    const { cols, rows, square, opacity } = params;
    const w = cols * square, h = rows * square;
    const geo = new THREE.PlaneGeometry(square, square);
    const dark = new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity, side: THREE.DoubleSide });
    const light = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity, side: THREE.DoubleSide });
    for (let i = 0; i < cols; i++) {
      for (let j = 0; j < rows; j++) {
        const m = new THREE.Mesh(geo, (i + j) % 2 ? light : dark);
        m.position.set(-w / 2 + (i + 0.5) * square, h / 2 - (j + 0.5) * square, 0);
        board.add(m);
      }
    }
    board.add(new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.PlaneGeometry(w, h)),
      new THREE.LineBasicMaterial({ color: 0x00ff88 }),
    ));
    board.add(new THREE.AxesHelper(square * 2));
    placeBoard();
  }

  function placeBoard() {
    board.position.set(params.offsetX, params.offsetY, -params.distance);
  }

  function applyMode() {
    world.visible = params.mode === 'world';
    calib.visible = params.mode === 'calibration';
    trail.visible = world.visible && params.showTrail;
  }

  function applyHeight() {
    // The camera stays at the origin (3-DoF), so move the floor instead.
    floor.position.y = -params.height;
  }

  rebuildBoard();
  applyMode();
  applyHeight();

  return {
    scene,
    params,
    rebuildBoard,
    placeBoard,
    applyMode,
    applyHeight,
    addTrail(pos) {
      if (trailCount >= TRAIL_MAX || pos.distanceTo(lastTrail) < 0.005) return;
      lastTrail.copy(pos);
      trailGeo.attributes.position.setXYZ(trailCount, pos.x, pos.y - 0.05, pos.z);  // just below the eye, so it's visible
      trailGeo.attributes.position.needsUpdate = true;
      trailCount++;
      trailGeo.setDrawRange(0, trailCount);
    },
    clearTrail() {
      trailCount = 0;
      lastTrail.set(Infinity, 0, 0);
      trailGeo.setDrawRange(0, 0);
    },
    update(dt) {
      cube.visible = params.showCube;
      cube.rotation.x += dt * 0.5;
      cube.rotation.y += dt * 0.7;
    },
  };
}

function labelSprite(text) {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#fff';
  ctx.font = 'bold 44px monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 64, 32);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }));
  sprite.scale.set(0.4, 0.2, 1);
  sprite.position.y = 0.3;
  return sprite;
}
