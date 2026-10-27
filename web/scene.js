// Step 2 test content, placed in camera space (the camera sits at the origin looking down -Z).
//
// - A checkerboard you can match to a printed one held at a measured distance.
// - A small cross on the optical axis: it must sit exactly on the principal point (cx, cy).
// - A wireframe cube, to see that 3D perspective looks right.

import * as THREE from 'three';

export function createScene() {
  const scene = new THREE.Scene();
  scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 2));

  const params = {
    distance: 0.5,  // m, along the optical axis
    offsetX: 0,     // m
    offsetY: 0,     // m
    cols: 9,        // squares
    rows: 6,
    square: 0.025,  // m
    opacity: 0.5,
    showCube: true,
  };

  const board = new THREE.Group();
  scene.add(board);

  const axis = new THREE.Group();
  const crossMat = new THREE.LineBasicMaterial({ color: 0xff3366, depthTest: false });
  const c = 0.01;
  axis.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-c, 0, 0), new THREE.Vector3(c, 0, 0),
    new THREE.Vector3(0, -c, 0), new THREE.Vector3(0, c, 0),
  ]), crossMat));
  axis.position.set(0, 0, -1);
  axis.renderOrder = 10;
  scene.add(axis);

  const cube = new THREE.Mesh(
    new THREE.BoxGeometry(0.1, 0.1, 0.1),
    new THREE.MeshStandardMaterial({ color: 0x33ccff, wireframe: true }),
  );
  cube.position.set(0.15, 0.05, -0.6);
  scene.add(cube);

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
    const outline = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.PlaneGeometry(w, h)),
      new THREE.LineBasicMaterial({ color: 0x00ff88 }),
    );
    board.add(outline);
    board.add(new THREE.AxesHelper(square * 2));
    placeBoard();
  }

  function placeBoard() {
    board.position.set(params.offsetX, params.offsetY, -params.distance);
  }

  rebuildBoard();

  return {
    scene,
    params,
    rebuildBoard,
    placeBoard,
    update(dt) {
      cube.visible = params.showCube;
      cube.rotation.x += dt * 0.5;
      cube.rotation.y += dt * 0.7;
    },
  };
}
