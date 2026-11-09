// Survey points from the GNSS georeference, drawn as 30 cm cubes standing on the ground, and the
// guide line (lines.json joined in order), drawn as a 1 ft wide, 2 in tall ribbon on the ground.
//
// `group` is the geo frame (x = east, y = up, z = -north, around the points' centroid). It is a
// child of `root` (the backend's world), placed by the backend's estimate B = R_y(yaw) L + t, so
// the cubes turn with the recenter transform.

import * as THREE from 'three';

const SIZE = 0.3;  // m
const FT = 0.3048;
const LINE_WIDTH = 1 * FT;
const LINE_HEIGHT = 2 * 0.0254;
const MAX_HIT = 60;  // m; the centre ray meets the ground further away than this: treat as no hit

// Thresholds for the guidance colours: within 1 green, under 5 yellow, under 15 orange, else red
// (degrees for the heading, feet for the distance).
export const BANDS = [[1, 'green'], [5, 'yellow'], [15, 'orange'], [Infinity, 'red']];
export const COLORS = { green: 0x22dd55, yellow: 0xffdd22, orange: 0xff8c1a, red: 0xff2222 };
export const band = (v) => (v <= 1 ? 'green' : BANDS.find(([lim]) => v < lim)[1]);

function label(text) {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#000a';
  ctx.beginPath();
  ctx.roundRect(24, 6, 80, 52, 12);
  ctx.fill();
  ctx.fillStyle = '#fff';
  ctx.font = 'bold 40px monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 64, 33);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }));
  sprite.scale.set(0.3, 0.15, 1);
  sprite.position.y = SIZE / 2 + 0.15;
  sprite.renderOrder = 20;
  return sprite;
}

export class GeoPoints {
  constructor(root) {
    this.group = new THREE.Group();
    this.group.visible = false;  // until the backend has an alignment
    root.add(this.group);
    this.cubes = new THREE.Group();
    this.group.add(this.cubes);
    this.line = new THREE.Group();
    this.group.add(this.line);
    this.linePts = [];  // [{x, z}] in the geo frame
    this.lineMat = new THREE.MeshBasicMaterial({ color: COLORS.red, transparent: true, opacity: 0.85 });
    this.align = null;
    this.groundY = 0;  // backend-world height of the ground
    this.geometry = new THREE.BoxGeometry(SIZE, SIZE, SIZE);
    this.edges = new THREE.EdgesGeometry(this.geometry);
  }

  setPoints(points) {
    this.cubes.clear();
    for (const p of points) {
      const cube = new THREE.Mesh(this.geometry,
        new THREE.MeshStandardMaterial({ color: 0xff8c1a, transparent: true, opacity: 0.55 }));
      cube.add(new THREE.LineSegments(this.edges, new THREE.LineBasicMaterial({ color: 0xffffff })));
      // a cross on the ground through the point itself, visible through the cube
      const c = SIZE / 2 + 0.05;
      const cross = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-c, -SIZE / 2, 0), new THREE.Vector3(c, -SIZE / 2, 0),
        new THREE.Vector3(0, -SIZE / 2, -c), new THREE.Vector3(0, -SIZE / 2, c),
      ]), new THREE.LineBasicMaterial({ color: 0xff2266, depthTest: false }));
      cross.renderOrder = 10;
      cube.add(cross, label(String(p.id)));
      cube.position.set(p.x, 0, p.z);
      cube.userData = p;
      this.cubes.add(cube);
    }
    this.applyGround();
  }

  setLine(points) {
    this.line.traverse((o) => { if (o !== this.line) o.geometry?.dispose(); });
    this.line.clear();
    this.linePts = points.map((p) => ({ x: p.x, z: p.z }));
    const joint = new THREE.CylinderGeometry(LINE_WIDTH / 2, LINE_WIDTH / 2, LINE_HEIGHT, 24);
    this.linePts.forEach((a, i) => {
      const j = new THREE.Mesh(joint, this.lineMat);  // round joints and ends
      j.position.set(a.x, 0, a.z);
      this.line.add(j);
      const b = this.linePts[i + 1];
      if (!b) return;
      const len = Math.hypot(b.x - a.x, b.z - a.z);
      const seg = new THREE.Mesh(new THREE.BoxGeometry(len, LINE_HEIGHT, LINE_WIDTH), this.lineMat);
      seg.position.set((a.x + b.x) / 2, 0, (a.z + b.z) / 2);
      seg.rotation.y = Math.atan2(-(b.z - a.z), b.x - a.x);  // box x axis along a -> b
      this.line.add(seg);
    });
    this.applyGround();
  }

  // Where the centre of the view is relative to the guide line, or null without alignment/line.
  // { dist (m, on the ground), side ('left' | 'right': where the line is, seen from the camera),
  //   angle (deg, heading error; > 0: turn left), segment, hit (false: the centre doesn't meet the
  //   ground, so the distance is measured from the point under the camera) }
  guide(camera) {
    const pts = this.linePts;
    if (!this.align || pts.length < 2) return null;
    this.group.updateWorldMatrix(true, false);
    const toLocal = this.group.matrixWorld.clone().invert();
    const rot = new THREE.Quaternion();
    this.group.getWorldQuaternion(rot).invert();
    const cam = camera.getWorldPosition(new THREE.Vector3()).applyMatrix4(toLocal);
    const dir = camera.getWorldDirection(new THREE.Vector3()).applyQuaternion(rot);
    const groundY = this.groundY - this.group.position.y;
    let px = cam.x, pz = cam.z, hit = false;
    if (dir.y < -1e-3) {
      const s = (groundY - cam.y) / dir.y;
      if (s < MAX_HIT) [px, pz, hit] = [cam.x + s * dir.x, cam.z + s * dir.z, true];
    }
    // nearest point on the polyline
    let best = { d2: Infinity };
    for (let i = 0; i < pts.length - 1; i++) {
      const a = pts[i], b = pts[i + 1];
      const ux = b.x - a.x, uz = b.z - a.z;
      const t = Math.max(0, Math.min(1, ((px - a.x) * ux + (pz - a.z) * uz) / (ux * ux + uz * uz)));
      const cx = a.x + t * ux, cz = a.z + t * uz;
      const d2 = (px - cx) ** 2 + (pz - cz) ** 2;
      if (d2 < best.d2) best = { d2, i, cx, cz, ux, uz };
    }
    // camera heading on the ground: the view direction, or the top of the image when looking
    // nearly straight down
    let hx = dir.x, hz = dir.z;
    if (Math.hypot(hx, hz) < 0.25) {
      const up = new THREE.Vector3(0, 1, 0).applyQuaternion(camera.getWorldQuaternion(new THREE.Quaternion())).applyQuaternion(rot);
      [hx, hz] = [up.x, up.z];
    }
    const hn = Math.hypot(hx, hz) || 1;
    hx /= hn; hz /= hn;
    const sn = Math.hypot(best.ux, best.uz);
    const sx = best.ux / sn, sz = best.uz / sn;
    // rotation about +Y (positive = turn left) that takes the heading onto the segment direction
    const angle = THREE.MathUtils.radToDeg(Math.atan2(hz * sx - hx * sz, hx * sx + hz * sz));
    // camera right on the ground is (-hz, hx)
    const side = (best.cx - px) * -hz + (best.cz - pz) * hx >= 0 ? 'right' : 'left';
    return { dist: Math.sqrt(best.d2), side, angle, segment: best.i, hit };
  }

  setLineColor(name) {
    this.lineMat.color.setHex(COLORS[name]);
  }

  // `align` from the backend's gnss message: { yaw, t, method, residual, ... } or null.
  update(align) {
    this.align = align;
    this.group.visible = !!align;
    if (!align) return;
    this.group.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), align.yaw);
    this.group.position.fromArray(align.t);
    this.applyGround();
  }

  // Cubes stand on the ground, `camera height` below the camera.
  setGround(y) {
    this.groundY = y;
    this.applyGround();
  }

  applyGround() {
    // group only rotates about Y, so its local y = backend y - t.y
    const y = this.groundY - this.group.position.y + SIZE / 2;
    for (const cube of this.cubes.children) cube.position.y = y;
    this.line.position.y = this.groundY - this.group.position.y + LINE_HEIGHT / 2;
  }
}
