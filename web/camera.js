// Pinhole intrinsics -> Three.js camera.
//
// The backend sends undistorted frames with OpenCV-style intrinsics (pixels, origin at the
// center of the top-left pixel, y down). Three.js cameras look down -Z with y up, so the
// projection matrix below maps a camera-space point to the same pixel OpenCV would.

import * as THREE from 'three';

export function projectionFromIntrinsics({ width: w, height: h, fx, fy, cx, cy }, near, far) {
  // +0.5: OpenCV puts pixel centers at integers, NDC -1..1 spans pixel edges.
  const m = new THREE.Matrix4();
  m.set(
    2 * fx / w, 0,          1 - 2 * (cx + 0.5) / w,         0,
    0,          2 * fy / h, 2 * (cy + 0.5) / h - 1,         0,
    0,          0,          -(far + near) / (far - near),   -2 * far * near / (far - near),
    0,          0,          -1,                             0,
  );
  return m;
}

// Do not call camera.updateProjectionMatrix() afterwards: it would overwrite this matrix.
export function applyIntrinsics(camera, k) {
  camera.projectionMatrix.copy(projectionFromIntrinsics(k, camera.near, camera.far));
  camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert();
  // Informational only (used by helpers / HUD).
  camera.aspect = k.width / k.height;
  camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(k.height / (2 * k.fy)));
}

export function fovDegrees(k) {
  const deg = THREE.MathUtils.radToDeg;
  return {
    h: deg(2 * Math.atan(k.width / (2 * k.fx))),
    v: deg(2 * Math.atan(k.height / (2 * k.fy))),
  };
}
