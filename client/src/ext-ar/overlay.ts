// Layers in the geo frame: points drawn as cubes standing on the ground with a cross at the
// exact point and a label, lines drawn as 1 ft wide, 2 in tall ribbons on the ground.
//
// `group` is the geo frame (x = east, y = up, z = -north, around the layers' origin), placed in
// the backend's world by the alignment B = R_y(yaw) L + t.

import * as THREE from 'three'
import type { Align, LayerLine, LayerPoint } from './protocol'

const SIZE = 0.3 // m, cube edge
const FT = 0.3048
const LINE_WIDTH = 1 * FT
const LINE_HEIGHT = 2 * 0.0254
const MAX_HIT = 60 // m; the centre ray meets the ground further away than this: treat as no hit
const POINT_COLOR = '#ff8c1a'
const LINE_COLOR = '#ff2222'

export interface LineGuidance {
  /** m, on the ground, from where the centre of the view meets the ground to the nearest line */
  dist: number
  /** where the line is, seen from the camera */
  side: 'left' | 'right'
  /** deg, heading error against the nearest segment (file order, or either way with `bothWays`); > 0: turn left */
  angle: number
  lineId: string | number
  segment: number
  /** false: the centre doesn't meet the ground, the distance is from the point under the camera */
  hit: boolean
}

/**
 * What the line guidance measures. `from`: 'view' (default), where the centre of the view meets
 * the ground; 'camera', the point on the ground under the camera. `lines`: only the lines this
 * accepts (default: all). `bothWays`: the heading error is against the segment's nearer direction,
 * so a line can be followed from either end (within ±90°); default: its file order (±180°).
 */
export interface GuideOptions {
  from?: 'view' | 'camera'
  lines?: (id: string | number) => boolean
  bothWays?: boolean
}

export interface PointGuidance {
  id: string | number
  label?: string
  /** m, on the ground, from the point under the camera */
  dist: number
  /** deg, direction of the point relative to the view; > 0: to the left */
  bearing: number
}

function label(text: string): THREE.Sprite {
  const canvas = document.createElement('canvas')
  const ctx = canvas.getContext('2d')!
  ctx.font = 'bold 40px monospace'
  const w = Math.max(128, Math.ceil(ctx.measureText(text).width) + 48)
  canvas.width = w
  canvas.height = 64
  ctx.fillStyle = '#000a'
  ctx.beginPath()
  ctx.roundRect(4, 6, w - 8, 52, 12)
  ctx.fill()
  ctx.fillStyle = '#fff'
  ctx.font = 'bold 40px monospace'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, w / 2, 33)
  const tex = new THREE.CanvasTexture(canvas)
  tex.colorSpace = THREE.SRGBColorSpace
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }))
  sprite.scale.set(0.15 * (w / 64), 0.15, 1)
  sprite.position.y = SIZE / 2 + 0.15
  sprite.renderOrder = 20
  return sprite
}

// `keep`: shared geometries, disposed with the overlay only
function disposeTree(obj: THREE.Object3D, keep: Set<THREE.BufferGeometry> = new Set()): void {
  obj.traverse((o) => {
    const m = o as THREE.Mesh
    if (m.geometry && !keep.has(m.geometry)) m.geometry.dispose()
    const mats = Array.isArray(m.material) ? m.material : m.material ? [m.material] : []
    mats.forEach((mat) => {
      ;(mat as THREE.MeshBasicMaterial).map?.dispose()
      mat.dispose()
    })
  })
}

export class GeoOverlay {
  readonly group = new THREE.Group()
  readonly points = new THREE.Group()
  readonly lines = new THREE.Group()
  private linePts: { id: string | number; pts: { x: number; z: number }[] }[] = []
  private pointList: LayerPoint[] = []
  private align: Align | null = null
  private groundY = 0 // backend-world height of the ground
  private cube = new THREE.BoxGeometry(SIZE, SIZE, SIZE)
  private edges = new THREE.EdgesGeometry(this.cube)

  constructor(root: THREE.Object3D) {
    this.group.visible = false // until the backend has an alignment
    this.group.add(this.points, this.lines)
    root.add(this.group)
  }

  get aligned(): boolean {
    return this.align !== null
  }

  setPoints(points: LayerPoint[]): void {
    this.points.children.forEach((c) => disposeTree(c, new Set([this.cube, this.edges])))
    this.points.clear()
    this.pointList = points
    for (const p of points) {
      const cube = new THREE.Mesh(this.cube,
        new THREE.MeshStandardMaterial({ color: p.color ?? POINT_COLOR, transparent: true, opacity: 0.55 }))
      cube.add(new THREE.LineSegments(this.edges, new THREE.LineBasicMaterial({ color: 0xffffff })))
      // a cross on the ground through the point itself, visible through the cube
      const c = SIZE / 2 + 0.05
      const cross = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-c, -SIZE / 2, 0), new THREE.Vector3(c, -SIZE / 2, 0),
        new THREE.Vector3(0, -SIZE / 2, -c), new THREE.Vector3(0, -SIZE / 2, c),
      ]), new THREE.LineBasicMaterial({ color: 0xff2266, depthTest: false }))
      cross.renderOrder = 10
      cube.add(cross, label(p.label ?? String(p.id)))
      cube.position.set(p.x, 0, p.z)
      cube.userData = p
      this.points.add(cube)
    }
    this.applyGround()
  }

  setLines(lines: LayerLine[]): void {
    this.lines.children.forEach((c) => disposeTree(c))
    this.lines.clear()
    this.linePts = lines.map((l) => ({ id: l.id, pts: l.points.map((p) => ({ x: p.x, z: p.z })) }))
    lines.forEach((line, k) => {
      const g = new THREE.Group()
      const mat = new THREE.MeshBasicMaterial({ color: line.color ?? LINE_COLOR, transparent: true, opacity: 0.85 })
      const joint = new THREE.CylinderGeometry(LINE_WIDTH / 2, LINE_WIDTH / 2, LINE_HEIGHT, 24)
      const pts = this.linePts[k].pts
      pts.forEach((a, i) => {
        const j = new THREE.Mesh(joint, mat) // round joints and ends
        j.position.set(a.x, 0, a.z)
        g.add(j)
        const b = pts[i + 1]
        if (!b) return
        const len = Math.hypot(b.x - a.x, b.z - a.z)
        const seg = new THREE.Mesh(new THREE.BoxGeometry(len, LINE_HEIGHT, LINE_WIDTH), mat)
        seg.position.set((a.x + b.x) / 2, 0, (a.z + b.z) / 2)
        seg.rotation.y = Math.atan2(-(b.z - a.z), b.x - a.x) // box x axis along a -> b
        g.add(seg)
      })
      g.userData = line
      this.lines.add(g)
    })
    this.applyGround()
  }

  /** Recolour one line (e.g. by guidance band); null restores its own colour. */
  setLineColor(lineId: string | number, color: THREE.ColorRepresentation | null): void {
    for (const g of this.lines.children) {
      const line = g.userData as LayerLine
      if (line.id !== lineId) continue
      const mat = (g.children[0] as THREE.Mesh | undefined)?.material as THREE.MeshBasicMaterial | undefined
      mat?.color.set(color ?? line.color ?? LINE_COLOR)
    }
  }

  /** `align` from the backend's gnss message, or null (hides the layers). */
  update(align: Align | null): void {
    this.align = align
    this.group.visible = !!align
    if (!align) return
    this.group.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), align.yaw)
    this.group.position.fromArray(align.t)
    this.applyGround()
  }

  /** Layers stand on the ground, `y` (backend world) being the ground's height. */
  setGround(y: number): void {
    this.groundY = y
    this.applyGround()
  }

  private applyGround(): void {
    // the group only rotates about Y, so its local y = backend y - t.y
    const y = this.groundY - this.group.position.y
    for (const cube of this.points.children) cube.position.y = y + SIZE / 2
    this.lines.position.y = y + LINE_HEIGHT / 2
  }

  /** Where the camera is relative to the layers, or nulls without an alignment. */
  guide(camera: THREE.Camera, opts: GuideOptions = {}): { line: LineGuidance | null; point: PointGuidance | null } {
    if (!this.align) return { line: null, point: null }
    this.group.updateWorldMatrix(true, false)
    const toLocal = this.group.matrixWorld.clone().invert()
    const rot = this.group.getWorldQuaternion(new THREE.Quaternion()).invert()
    const cam = camera.getWorldPosition(new THREE.Vector3()).applyMatrix4(toLocal)
    const dir = camera.getWorldDirection(new THREE.Vector3()).applyQuaternion(rot)
    const groundY = this.groundY - this.group.position.y
    let px = cam.x, pz = cam.z, hit = false
    if (opts.from !== 'camera' && dir.y < -1e-3) {
      const s = (groundY - cam.y) / dir.y
      if (s < MAX_HIT) [px, pz, hit] = [cam.x + s * dir.x, cam.z + s * dir.z, true]
    }
    // camera heading on the ground: the view direction, or the top of the image when looking
    // nearly straight down
    let hx = dir.x, hz = dir.z
    if (Math.hypot(hx, hz) < 0.25) {
      const up = new THREE.Vector3(0, 1, 0).applyQuaternion(camera.getWorldQuaternion(new THREE.Quaternion())).applyQuaternion(rot)
      ;[hx, hz] = [up.x, up.z]
    }
    const hn = Math.hypot(hx, hz) || 1
    hx /= hn
    hz /= hn
    // rotation about +Y (positive = turn left) that takes the heading onto (sx, sz)
    const turn = (sx: number, sz: number) => THREE.MathUtils.radToDeg(Math.atan2(hz * sx - hx * sz, hx * sx + hz * sz))

    let line: LineGuidance | null = null
    let best = { d2: Infinity, id: 0 as string | number, i: 0, cx: 0, cz: 0, ux: 0, uz: 0 }
    for (const { id, pts } of this.linePts) {
      if (opts.lines && !opts.lines(id)) continue
      for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i], b = pts[i + 1]
        const ux = b.x - a.x, uz = b.z - a.z
        const l2 = ux * ux + uz * uz
        if (l2 === 0) continue
        const t = Math.max(0, Math.min(1, ((px - a.x) * ux + (pz - a.z) * uz) / l2))
        const cx = a.x + t * ux, cz = a.z + t * uz
        const d2 = (px - cx) ** 2 + (pz - cz) ** 2
        if (d2 < best.d2) best = { d2, id, i, cx, cz, ux, uz }
      }
    }
    if (best.d2 < Infinity) {
      const sn = Math.hypot(best.ux, best.uz)
      // camera right on the ground is (-hz, hx)
      const side = (best.cx - px) * -hz + (best.cz - pz) * hx >= 0 ? 'right' : 'left'
      let angle = turn(best.ux / sn, best.uz / sn)
      if (opts.bothWays && Math.abs(angle) > 90) angle -= Math.sign(angle) * 180 // follow it B -> A
      line = { dist: Math.sqrt(best.d2), side, angle, lineId: best.id, segment: best.i, hit }
    }

    let point: PointGuidance | null = null
    for (const p of this.pointList) {
      const dx = p.x - cam.x, dz = p.z - cam.z
      const dist = Math.hypot(dx, dz)
      if (!point || dist < point.dist) {
        point = { id: p.id, label: p.label, dist, bearing: dist > 1e-6 ? turn(dx / dist, dz / dist) : 0 }
      }
    }
    return { line, point }
  }

  dispose(): void {
    disposeTree(this.group)
    this.cube.dispose()
    this.edges.dispose()
    this.group.removeFromParent()
  }
}
