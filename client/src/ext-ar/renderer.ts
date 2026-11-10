// The AR view without React: the camera video on a 2D canvas, and a transparent Three.js canvas
// on top whose virtual camera uses the real camera's intrinsics and the orientation sent with
// each frame. The camera stays at the origin of the backend's world; the GNSS alignment places
// the layers around it.

import * as THREE from 'three'
import type { ExtArClient, ExtArSnapshot } from './client'
import { GeoOverlay, type GuideOptions, type LineGuidance, type PointGuidance } from './overlay'
import type { FrameHeader, Intrinsics } from './protocol'

export interface Guidance {
  /** 'ok': the layers are placed; otherwise `reason` says what is missing */
  status: 'disconnected' | 'no-camera' | 'aligning' | 'ok'
  reason: string
  line: LineGuidance | null
  point: PointGuidance | null
}

export interface ArStats {
  fps: number
  /** capture to display, ms (needs the backend's and this device's clocks in sync) */
  latencyMs: number
  dropped: number
  tracking: FrameHeader['tracking'] | '-'
  /** camera orientation, deg (Three.js YXZ: yaw, pitch, roll) */
  yaw: number
  pitch: number
  roll: number
}

export interface ArRendererOptions {
  /** m, the camera above the ground: layers are drawn on the ground this far below the camera */
  cameraHeight?: number
  /** about 10 times a second */
  onGuidance?: (g: Guidance) => void
  /** once a second */
  onStats?: (s: ArStats) => void
  /** what the line guidance measures (default: from the centre of the view, to any line) */
  guide?: GuideOptions
}

/** OpenCV-style pinhole intrinsics (pixels, y down) -> Three.js projection matrix. */
export function projectionFromIntrinsics({ width: w, height: h, fx, fy, cx, cy }: Intrinsics, near: number, far: number) {
  // +0.5: OpenCV puts pixel centers at integers, NDC -1..1 spans pixel edges.
  return new THREE.Matrix4().set(
    2 * fx / w, 0, 1 - 2 * (cx + 0.5) / w, 0,
    0, 2 * fy / h, 2 * (cy + 0.5) / h - 1, 0,
    0, 0, -(far + near) / (far - near), -2 * far * near / (far - near),
    0, 0, -1, 0,
  )
}

export class ArRenderer {
  private stage = document.createElement('div')
  private video = document.createElement('canvas')
  private gl = document.createElement('canvas')
  private ctx = this.video.getContext('2d')!
  private renderer: THREE.WebGLRenderer
  private camera = new THREE.PerspectiveCamera(50, 16 / 9, 0.01, 200)
  private scene = new THREE.Scene()
  private root = new THREE.Group()
  private overlay: GeoOverlay
  private intrinsics: Intrinsics | null = null
  private prev: ExtArSnapshot | null = null
  private session: string | null = null
  private rawQuat = new THREE.Quaternion()
  private yawOffset = new THREE.Quaternion()
  private havePose = false
  private pending: { header: FrameHeader; jpeg: Blob } | null = null
  private decoding = false
  private disposed = false
  private cleanup: (() => void)[] = []
  private stats = { frames: 0, latency: 0, dropped: 0, lastSeq: -1, tracking: '-' as ArStats['tracking'] }
  private lastGuide = 0
  private cameraHeight: number
  private opts: ArRendererOptions

  constructor(private container: HTMLElement, private client: ExtArClient, opts: ArRendererOptions = {}) {
    this.opts = opts
    this.cameraHeight = opts.cameraHeight ?? 1.0
    Object.assign(this.stage.style, { position: 'absolute', left: '50%', top: '50%', transform: 'translate(-50%, -50%)' })
    for (const c of [this.video, this.gl]) {
      Object.assign(c.style, { position: 'absolute', inset: '0', width: '100%', height: '100%', display: 'block' })
      this.stage.appendChild(c)
    }
    if (getComputedStyle(container).position === 'static') container.style.position = 'relative'
    container.appendChild(this.stage)

    this.renderer = new THREE.WebGLRenderer({ canvas: this.gl, alpha: true, antialias: true })
    this.renderer.setPixelRatio(window.devicePixelRatio)
    this.renderer.setClearColor(0x000000, 0)
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 2))
    this.scene.add(this.camera, this.root)
    this.overlay = new GeoOverlay(this.root)
    this.overlay.setGround(-this.cameraHeight)

    const ro = new ResizeObserver(() => this.layout())
    ro.observe(container)
    this.cleanup.push(() => ro.disconnect())
    this.cleanup.push(client.subscribe(() => this.sync(client.getSnapshot())))
    this.cleanup.push(client.onFrame((h, j) => this.push(h, j)))
    const statsTimer = setInterval(() => this.emitStats(), 1000)
    this.cleanup.push(() => clearInterval(statsTimer))
    this.sync(client.getSnapshot())
    this.layout()
    this.renderer.setAnimationLoop(() => this.render())
  }

  setCameraHeight(m: number): void {
    this.cameraHeight = m
    this.overlay.setGround(-m)
  }

  setVisible(v: { points?: boolean; lines?: boolean }): void {
    if (v.points !== undefined) this.overlay.points.visible = v.points
    if (v.lines !== undefined) this.overlay.lines.visible = v.lines
  }

  setLineColor(lineId: string | number, color: THREE.ColorRepresentation | null): void {
    this.overlay.setLineColor(lineId, color)
  }

  /** Turn the view so the camera faces -Z now (only matters without a GNSS alignment). */
  recenter(): void {
    const yaw = new THREE.Euler().setFromQuaternion(this.rawQuat, 'YXZ').y
    this.yawOffset.setFromAxisAngle(new THREE.Vector3(0, 1, 0), -yaw)
    this.applyPose()
  }

  /** The Three.js scene and camera, to add your own content (in the backend's world). */
  get three() {
    return { scene: this.scene, camera: this.camera, root: this.root, geo: this.overlay.group }
  }

  dispose(): void {
    this.disposed = true
    this.cleanup.forEach((f) => f())
    this.renderer.setAnimationLoop(null)
    this.overlay.dispose()
    this.renderer.dispose()
    this.stage.remove()
  }

  // --- state from the backend ---
  private sync(s: ExtArSnapshot): void {
    const p = this.prev
    if (s.intrinsics && s.intrinsics !== p?.intrinsics) {
      this.intrinsics = s.intrinsics
      this.camera.projectionMatrix.copy(projectionFromIntrinsics(s.intrinsics, this.camera.near, this.camera.far))
      this.camera.projectionMatrixInverse.copy(this.camera.projectionMatrix).invert()
      this.layout()
    }
    if (s.camera && s.camera.session !== this.session) {
      if (this.session !== null) {
        // new IMU world (arbitrary heading): the old alignment no longer applies
        this.overlay.update(null)
        this.havePose = false
      }
      this.session = s.camera.session
    }
    if (s.layers !== p?.layers) {
      this.overlay.setPoints(s.layers?.points ?? [])
      this.overlay.setLines(s.layers?.lines ?? [])
    }
    if (s.gnss !== p?.gnss) this.overlay.update(s.gnss?.align ?? null)
    this.prev = s
  }

  // --- video: decode one JPEG at a time and always jump to the newest frame ---
  private push(header: FrameHeader, jpeg: Blob): void {
    this.pending = { header, jpeg }
    void this.drain()
  }

  private async drain(): Promise<void> {
    if (this.decoding) return
    this.decoding = true
    while (this.pending && !this.disposed) {
      const { header, jpeg } = this.pending
      this.pending = null
      let bitmap: ImageBitmap
      try {
        bitmap = await createImageBitmap(jpeg)
      } catch {
        continue
      }
      if (this.video.width !== bitmap.width || this.video.height !== bitmap.height) {
        this.video.width = bitmap.width
        this.video.height = bitmap.height
      }
      this.ctx.drawImage(bitmap, 0, 0)
      bitmap.close()
      this.onFrameShown(header)
    }
    this.decoding = false
  }

  // Apply the pose that belongs to the frame being drawn, so video and 3D stay in sync.
  private onFrameShown(h: FrameHeader): void {
    const st = this.stats
    st.frames++
    st.latency = Date.now() - h.wall * 1000
    if (st.lastSeq >= 0 && h.seq > st.lastSeq + 1) st.dropped += h.seq - st.lastSeq - 1
    st.lastSeq = h.seq
    st.tracking = h.tracking
    if (h.tracking !== 'lost') {
      this.rawQuat.fromArray(h.pose.q)
      if (!this.havePose) {
        this.havePose = true
        this.recenter()
      }
      this.applyPose()
    }
  }

  private applyPose(): void {
    this.camera.quaternion.multiplyQuaternions(this.yawOffset, this.rawQuat)
    this.root.quaternion.copy(this.yawOffset)
  }

  // --- layout: the stage keeps the video's aspect ratio, as large as fits the container ---
  private layout(): void {
    const k = this.intrinsics
    const aspect = k ? k.width / k.height : 16 / 9
    const W = this.container.clientWidth, H = this.container.clientHeight
    const w = Math.min(W, H * aspect)
    const h = w / aspect
    this.stage.style.width = `${w}px`
    this.stage.style.height = `${h}px`
    if (w > 0 && h > 0) this.renderer.setSize(w, h, false)
  }

  private render(): void {
    if (this.intrinsics) this.renderer.render(this.scene, this.camera)
    const now = performance.now()
    if (this.opts.onGuidance && now - this.lastGuide > 100) {
      this.lastGuide = now
      this.opts.onGuidance(this.guidance())
    }
  }

  private guidance(): Guidance {
    const s = this.client.getSnapshot()
    const none = { line: null, point: null }
    if (!s.connected) return { status: 'disconnected', reason: 'no connection to the backend', ...none }
    if (s.camera && s.camera.status !== 'ok') return { status: 'no-camera', reason: `camera: ${s.camera.status}`, ...none }
    if (!this.havePose) return { status: 'no-camera', reason: 'waiting for the camera orientation', ...none }
    if (!this.overlay.aligned) {
      const g = s.gnss
      const sim = s.state?.source === 'sim'
      const reason = sim && !s.state?.sim ? 'set a simulated position'
        : !g || performance.now() - s.gnssAt > 5000 ? 'no data from the receiver'
          : !g.pos_ok ? 'waiting for a position fix'
            : 'waiting for the heading'
      return { status: 'aligning', reason, ...none }
    }
    return { status: 'ok', reason: '', ...this.overlay.guide(this.camera, this.opts.guide) }
  }

  private emitStats(): void {
    const e = new THREE.Euler().setFromQuaternion(this.camera.quaternion, 'YXZ')
    const deg = THREE.MathUtils.radToDeg
    const st = this.stats
    this.opts.onStats?.({ fps: st.frames, latencyMs: st.latency, dropped: st.dropped, tracking: st.tracking,
      yaw: deg(e.y), pitch: deg(e.x), roll: deg(e.z) })
    st.frames = 0
  }
}
