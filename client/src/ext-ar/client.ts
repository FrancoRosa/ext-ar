// Connection to the ext-ar backend's /ar WebSocket: reconnects on its own, keeps the latest
// state as an immutable snapshot (for React's useSyncExternalStore), and hands video frames to
// frame listeners without touching the snapshot (they come at 30 fps).

import type {
  Calibration, CalibrationInput, CameraMessage, ErrorMessage, FrameHeader, GeoConfig, GnssMessage, HelloMessage, Intrinsics,
  LayersInput, LayersMessage, ServerMessage, SimInput, Source, StateMessage,
} from './protocol'

export interface ExtArSnapshot {
  connected: boolean
  hello: HelloMessage | null
  camera: CameraMessage | null
  intrinsics: Intrinsics | null
  state: StateMessage | null
  calibration: Calibration | null
  layers: LayersMessage | null
  gnss: GnssMessage | null
  /** performance.now() when `gnss` arrived */
  gnssAt: number
  lastError: ErrorMessage | null
}

export type FrameListener = (header: FrameHeader, jpeg: Blob) => void

const EMPTY: ExtArSnapshot = {
  connected: false, hello: null, camera: null, intrinsics: null, state: null, calibration: null, layers: null,
  gnss: null, gnssAt: 0, lastError: null,
}

/** ws://<host>:10000/ar from an http(s) or ws(s) base URL, or the page's own host. */
export function arUrl(base?: string): string {
  const u = new URL(base ?? `${location.protocol}//${location.hostname}:10000`)
  u.protocol = u.protocol === 'https:' || u.protocol === 'wss:' ? 'wss:' : 'ws:'
  if (u.pathname === '/' || u.pathname === '') u.pathname = '/ar'
  return u.toString()
}

export class ExtArClient {
  readonly url: string
  private ws: WebSocket | null = null
  private snap: ExtArSnapshot = EMPTY
  private listeners = new Set<() => void>()
  private frameListeners = new Set<FrameListener>()
  private retry: ReturnType<typeof setTimeout> | null = null
  private closed = true
  private decoder = new TextDecoder()

  constructor(url: string) {
    this.url = url
  }

  connect(): void {
    if (!this.closed) return
    this.closed = false
    this.open()
  }

  close(): void {
    this.closed = true
    if (this.retry) clearTimeout(this.retry)
    this.ws?.close()
    this.ws = null
  }

  // --- store ---
  subscribe = (cb: () => void): (() => void) => {
    this.listeners.add(cb)
    return () => this.listeners.delete(cb)
  }

  getSnapshot = (): ExtArSnapshot => this.snap

  onFrame(cb: FrameListener): () => void {
    this.frameListeners.add(cb)
    return () => this.frameListeners.delete(cb)
  }

  private update(patch: Partial<ExtArSnapshot>): void {
    this.snap = { ...this.snap, ...patch }
    this.listeners.forEach((cb) => cb())
  }

  // --- commands ---
  /** Replace the points and lines shown (they are shared by every client of the backend). */
  setLayers(layers: LayersInput): void {
    this.send({ type: 'set_layers', ...layers })
  }

  /** Where the AR position comes from: the GNSS receiver, or `sim()`. */
  setSource(source: Source): void {
    this.send({ type: 'set_source', source })
  }

  /** Simulated GNSS position and/or heading (used while the source is 'sim'). */
  sim(input: SimInput): void {
    this.send({ type: 'sim', ...input })
  }

  /** Camera position relative to the antenna, camera height, heading offset (any subset). Saved by the backend. */
  setCalibration(calibration: CalibrationInput): void {
    this.send({ type: 'calibration', ...calibration })
  }

  /** `{ reset: true }` drops the GNSS alignment; heading offset and lever are the older calibration form. */
  geoConfig(config: GeoConfig): void {
    this.send({ type: 'geo_config', ...config })
  }

  private send(msg: object): void {
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(msg))
  }

  // --- socket ---
  private open(): void {
    const ws = new WebSocket(this.url)
    ws.binaryType = 'arraybuffer'
    this.ws = ws
    ws.onopen = () => this.update({ connected: true })
    ws.onmessage = (ev) => (typeof ev.data === 'string' ? this.onText(ev.data) : this.onBinary(ev.data))
    ws.onclose = () => {
      if (this.ws !== ws) return
      this.ws = null
      this.update({ connected: false })
      if (!this.closed) this.retry = setTimeout(() => this.open(), 1000)
    }
  }

  private onText(text: string): void {
    const msg = JSON.parse(text) as ServerMessage
    switch (msg.type) {
      case 'hello': return this.update({ hello: msg })
      case 'camera': return this.update({ camera: msg })
      case 'intrinsics': {
        const { type: _type, ...k } = msg
        return this.update({ intrinsics: k })
      }
      case 'state': return this.update({ state: msg })
      case 'calibration': {
        const { type: _type, ...c } = msg
        return this.update({ calibration: c })
      }
      case 'layers': return this.update({ layers: msg })
      case 'gnss': return this.update({ gnss: msg, gnssAt: performance.now() })
      case 'error':
        console.warn(`[ext-ar] ${msg.request ?? 'request'}: ${msg.message}`)
        return this.update({ lastError: msg })
    }
  }

  // uint32 BE header length, JSON header, JPEG bytes
  private onBinary(buf: ArrayBuffer): void {
    const len = new DataView(buf).getUint32(0)
    const header = JSON.parse(this.decoder.decode(new Uint8Array(buf, 4, len))) as FrameHeader
    const jpeg = new Blob([new Uint8Array(buf, 4 + len)], { type: 'image/jpeg' })
    this.frameListeners.forEach((cb) => cb(header, jpeg))
  }
}
