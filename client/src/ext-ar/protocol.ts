// Messages of the ext-ar backend's /ar WebSocket (see backend/main.py and the readme).

export interface Intrinsics {
  width: number
  height: number
  fx: number
  fy: number
  cx: number
  cy: number
}

/** A coordinate as {lat, lon} (or lng), or [lon, lat] (GeoJSON order). */
export type CoordInput = { lat: number; lon: number } | { lat: number; lng: number } | [number, number]

export type PointInput = CoordInput & { id?: string | number; label?: string; color?: string }

export type LineInput =
  | { id?: string | number; label?: string; color?: string; points: CoordInput[] }
  | CoordInput[]

export interface LayersInput {
  points?: PointInput[]
  lines?: LineInput[]
}

/** A layer coordinate as placed by the backend: x = east, z = -north (m) around `origin`. */
export interface PlacedCoord {
  lat: number
  lon: number
  x: number
  z: number
}

export interface LayerPoint extends PlacedCoord {
  id: string | number
  label?: string
  color?: string
}

export interface LayerLine {
  id: string | number
  label?: string
  color?: string
  points: PlacedCoord[]
}

export interface LayersMessage {
  type: 'layers'
  origin: { lat: number; lon: number } | null
  points: LayerPoint[]
  lines: LayerLine[]
}

/** The transform from the geo frame to the tracking world: B = R_y(yaw) L + t. */
export interface Align {
  yaw: number
  t: [number, number, number]
  u_ref: number
}

export type Source = 'receiver' | 'sim'

export interface GnssMessage {
  type: 'gnss'
  source: Source
  fix: string
  pos_ok: boolean
  att_ok: boolean
  latency: number
  wall: number
  hAcc: number | null
  vAcc: number | null
  lat?: number
  lon?: number
  /** ellipsoidal height, m */
  height?: number
  heading?: number
  pitch?: number
  align: Align | null
  sim?: { heading: number | null; heading_assumed: boolean }
}

export interface StateMessage {
  type: 'state'
  source: Source
  sim: { lat?: number; lon?: number; height?: number; heading: number | null; heading_assumed: boolean } | null
  heading_offset: number
  lever: [number, number, number]
}

/**
 * Rig calibration, saved by the backend (GET/PUT /api/calibration, schema at
 * /api/calibration/schema, drawing at /api/calibration/diagram.svg).
 */
export interface Calibration {
  /** camera lens centre minus the main antenna's reference point, m: x right, y forward, z up */
  camera_offset: { x: number; y: number; z: number }
  /** camera lens centre above the ground, m */
  camera_height: number
  /** camera heading minus the receiver's (main -> aux antenna) heading, deg clockwise */
  heading_offset: number
}

export type CalibrationMessage = { type: 'calibration' } & Calibration

/** Any subset; the other fields keep their values. */
export type CalibrationInput = Partial<Omit<Calibration, 'camera_offset'>> & {
  camera_offset?: Partial<Calibration['camera_offset']>
}

export interface CameraMessage {
  type: 'camera'
  kind: 'oak' | 'fake' | 'off'
  status: string
  /** changes whenever the IMU world does (camera restarted): drop any alignment */
  session: string
}

export interface HelloMessage {
  type: 'hello'
  session: string
  receiver: string
  camera: string
}

export interface ErrorMessage {
  type: 'error'
  request: string | null
  message: string
}

export interface FrameHeader {
  type: 'frame'
  seq: number
  ts: number
  /** capture time on the backend's wall clock, s */
  wall: number
  /** camera orientation in the backend's world, Three.js axes; q = [x, y, z, w] */
  pose: { p: [number, number, number]; q: [number, number, number, number] }
  tracking: 'orientation' | 'limited' | 'lost'
  imu_dt: number
}

export type ServerMessage =
  | HelloMessage
  | CameraMessage
  | ({ type: 'intrinsics' } & Intrinsics)
  | StateMessage
  | CalibrationMessage
  | LayersMessage
  | GnssMessage
  | ErrorMessage

/** Simulated GNSS: any subset. A heading alone re-aims the scene ("the camera faces H° now"). */
export type SimInput = Partial<{ lat: number; lon: number }> & {
  height?: number
  /** degrees clockwise from north that the camera faces right now */
  heading?: number
  clear?: boolean
}

/** Older form of the calibration; `reset` drops the GNSS alignment. */
export interface GeoConfig {
  heading_offset?: number
  /** the antenna's position in the camera's Three.js axes (right, up, back), m */
  lever?: [number, number, number]
  reset?: boolean
}
