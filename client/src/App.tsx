// Demo of the ext-ar client: the AR view with guidance, the simulation controls and a layers
// editor. Everything AR-specific is in ./ext-ar; this file is only the page around it.

import { useCallback, useEffect, useState } from 'react'
import { ArView, useExtAr, type ArRenderer, type ArStats, type Guidance, type LayersInput } from './ext-ar'

const BACKEND = import.meta.env.VITE_EXT_AR_URL as string | undefined // default: this host, port 10000
const FT = 0.3048

// guidance colours: within 1 green, under 5 yellow, under 15 orange, else red (deg or ft)
const band = (v: number) => (v <= 1 ? 'green' : v < 5 ? 'yellow' : v < 15 ? 'orange' : 'red')
const BAND_HEX = { green: '#22dd55', yellow: '#ffdd22', orange: '#ff8c1a', red: '#ff2222' }

/** A few points and a line a few metres around a position, along `heading`. */
function exampleLayers(lat: number, lon: number, heading: number): LayersInput {
  const mPerDegLat = 111_320, mPerDegLon = 111_320 * Math.cos((lat * Math.PI) / 180)
  const at = (fwd: number, right: number) => {
    const h = (heading * Math.PI) / 180
    const north = fwd * Math.cos(h) - right * Math.sin(h)
    const east = fwd * Math.sin(h) + right * Math.cos(h)
    return { lat: lat + north / mPerDegLat, lon: lon + east / mPerDegLon }
  }
  return {
    points: [3, 6, 9, 12].map((d, i) => ({ id: `P${i + 1}`, ...at(d, 1.5) })),
    lines: [{ id: 'row-1', color: '#ff2222', points: [at(1, 0), at(8, 0), at(15, 2)] }],
  }
}

export default function App() {
  const { client, snapshot: s } = useExtAr(BACKEND)
  const [guidance, setGuidance] = useState<Guidance | null>(null)
  const [stats, setStats] = useState<ArStats | null>(null)
  const [renderer, setRenderer] = useState<ArRenderer | null>(null)
  const [height, setHeight] = useState(1.0)  // follows the backend's calibration
  const [sim, setSim] = useState({ lat: '', lon: '', height: '', heading: 0 })
  const [layersText, setLayersText] = useState('')
  const [panel, setPanel] = useState(true)

  // fill the sim form from the backend once (e.g. after a reload)
  useEffect(() => {
    const p = s.state?.sim
    if (p?.lat !== undefined && sim.lat === '')
      setSim({ lat: String(p.lat), lon: String(p.lon), height: String(p.height ?? ''), heading: p.heading ?? 0 })
  }, [s.state, sim.lat])

  const savedHeight = s.calibration?.camera_height
  useEffect(() => {
    if (savedHeight !== undefined) setHeight(savedHeight)
  }, [savedHeight])

  // colour the guided line by how far off it is
  const line = guidance?.line
  useEffect(() => {
    if (line && renderer) renderer.setLineColor(line.lineId, BAND_HEX[band(Math.abs(line.angle))])
  }, [line, renderer])

  const sendSim = useCallback((extra: object = {}) => {
    const lat = parseFloat(sim.lat), lon = parseFloat(sim.lon), h = parseFloat(sim.height)
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return
    client.sim({ lat, lon, ...(Number.isFinite(h) ? { height: h } : {}), ...extra })
  }, [client, sim])

  const useReceiverFix = () => {
    const g = s.gnss
    if (g?.source === 'receiver' && g.pos_ok && g.lat !== undefined)
      setSim({ ...sim, lat: g.lat.toFixed(8), lon: g.lon!.toFixed(8), height: g.height!.toFixed(2) })
  }

  const sendLayers = () => {
    try {
      client.setLayers(JSON.parse(layersText) as LayersInput)
    } catch (e) {
      alert(`Invalid JSON: ${(e as Error).message}`)
    }
  }

  const source = s.state?.source ?? 'receiver'
  const g = s.gnss

  return (
    <div className="app">
      <ArView client={client} cameraHeight={height} onGuidance={setGuidance} onStats={setStats} onReady={setRenderer}
        className="ar">
        <div className="crosshair" />
      </ArView>

      <div className="guidance">{guidanceBoxes(guidance)}</div>

      <div className="panel">
        <button className="toggle" onClick={() => setPanel(!panel)}>{panel ? '▾' : '▸'} ext-ar</button>
        {panel && (
          <div className="body">
            <section>
              <div>backend <b className={s.connected ? 'ok' : 'bad'}>{s.connected ? 'connected' : 'disconnected'}</b>
                {' '}· camera <b>{s.camera ? `${s.camera.kind} ${s.camera.status}` : '-'}</b></div>
              {stats && <div className="dim">{stats.fps} fps · {stats.latencyMs.toFixed(0)} ms · {stats.tracking} ·
                yaw {stats.yaw.toFixed(1)}° pitch {stats.pitch.toFixed(1)}°</div>}
              <div>gnss {g ? <>
                <b>{g.source}</b> {g.fix}{g.pos_ok && <> · {g.lat!.toFixed(7)}, {g.lon!.toFixed(7)}</>}
                {g.att_ok && <> · hdg {g.heading!.toFixed(1)}°</>}
                {' '}· {g.align ? <span className="ok">aligned</span> : <span className="bad">not aligned</span>}
              </> : '-'}</div>
            </section>

            <section>
              <label>position source{' '}
                <select value={source} onChange={(e) => client.setSource(e.target.value as 'receiver' | 'sim')}>
                  <option value="receiver">GNSS receiver</option>
                  <option value="sim">simulated</option>
                </select>
              </label>
              <label>camera height {height.toFixed(2)} m
                <input type="range" min={0} max={3} step={0.01} value={height} onChange={(e) => setHeight(+e.target.value)}
                  onPointerUp={() => client.setCalibration({ camera_height: height })}
                  onKeyUp={() => client.setCalibration({ camera_height: height })} />
              </label>
              <button onClick={() => renderer?.recenter()}>recenter</button>
              {source === 'receiver' && <button onClick={() => client.geoConfig({ reset: true })}>reset alignment</button>}
            </section>

            {source === 'sim' && (
              <section>
                <div className="title">simulated GNSS</div>
                <div className="row">
                  <input placeholder="lat" value={sim.lat} onChange={(e) => setSim({ ...sim, lat: e.target.value })} />
                  <input placeholder="lon" value={sim.lon} onChange={(e) => setSim({ ...sim, lon: e.target.value })} />
                  <input placeholder="height m" value={sim.height} onChange={(e) => setSim({ ...sim, height: e.target.value })} />
                </div>
                <div className="row">
                  <button onClick={() => sendSim()}>set position</button>
                  <button onClick={useReceiverFix} disabled={!s.gnss}>from receiver</button>
                </div>
                <label>camera faces {sim.heading.toFixed(0)}° (from north)
                  <input type="range" min={0} max={359} step={1} value={sim.heading}
                    onChange={(e) => setSim({ ...sim, heading: +e.target.value })}
                    onPointerUp={() => client.sim({ heading: sim.heading })}
                    onKeyUp={() => client.sim({ heading: sim.heading })} />
                </label>
                {g?.sim?.heading_assumed && <div className="warn">heading not set: assuming the camera faces north</div>}
              </section>
            )}

            <section>
              <div className="title">layers ({s.layers?.points.length ?? 0} points, {s.layers?.lines.length ?? 0} lines)</div>
              <textarea rows={6} value={layersText} spellCheck={false}
                placeholder='{"points": [{"id": "P1", "lat": ..., "lon": ...}], "lines": [{"id": "L1", "points": [...]}]}'
                onChange={(e) => setLayersText(e.target.value)} />
              <div className="row">
                <button onClick={sendLayers}>send</button>
                <button onClick={() => {
                  const p = g?.pos_ok ? g : null
                  const lat = p?.lat ?? parseFloat(sim.lat), lon = p?.lon ?? parseFloat(sim.lon)
                  if (Number.isFinite(lat) && Number.isFinite(lon))
                    setLayersText(JSON.stringify(exampleLayers(lat, lon, source === 'sim' ? sim.heading : g?.heading ?? 0), null, 1))
                }}>example here</button>
                <button onClick={() => setLayersText(JSON.stringify({ points: s.layers?.points, lines: s.layers?.lines }, null, 1))}>
                  current</button>
              </div>
              {s.lastError && <div className="bad">{s.lastError.message}</div>}
            </section>
          </div>
        )}
      </div>
    </div>
  )
}

function guidanceBoxes(gd: Guidance | null) {
  if (!gd || gd.status !== 'ok') return <div className="box idle">{gd?.status === 'aligning' ? 'aligning…' : '–'}
    <small>{gd?.reason}</small></div>
  const out = []
  if (gd.line) {
    const ft = gd.line.dist / FT
    const b = band(ft)
    const where = gd.line.hit ? '' : 'aim the centre at the ground'
    out.push(<div key="d" className={`box ${b}`}>
      {b === 'green' ? `on the line · ${ft.toFixed(1)} ft` : `${gd.line.side === 'left' ? '←' : '→'} ${ft.toFixed(1)} ft ${gd.line.side}`}
      <small>{where || `line ${gd.line.lineId} · segment ${gd.line.segment + 1}`}</small></div>)
    const deg = Math.abs(gd.line.angle)
    out.push(<div key="a" className={`box ${band(deg)}`}>
      {band(deg) === 'green' ? `aligned · ${deg.toFixed(1)}°` : `${gd.line.angle > 0 ? '↶ turn left' : 'turn right ↷'} ${deg.toFixed(1)}°`}
    </div>)
  }
  if (gd.point) {
    const ft = gd.point.dist / FT
    out.push(<div key="p" className={`box ${band(ft)}`}>
      {gd.point.label ?? gd.point.id} · {ft.toFixed(1)} ft
      <small>{Math.abs(gd.point.bearing) < 10 ? 'ahead' : gd.point.bearing > 0 ? `${gd.point.bearing.toFixed(0)}° left` : `${(-gd.point.bearing).toFixed(0)}° right`}</small>
    </div>)
  }
  return out.length ? out : <div className="box idle">no layers<small>send points or lines</small></div>
}
