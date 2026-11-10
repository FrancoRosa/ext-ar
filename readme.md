# ext-ar

GNSS + augmented reality backend, driven by an external **Luxonis OAK-D** camera and a
**Septentrio** RTK receiver.

ext-ar overlays surveyed points and lines on live video outdoors. One Python backend reads the
GNSS receiver (**position and heading**, with NTRIP corrections) and the OAK-D's color stream
and built-in IMU (**orientation**). It serves the receiver's data on the same WebSocket
protocol as the old `mosaic_hc05/apiws.js` bridge, so existing GNSS UIs keep working, and an AR
stream (frames, orientations, fixes, alignment, layers) that a React app draws with the
`client/src/ext-ar` component. Points and lines arrive as JSON from the app. A **simulation**
mode takes the position from the UI instead of the receiver, so only the camera and IMU are
needed.

## Features

- Live color video from the OAK-D, shown in any modern browser
- Orientation from the OAK-D's IMU (BNO086 game rotation vector, fused on the chip)
- Position from an RTK GNSS receiver (Septentrio mosaic-H, 10 Hz), heading from its two antennas
- Virtual camera that uses the OAK-D's factory calibration (focal length, principal point),
  so 3D content lines up with the real image
- Points and lines sent as JSON (lat/lon), drawn as cubes and ribbons on the ground
- The GNSS receiver read directly (serial, Bluetooth or TCP), NTRIP corrections, and the
  apiws.js protocol on `/`, byte-compatible with `mosaic_hc05/js/wire.js`
- Simulated GNSS: a position and heading set from the UI
- The camera in a worker process: a USB drop restarts the camera only, never the GNSS side

## Architecture

```
┌──────────── OAK-D ────────────┐   ┌──── Septentrio mosaic-H / AntaRx ───┐
│  RGB camera   IMU (BNO086)    │   │  RTK position, heading, 5-10 Hz SBF │
│  On-device: MJPEG encoder,    │   └───────────┬──────────────▲──────────┘
│  undistortion, IMU fusion     │   USB serial, │ HC-05 or TCP │ RTCM
└───────────────┬───────────────┘               │              │
                │ USB 3                         │      NTRIP relay (Socket.IO)
┌───────────────▼── camera worker process ──┐   │              │
│  pipeline.py: frames + orientation        │   │              │
└───────────────┬───────────────────────────┘   │              │
┌───────────────▼───────────────────────────────▼──────────────┴───── backend ───┐
│  camera.py: runs/restarts the worker   gnss/: serial + SBF decoder + NTRIP      │
│  geo.py: layers, fixes (receiver or simulated) → alignment of layers to camera  │
│  calibration.py: camera offset from the antenna, camera height, heading offset  │
│  main.py: FastAPI on :10000 (status page) and :8080 (debug AR page)             │
│    ws /     GNSS stream, apiws.js protocol    ws /ar   AR stream                │
│    /api/layers, /api/calibration, /api/sim, /api/source, /api/status (REST)     │
└───────────────┬─────────────────────────────────────────────┬───────────────────┘
                │ ws /  (binary data/status/stats, JSON)      │ ws /ar (frame + orientation, gnss, layers)
┌───────────────▼──────── existing GNSS UI ───┐  ┌────────────▼──── React app ─────────────┐
│  unchanged (js/wire.js decoder)             │  │  client/src/ext-ar: <ArView>, useExtAr   │
└─────────────────────────────────────────────┘  │  video + Three.js layers + guidance      │
                                                 └──────────────────────────────────────────┘
```

### A note on WebXR

WebXR's `immersive-ar` mode needs the browser's own device to provide tracking (an
ARCore phone or an XR headset). A desktop browser with a USB camera plugged into a
separate Python process has no XR device, so the browser cannot start an AR session.

So ext-ar does **not** use the WebXR runtime. It uses **Three.js** and sets the camera
pose by hand from the backend's data.

## Tech stack

| Layer | Choice | Why |
|---|---|---|
| Camera SDK | [`depthai`](https://docs.luxonis.com/) (v3) | Official OAK-D SDK: color, IMU, calibration, on-device encoding |
| Orientation | BNO086 game rotation vector | Fused on the chip, steadier than any host-side filter we tried |
| Position | RTK GNSS (Septentrio mosaic-H / AntaRx-Si3), read with `pyserial`; NTRIP via `python-socketio` | cm-level position and a 2-antenna heading, no drift |
| Math | `numpy` | Quaternions, frame conversions |
| Server | `FastAPI` + `uvicorn` (WebSocket + static files) | Small, async, one process |
| Transport | WebSocket, binary messages | Sending each frame together with its pose keeps them in sync. Can move to WebRTC (`aiortc`) later for lower bandwidth |
| Frontend | React + TypeScript component (`client/`); the plain-JS page in `web/` for debugging | Drops into the existing Vite app |
| 3D rendering | [Three.js](https://threejs.org/) | Scene graph, glTF loader, custom projection matrices |
| Video decode | `<img>`/`createImageBitmap` for MJPEG, [WebCodecs](https://developer.mozilla.org/docs/Web/API/WebCodecs_API) for H.264 | Start with MJPEG, switch to H.264 if bandwidth is a problem |
| Debugging | Three.js helpers, [`lil-gui`](https://lil-gui.georgealways.com/) | Test objects, calibration board. Tune parameters live |

## Running

```bash
python -m venv .venv
.venv/bin/pip install -e .
.venv/bin/python -m backend.main                       # receiver + OAK-D, settings.json
.venv/bin/python -m backend.main --camera fake --receiver off --source sim   # no hardware at all
```

Defaults come from `settings.json` (receiver, NTRIP URL, camera, ports), overridden by
the options below. The calibration comes from `calibration.json` (see [Calibration](#calibration)).
Stop `node apiws.js` first: the backend takes its place on port 10000.

| Option | |
|---|---|
| `--receiver mosaic\|antarx\|bridge:ws://host:port\|off` | `mosaic`: searches for a "Septentrio" USB port or `/dev/rfcomm*` (HC-05); `antarx`: the AntaRx-Si3; `bridge:`: relay an apiws.js bridge running elsewhere |
| `--serial PATH` | receiver port instead of searching, also a pyserial URL, e.g. `socket://192.168.3.1:28784` |
| `--ntrip URL\|off` | Socket.IO RTCM relay, e.g. `wss://rtkflow.site/iowa` (path = namespace) |
| `--camera oak\|fake\|off` | `fake`: a test card panning ±20°, for UI work without the camera |
| `--source receiver\|sim` | where the AR position comes from at startup (switchable from the UI) |
| `--points`, `--lines PATH` | load `[{"lat","lon"}]` files at startup |
| `--camera-offset X,Y,Z`, `--camera-height M`, `--heading-offset DEG` | calibration for this run, on top of `calibration.json` |
| `--host`, `--port` | default `0.0.0.0:10000`: status page, GNSS stream, AR stream, API |
| `--debug-port` | default `8080`: the plain debug AR page (same AR stream and API); `0` disables it |

Then open:

- <http://localhost:10000>: the **status page**, in the style of `mosaic_hc05/indexws.html`.
  It shows the serial port, NTRIP, the receiver status (antenna, errors, AGC) and the parsed
  fixes on the same GNSS stream. It adds the camera (snapshot, fps, frame age, tracking,
  intrinsics, restarts), the AR source and alignment, and the calibration form with its diagram.
- <http://localhost:8080>: the plain-JS **debug AR page** (`web/`).
- the React demo (`cd client && npm install && npm run dev`, or
  `VITE_EXT_AR_URL=http://host:10000 npm run dev` when the backend is on another machine).

### Installing on another machine

`tools/bundle.sh` packs the last commit's backend files and a wheel of every dependency (the
versions `.venv` runs) into `dist/ext-ar-<commit>-py<version>-<platform>.tar.gz`, so the other
machine needs Python but no internet:

```bash
tools/bundle.sh                                                  # same Python and CPU as this machine
tools/bundle.sh --python 3.12 --platform manylinux_2_28_aarch64  # e.g. a 64-bit ARM board
tools/bundle.sh --with-calibration                               # also ship this rig's calibration.json

# on the other machine
tar xzf ext-ar-*.tar.gz && cd ext-ar-*/
./deploy/install.sh --service      # .venv from the bundled wheels; --service: a systemd unit too
.venv/bin/python -m backend.main
```

The backend runs from the bundle's folder (it finds `status/`, `web/`, `settings.json` and
`calibration.json` next to `backend/`), so it's not installed as a package. `install.sh` prints
the one-time steps that need sudo: the OAK-D's udev rule, the serial port group, and enabling the
service.

### Calibration

![Calibration: camera offset X/Y/Z from the main GNSS antenna, camera height H, heading offset θ](backend/assets/calibration.svg)

| Field | Unit | Meaning |
|---|---|---|
| `camera_offset.x` | m | camera lens centre minus the main antenna's reference point (ARP), **right** (+ when the camera is right of the antenna) |
| `camera_offset.y` | m | same, **forward** along the view direction (+ when the camera is in front of the antenna) |
| `camera_offset.z` | m | same, **up**: the height difference (+ when the camera is above the antenna, so usually negative) |
| `camera_height` | m | camera lens centre above the ground; layers are drawn on the ground this far below the camera |
| `heading_offset` | deg | camera heading minus the receiver's heading (main → aux antenna), clockwise; 0 when the baseline points where the camera looks |

Measure the offsets with the camera level. The rig is rigid, so the offset turns with the
camera. The backend saves the values to `calibration.json` and sends them to every AR client.
Other software can read or run the calibration through the API:

```bash
curl localhost:10000/api/calibration                    # current values
curl localhost:10000/api/calibration/schema             # JSON schema: titles, descriptions, units, ranges
curl localhost:10000/api/calibration/diagram.svg        # the drawing above
curl -X PUT localhost:10000/api/calibration -H 'content-type: application/json' \
     -d '{"camera_offset": {"x": 0.12, "y": 0.30, "z": -0.45}, "camera_height": 1.35}'
```

`PUT` (or `PATCH`) takes any subset: the other fields keep their values. Out-of-range or
unknown fields get a 400 that names the field, and nothing is applied. On the AR socket, send
`{"type": "calibration", ...}` with the same fields (`client.setCalibration(...)` in React).

### Layers (points and lines)

Send them over the AR socket (`{"type": "set_layers", ...}`, or `client.setLayers(...)`) or
with `PUT /api/layers`. They replace the current layers for every client. Coordinates are
`{"lat", "lon"}` (or `lng`) or `[lon, lat]` (GeoJSON order), in WGS84 degrees;
`id`, `label` and `color` are optional.

```json
{
  "points": [ { "id": "P1", "lat": -13.53838, "lon": -71.93765, "label": "pile 1", "color": "#ff8c1a" },
              { "id": "P2", "lat": -13.53840, "lon": -71.93767 } ],
  "lines":  [ { "id": "row-1", "color": "#ff2222", "points": [ { "lat": -13.538413, "lon": -71.937707 }, { "lat": -13.538411, "lon": -71.937622 } ] },
              [ [-71.93770, -13.53840], [-71.93760, -13.53842] ] ]
}
```

Bad input gets an `error` message (or HTTP 400)
naming the offending item. The local frame's origin is the first layers' centroid (or the
first fix); layers more than 5 km away start a new one.

### Simulation

With the source set to `sim` (`client.setSource('sim')`, `POST /api/source`), the receiver is
ignored for AR (its stream on `/` keeps running) and the position comes from the UI:

```js
client.sim({ lat: -13.53841, lon: -71.93766, height: 3400 })
client.sim({ heading: 90 })   // "the camera faces 90° (east) right now"
```

The position is re-sent as a 10 Hz fix. There's no antenna heading, so the heading is taken
once, when given, from the camera's orientation at that moment; from then on the IMU turns
the camera. Until a heading is given the camera is assumed to face north
(`gnss.sim.heading_assumed`). The IMU's heading drifts slowly (no magnetometer), so re-send the
heading when the layers drift sideways.

### Using it in a React app

Copy `client/src/ext-ar/` into the app (it needs `three`), or import it from this repo:

```tsx
import { ArView, useExtAr } from './ext-ar'

function ArPage() {
  const { client, snapshot } = useExtAr('http://localhost:10000')   // default: this host, port 10000
  useEffect(() => { if (snapshot.connected) client.setLayers({ points, lines }) }, [snapshot.connected])
  return <ArView client={client} cameraHeight={snapshot.calibration?.camera_height} onGuidance={(g) => setGuidance(g)} style={{ position: 'fixed', inset: 0 }} />
}
```

`snapshot` has the connection, camera status, intrinsics, the last `gnss` message (source,
fix, lat/lon, alignment), `state` (source, sim position), `calibration` and `layers`. `onGuidance` reports
about 10 times a second the distance and heading error to the nearest line, the nearest point,
or why the layers aren't placed yet. By default the line distance is measured from where the
centre of the view meets the ground; `guide={{ from: 'camera' }}` measures it from the point on the
ground under the camera instead (unchanged when the camera tilts), and `lines: (id) => ...` limits
it to some lines (e.g. a guide line, not a keepout outline). The heading error is against the
segment's direction in file order (±180°); `bothWays: true` takes whichever direction is nearer
(±90°), for a line that can be followed from either end. `client/src/App.tsx` is a complete
example with the simulation controls and a layers editor.

## Workflow

### 1. Capture and stream (no AR yet) ✅
- Build a depthai pipeline: color camera → MJPEG encoder → host.
- Serve a web page that shows the frames over a WebSocket.
- **Done when:** the browser shows live video with low latency (< 100 ms).

### 2. Calibrated virtual camera ✅
- Undistort the color stream on the device and read the intrinsics from the frame metadata.
- Send them to the browser once, when it connects. Build a Three.js projection matrix
  from `fx, fy, cx, cy`, width and height.
- Draw the video as a full-screen background. Render a test grid on top.
- **Done when:** a virtual grid placed at a known distance lines up with a printed
  checkerboard at that distance.

### 3. Orientation tracking (3-DoF) ✅
- Stream the BNO086 game rotation vector (fused on the chip) and pair each frame with the
  nearest IMU sample.
- Check the quaternion convention with `tools/imu_convention.py`, a guided pan/tilt/roll
  session that compares the rotation vector with the gyroscope and gravity.
- Convert from the OAK/OpenCV frame (x right, y down, z forward) to the Three.js frame
  (x right, y up, z backward). Apply the IMU-to-camera extrinsics.
- **Done when:** a virtual cube stays in place while the camera rotates. It will still
  drift when the camera moves sideways.

### 4–5. VIO, loop closure and plane detection (removed)
- Basalt VIO, RTAB-Map loop closure, a hybrid IMU + VIO mode, stereo-depth plane detection
  and tap-to-place were built and tested indoors (2026-10-27). Outdoors on 2026-11-05 the
  VIO diverged by about 3 km within minutes and its poses arrived 0.5–0.9 s late, while
  IMU orientation + RTK GNSS position held the survey points steady. All the VIO-based code
  was removed (Basalt VIO is in commit 5b3420c).

### 5. GNSS georeferencing ✅
- A Septentrio mosaic-H (dual antenna) streams SBF (`PVTGeodetic`, `PosCovGeodetic`,
  `AttEuler`; `INSNavGeod` on the AntaRx-Si3). The backend reads it itself (`backend/gnss/`,
  a port of the `mosaic_hc05` bridge) and keeps the fixes in SI units with missing values as
  null. At first this went through the Node bridge, which reports `height` in feet and missing
  attitude as zeros; `--receiver bridge:ws://...` still accepts that.
- Fixes arrive about 40 ms after the epoch. Each fix is
  paired with the camera pose at its GPS time of week (`time`), not at its arrival. This needs
  the host clock synced (NTP).
- Survey points (`backend/points.json`) are lat/lon. They and the fixes go into a local ENU
  tangent plane at the points' centroid, in whatever frame the RTK base is surveyed in (no
  datum shift).
- The camera stays at the origin of the backend's world and the IMU turns it at frame rate.
  Each GNSS fix sets the transform from the local ENU frame to that world (yaw +
  translation, both frames are gravity-aligned):
  - **yaw** from the dual-antenna heading against the IMU's heading, filtered over 5 s, so
    the IMU's slow heading drift is removed and the GNSS heading noise is smoothed out.
  - **translation** from each fix directly: antenna position − lever arm. GNSS *is* the
    camera position, at 10 Hz.
  - Pitch/roll stay with the IMU, which is far steadier than a GNSS baseline.
  - Without a heading (no attitude fix) the last yaw is kept; there's no alignment until the
    first heading arrives.
- Points are drawn as 30 cm cubes standing `camera height` (slider) below the camera, with a
  cross at the exact point and the point's index. The HUD shows the fix, lat/lon/h, heading
  and the alignment's yaw.
- Replaying a still 10 Hz capture (RTK fixed): 5–8 mm position jitter, 0.06° yaw jitter.
- The guide line (`backend/lines.json`, same lat/lon format) is the points joined in file order,
  drawn as a ribbon 1 ft wide and 2 in tall on the ground. Always visible at the top of the
  view, with a crosshair at the centre:
  - **distance** from where the centre of the view meets the ground to the nearest point of
    the line, in ft, with which side the line is on. If the centre doesn't meet the ground
    (aimed above the horizon), it's measured from the point under the camera.
  - **heading error** between the camera's heading (or the top of the image, when looking
    nearly straight down) and the direction of the nearest segment (file order), with which
    way to turn. The line itself takes this colour.
  - Colours: within 1 (° or ft) green, under 5 yellow, under 15 orange, otherwise red.
- The receiver details (HUD) and settings are folded into a "receiver & settings" panel.
- Far from the points' centroid the yaw noise is magnified: 0.05° is about 9 cm at 100 m.
- Points more than 1 km from the others are skipped with a warning, to catch typos.
- Options: see [Running](#running). The heading offset and the camera's position relative to
  the antenna are part of the [calibration](#calibration), which can be changed live.

### 6. Content and polish
- Load glTF models, survey points with heights.
- Record and replay sessions (frames + IMU + GNSS) to test without the camera.

## Message protocol

### `/` (and `/gnss`, `/ws`): GNSS stream, port 10000

The protocol of `mosaic_hc05/apiws.js`, documented in `backend/gnss/wire.py` and decoded by
`mosaic_hc05/js/wire.js`: `meta`, `boot`, the cached `ports`/`gps`/`ntrip`/`stats`/`data`/`status`,
and `driver` after 3 s; then `data` (63-byte binary, one per PVTGeodetic), `status` and
`stats` (binary, 1 Hz), and `ports`, `gps`, `ntrip` as JSON `[type, message]`. `data` keeps the
bridge's fields exactly (height in feet, its `hAcc`/`vAcc`). Clients that fall behind get old
`data` frames dropped. The Python decoder was checked against the JS one: identical messages
and bytes over randomized SBF streams, with corrupt blocks and noise, fed in random chunks.

### `/ar`: AR stream, both ports

Server → client, on connect (JSON text): `hello`, `camera`, `intrinsics`, `state`, `calibration`, `layers`.

```json
{ "type": "camera", "kind": "oak", "status": "ok", "session": "3f2a91c0-1" }
{ "type": "intrinsics", "width": 1280, "height": 720, "fx": 972.8, "fy": 972.8, "cx": 638.3, "cy": 360.7 }
{ "type": "state", "source": "sim", "sim": { "lat": -13.53841, "lon": -71.93766, "height": 3400, "heading": 90, "heading_assumed": false },
  "heading_offset": 0, "lever": [0, 0, 0] }
{ "type": "calibration", "camera_offset": { "x": 0.12, "y": 0.3, "z": -0.45 }, "camera_height": 1.35, "heading_offset": 0 }
{ "type": "layers", "origin": { "lat": -13.5384, "lon": -71.9377 },
  "points": [ { "id": "P1", "label": "pile 1", "lat": -13.53838, "lon": -71.93765, "x": 1.88, "z": -3.0 } ],
  "lines": [ { "id": "row-1", "points": [ { "lat": ..., "lon": ..., "x": ..., "z": ... } ] } ] }
```

`x`/`z` are in the geo frame (x = east, z = -north, m, around `origin`). `camera.session`
changes whenever the camera restarts (a new IMU world with an arbitrary heading): drop the
alignment then. `camera`, `state`, `calibration` and `layers` are sent again whenever they
change. `state.lever` is the antenna's position in the camera's Three.js axes (right, up, back),
derived from `calibration.camera_offset`.

Server → client, every frame (binary): a 4-byte big-endian header length, a JSON header, the
JPEG bytes.
```json
{ "type": "frame", "seq": 1024, "ts": 12.345678, "wall": 1794189233.912,
  "pose": { "p": [0, 0, 0], "q": [0, 0, 0, 1] }, "tracking": "orientation", "imu_dt": 0.002 }
```
`q` is the camera orientation as an `[x, y, z, w]` quaternion in the backend's Three.js world;
`p` is always the origin (the GNSS alignment moves the content instead). `tracking` is
`orientation` (IMU sample within 30 ms of the frame), `limited` or `lost`.

Server → client, for every fix of the active source (JSON text). `align` maps the geo frame
into the backend's world, `B = R_y(yaw) L + t` (null until aligned):
```json
{ "type": "gnss", "source": "receiver", "fix": "RTX fixed amb", "pos_ok": true, "att_ok": true,
  "latency": 0.05, "wall": 1794189233.9, "hAcc": 0.014, "vAcc": 0.02,
  "lat": -13.5384, "lon": -71.9377, "height": 3400.04,
  "heading": 123.4, "pitch": 1.5,
  "align": { "yaw": 0.65, "t": [2.0, -1.5, 4.0], "u_ref": 3329.1 } }
```
Here `height` is in metres and `hAcc`/`vAcc` are 1σ horizontal/vertical accuracy in metres
(from PosCovGeodetic). With the `sim` source, `fix` is `"Simulated"` and there's a
`"sim": { "heading", "heading_assumed" }` field.

Client → server (JSON text); errors come back as `{ "type": "error", "request", "message" }`:
```json
{ "type": "set_layers", "points": [...], "lines": [...] }
{ "type": "set_source", "source": "sim" }
{ "type": "sim", "lat": -13.5384, "lon": -71.9377, "height": 3400, "heading": 90 }
{ "type": "calibration", "camera_offset": { "z": -0.45 }, "camera_height": 1.35, "heading_offset": 0 }
{ "type": "geo_config", "reset": true }
```
`geo_config` also still takes `heading_offset` and `lever`, the older form of the calibration.

### REST API, both ports

| | |
|---|---|
| `GET`/`PUT /api/layers` | points and lines |
| `GET`/`PUT`/`PATCH /api/calibration` | calibration; `/schema` and `/diagram.svg` alongside |
| `GET /api/status` | camera (fps, frame age, tracking, restarts, intrinsics), AR source, last fix, alignment, calibration, client counts |
| `GET /api/state` | source, simulation, camera, calibration, last fixes |
| `GET /api/camera/frame.jpg` | the latest camera frame (503 until there is one) |
| `POST /api/source`, `POST /api/sim` | position source, simulated position |

## Repository layout

```
ext-ar/
├── backend/
│   ├── main.py            # FastAPI apps (:10000, :8080): GNSS and AR WebSockets, REST API, options
│   ├── calibration.py     # camera offset / height / heading offset: schema, validation, calibration.json
│   ├── camera.py          # camera worker process (OAK-D or fake), restarted when it dies
│   ├── pipeline.py        # depthai pipeline setup
│   ├── tracking.py        # IMU orientation, frame conversions
│   ├── geo.py             # layers, lat/lon → local frame, simulated GNSS, geo ↔ camera alignment
│   ├── gnss/
│   │   ├── hub.py         # receiver source, NTRIP, apiws-compatible broadcast, bridge relay
│   │   ├── receiver.py    # serial port search, reading, reconnects
│   │   ├── sbf.py         # SBF framer and decoder (port of mosaic_decoder.js)
│   │   ├── wire.py        # apiws.js binary wire format
│   │   └── ntrip.py       # Socket.IO RTCM relay client
│   ├── assets/testcard.jpg   # the fake camera's image
│   ├── assets/calibration.svg  # the calibration diagram
│   ├── points.json        # survey points (lat/lon), --points
│   └── lines.json         # guide line points, joined in order, --lines
├── client/                # React + TS (Vite): the ext-ar component and a demo app
│   └── src/ext-ar/        # copy into the React app: client, renderer, overlay, <ArView>
├── status/                # status page on :10000 (js/wire.js copied from mosaic_hc05)
├── web/                   # plain-JS debug page on :8080 (calibration board, test objects)
├── settings.json          # defaults for the backend options
├── calibration.json       # saved calibration (written by the backend)
├── pyproject.toml
└── readme.md
```

## Requirements

- OAK-D family camera with an IMU on a USB 3 port
- RTK GNSS receiver with two antennas (Septentrio mosaic-H, or an AntaRx-Si3); optional with `--source sim`
- Python 3.10+ and `depthai` 3.x (tested with 3.11.0 on Python 3.14)
- A Chromium- or Firefox-based browser (WebCodecs is needed only for the H.264 path)

## Verified hardware

Checked with `tools/probe.py` and `tools/live_check.py`:

| Item | Value |
|---|---|
| Device | OAK-D (RVC2 / Myriad X), board rev R1M0E1, USB 3 SuperSpeed |
| Color camera (CAM_A) | Sony IMX378, 12 MP, autofocus, 1080p up to 60 fps |
| Stereo pair (CAM_B/C) | 2× OmniVision OV9282 global shutter mono, 1280×800, 7.5 cm baseline |
| IMU | Bosch BNO086, firmware 3.9.9: on-chip sensor fusion (rotation vectors) |
| Color intrinsics @1280×720 (undistorted stream) | fx = fy = 972.8, cx = 638.3, cy = 360.7, FOV 66.7° × 40.6° |
| Measured rates | color 30 fps, IMU ~190 Hz |

Notes:
- `ROTATION_VECTOR` and `GAME_ROTATION_VECTOR` can't be enabled together. Use
  `GAME_ROTATION_VECTOR` (gyro + accel, no magnetometer) for 3-DoF AR. The magnetometer
  reported an accuracy of ±π rad when it wasn't calibrated, and indoor magnetic fields make
  it unreliable.
- Take intrinsics from the frame's own metadata (`frame.getTransformation().getIntrinsicMatrix()`),
  not from `readCalibration().getCameraIntrinsics(sock, w, h)`. The 16:9 stream is cropped and
  scaled from the 4:3 sensor. The calibration call doesn't account for that and gives
  fx = 1027.5 instead of 972.8 (about 5.6% off).
- The color lens distortion is roughly 1.5% at the image corners (about 10 px at 720p).
  Requesting the stream with `enableUndistortion=True` removes it on the device at no fps cost,
  so the browser can use a plain pinhole projection.
- The game rotation vector's x/y axes are rotated 180° about Z relative to the accelerometer
  and gyro axes: negate x and y of the quaternion's vector part. It maps IMU to world (not
  inverted). Checked with `tools/imu_convention.py`: gravity error 2.3°, gyro error 2.8°/s.
  The guess I made from still data alone was wrong, because still data can't tell these
  conventions apart.
- The IMU-to-color-camera extrinsics include a 90° rotation about Z.
