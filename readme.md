# ext-ar

Augmented reality in the browser, driven by an external **Luxonis OAK-D** camera.

ext-ar overlays surveyed points on live video outdoors. A Python backend reads the OAK-D's
color stream and built-in IMU (**orientation**) and an RTK GNSS receiver with two antennas
(**position and heading**). It streams frames, orientations and fixes to a web page. The page
draws the video as a background and renders the survey points on top of it with a virtual
camera that follows the real one, so they appear fixed on the ground.

## Features

- Live color video from the OAK-D, shown in any modern browser
- Orientation from the OAK-D's IMU (BNO086 game rotation vector, fused on the chip)
- Position from an RTK GNSS receiver (Septentrio mosaic-H, 10 Hz), heading from its two antennas
- Virtual camera that uses the OAK-D's factory calibration (focal length, principal point),
  so 3D content lines up with the real image
- Survey points (EPSG:5387) drawn as cubes on the ground

## Architecture

```
┌──────────── OAK-D ────────────┐   ┌──── Septentrio mosaic-H ────┐
│  RGB camera   IMU (BNO086)    │   │  RTK position, 2-antenna    │
│  On-device: MJPEG encoder,    │   │  heading, 10 Hz (SBF)       │
│  undistortion, IMU fusion     │   └──────────────┬──────────────┘
└───────────────┬───────────────┘                  │ USB serial
                │ USB 3              ┌─────────────▼──────────────┐
                │                    │  Node bridge (apiws.js)    │
                │                    │  localhost:10000           │
┌───────────────▼────────────────────┴─────── Python backend ────┐
│  depthai pipeline: frames + game rotation vector → orientation │
│  geo.py: fixes + heading → survey points in the camera's world │
│  FastAPI server: static files + WebSocket                      │
└───────────────────────┬────────────────────────────────────────┘
                        │ WebSocket (frame + orientation, GNSS fixes)
┌───────────────────────▼──────── Browser ───────────┐
│  Plain JS (ES modules) + Three.js                  │
│  ├─ video frame  → background                      │
│  ├─ intrinsics   → camera projection matrix        │
│  ├─ orientation  → camera rotation                 │
│  └─ GNSS align   → survey cubes around the camera  │
└────────────────────────────────────────────────────┘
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
| Position | RTK GNSS (Septentrio mosaic-H) via a Node bridge | cm-level position and a 2-antenna heading, no drift |
| Math | `numpy` | Quaternions, frame conversions, UTM projection |
| Server | `FastAPI` + `uvicorn` (WebSocket + static files) | Small, async, one process |
| Transport | WebSocket, binary messages | Sending each frame together with its pose keeps them in sync. Can move to WebRTC (`aiortc`) later for lower bandwidth |
| Frontend | Plain JavaScript (ES modules), no build step | Simple to read and change |
| 3D rendering | [Three.js](https://threejs.org/) | Scene graph, glTF loader, custom projection matrices |
| Video decode | `<img>`/`createImageBitmap` for MJPEG, [WebCodecs](https://developer.mozilla.org/docs/Web/API/WebCodecs_API) for H.264 | Start with MJPEG, switch to H.264 if bandwidth is a problem |
| Debugging | Three.js helpers, [`lil-gui`](https://lil-gui.georgealways.com/) | Test objects, calibration board. Tune parameters live |

## Running

```bash
python -m venv .venv
.venv/bin/pip install -e .
.venv/bin/python -m backend.main
```

The GNSS bridge (`node apiws.js` in `mosaic_hc05`) must be running on `localhost:10000`.
The server runs under a supervisor that restarts it if it crashes (e.g. the camera dropping
off USB). After a restart the browser shows a notice and re-aligns with the GNSS.

Then open <http://127.0.0.1:8000>. The overlay shows fps, capture-to-display latency,
dropped frames, the GNSS fix and alignment, and the camera intrinsics.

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
- A Septentrio mosaic-H (dual antenna) streams fixes through a Node bridge
  (`node apiws.js` in `mosaic_hc05`) on `ws://localhost:10000`: a plain WebSocket, no
  Socket.IO. Each epoch is a 63-byte binary frame (10 Hz, about 650 B/s; format in
  `mosaic_hc05/js/wire.js`); rare messages are JSON text `[type, message]`, and `meta` comes
  first with the fix-type names. `backend/geo.py` decodes it with `struct` over `websockets`.
- The bridge reports `height` in **feet** (converted to m), and Septentrio's "do not use" values
  (-2e10, scaled) when there's no fix. Heading = pitch = roll = 0 means no attitude.
- Fixes arrive about 40 ms after the epoch. Each fix is
  paired with the camera pose at its GPS time of week (`time`), not at its arrival. This needs
  the host clock synced (NTP).
- Survey points (`backend/points.json`) are EPSG:5387 (Peru96 / UTM 18S) northing/easting.
  They and the fixes go into a local ENU tangent plane at the points' centroid. The projection
  (Krüger series) matches pyproj to 2 µm. Working in raw UTM grid units would be off by about
  0.1% in scale and 0.7° in heading (grid convergence) here. Peru96 is taken as equal to the
  RTK base's frame (no datum shift).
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
  cross at the exact point and the point's index. The HUD shows the fix, N/E/h, heading
  and the alignment's yaw.
- Replaying a still 10 Hz capture (RTK fixed): 5–8 mm position jitter, 0.06° yaw jitter.
- The guide line (`backend/lines.json`, same n/e format) is the points joined in file order,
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
- Options: `--gnss URL|off`, `--points PATH`, `--lines PATH`, `--heading-offset DEG` (camera heading minus
  the main→aux antenna heading), `--antenna X,Y,Z` (antenna in camera axes: right, up, back, m).
  The GUI's "survey points (GNSS)" folder sets the same live.

### 6. Content and polish
- Load glTF models, survey points with heights.
- Record and replay sessions (frames + IMU + GNSS) to test without the camera.

## Message protocol (draft)

Server → client, on connect (JSON text):
```json
{ "type": "intrinsics", "width": 1280, "height": 720,
  "fx": 1000.0, "fy": 1000.0, "cx": 640.0, "cy": 360.0 }
```

Server → client, every frame (binary): a 4-byte header length, then a JSON header, then
the JPEG bytes.
```json
{ "type": "frame", "ts": 12.345678, "seq": 1024,
  "pose": { "p": [0.0, 0.0, 0.0], "q": [0.0, 0.0, 0.0, 1.0] },
  "tracking": "orientation" }
```
`q` is the orientation as an `[x, y, z, w]` quaternion in the Three.js world frame; `p` is
always the origin (the GNSS alignment moves the content instead). `tracking` is `orientation`
(IMU sample within 30 ms of the frame), `limited` (nearest sample further away) or `lost`.

Server → client, on connect (JSON text): survey points in the geo frame (x = east,
z = -north, m, around the points' centroid).
```json
{ "type": "geo_points", "points": [ { "id": 0, "n": 8501246.73, "e": 831490.24, "x": -8.19, "z": 1.84 } ] }
```

Server → client, on connect (JSON text): the guide line, same frame, in order.
```json
{ "type": "geo_line", "points": [ { "id": 46, "n": 8501253.40, "e": 831501.17, "x": 2.88, "z": -4.60 } ] }
```

Server → client, for every GNSS epoch (JSON text). `align` maps the geo frame into the backend's
world, `B = R_y(yaw) L + t` (null until aligned):
```json
{ "type": "gnss", "fix": "RTK Fixed", "pos_ok": true, "att_ok": true, "latency": 0.49,
  "lat": -13.5384, "lon": -71.9377, "height": 3400.04, "n": 8501248.17, "e": 831491.06,
  "heading": 123.4, "pitch": 1.5,
  "align": { "yaw": 0.65, "t": [2.0, -1.5, 4.0], "u_ref": 3329.1 } }
```

Client → server (JSON text): `{ "type": "geo_config", "heading_offset": 0, "lever": [x, y, z], "reset": false }` tunes the
GNSS alignment.

## Repository layout

```
ext-ar/
├── backend/
│   ├── main.py            # FastAPI app, WebSocket endpoint
│   ├── pipeline.py        # depthai pipeline setup
│   ├── tracking.py        # IMU orientation, frame conversions
│   ├── geo.py             # GNSS bridge client, UTM ↔ lat/lon, geo ↔ camera alignment
│   ├── points.json        # survey points (EPSG:5387)
│   └── lines.json         # guide line points, joined in order
├── web/
│   ├── index.html
│   ├── main.js            # connects to the WebSocket, runs the render loop
│   ├── camera.js          # intrinsics → projection, pose → camera transform
│   ├── background.js      # video frame → background texture
│   ├── geo.js             # survey cubes, guide line, distance/heading guidance
│   └── scene.js           # test content, calibration board
├── pyproject.toml
└── readme.md
```

## Requirements

- OAK-D family camera with an IMU on a USB 3 port
- RTK GNSS receiver with two antennas (Septentrio mosaic-H) and its Node bridge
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
