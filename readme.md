# ext-ar

Augmented reality in the browser, driven by an external **Luxonis OAK-D** camera.

ext-ar turns an OAK-D into an AR tracking device. A Python backend reads the camera's
color stream, stereo depth and built-in IMU, estimates the camera's **6-DoF pose**
(orientation + position) and streams frames and poses to a web page. The page draws the
video as a background and renders simple 3D content on top of it with a virtual camera
that follows the real one, so virtual objects appear fixed in the room.

The idea is similar to the WebXR `immersive-ar` session you get on a phone, but the
tracking comes from an external USB camera instead of the device running the browser.

## Features

- Live color video from the OAK-D, shown in any modern browser
- Orientation tracking (3-DoF) from the on-board IMU
- Position tracking (6-DoF) through visual-inertial odometry (VIO) using the stereo
  cameras + IMU
- Virtual camera that uses the OAK-D's factory calibration (focal length, principal point),
  so 3D content lines up with the real image
- Floor/table plane detection from the depth map, for placing objects on real surfaces
- Simple 3D primitives and glTF models as AR content

## Architecture

```
┌────────────────────── OAK-D ───────────────────────┐
│  RGB camera   Stereo pair (L/R)   IMU (accel/gyro) │
│  On-device: MJPEG/H.264 encoder, stereo depth      │
└───────────────────────┬────────────────────────────┘
                        │ USB 3
┌───────────────────────▼──────── Python backend ────┐
│  depthai pipeline                                  │
│  ├─ frames (encoded)                               │
│  ├─ IMU samples ──┐                                │
│  ├─ stereo frames ┴─► VIO ──► pose (R, t), timestamp│
│  ├─ depth ──────────► plane detection              │
│  └─ calibration ────► intrinsics                   │
│  FastAPI server: static files + WebSocket          │
└───────────────────────┬────────────────────────────┘
                        │ WebSocket (frame + pose per message)
┌───────────────────────▼──────── Browser ───────────┐
│  Plain JS (ES modules) + Three.js                  │
│  ├─ video frame  → background texture              │
│  ├─ intrinsics   → camera projection matrix        │
│  ├─ pose         → camera world transform          │
│  └─ scene        → AR objects, anchors, planes     │
└────────────────────────────────────────────────────┘
```

### A note on WebXR

WebXR's `immersive-ar` mode needs the browser's own device to provide tracking (an
ARCore phone or an XR headset). A desktop browser with a USB camera plugged into a
separate Python process has no XR device, so the browser cannot start an AR session.

So ext-ar does **not** use the WebXR runtime. It uses **Three.js** and sets the camera
pose by hand from the backend's data. We still copy WebXR's ideas (reference spaces,
per-frame viewer pose, anchors, hit-testing against planes) so the frontend code feels
familiar. It could later be wrapped behind a WebXR-like API if needed.

## Tech stack

| Layer | Choice | Why |
|---|---|---|
| Camera SDK | [`depthai`](https://docs.luxonis.com/) (v3) | Official OAK-D SDK: color, stereo, depth, IMU, calibration, on-device encoding |
| Pose tracking | DepthAI v3 VIO/SLAM nodes (Basalt VIO, RTAB-Map) | Built for OAK cameras. Fallbacks: OpenVINS, ORB-SLAM3 |
| Orientation fallback | [`ahrs`](https://github.com/Mayitzin/ahrs) (Madgwick/Mahony) | Host-side IMU fusion for models whose IMU (BMI270) has no on-chip fusion |
| Math | `numpy`, `scipy.spatial.transform` | Quaternions, frame conversions, plane fitting (RANSAC) |
| Server | `FastAPI` + `uvicorn` (WebSocket + static files) | Small, async, one process |
| Transport | WebSocket, binary messages | Sending each frame together with its pose keeps them in sync. Can move to WebRTC (`aiortc`) later for lower bandwidth |
| Frontend | Plain JavaScript (ES modules), no build step | Simple to read and change |
| 3D rendering | [Three.js](https://threejs.org/) | Scene graph, glTF loader, custom projection matrices |
| Video decode | `<img>`/`createImageBitmap` for MJPEG, [WebCodecs](https://developer.mozilla.org/docs/Web/API/WebCodecs_API) for H.264 | Start with MJPEG, switch to H.264 if bandwidth is a problem |
| Debugging | Three.js helpers, [`lil-gui`](https://lil-gui.georgealways.com/) | Show axes, trajectory and planes. Tune parameters live |

## Running

```bash
python -m venv .venv
.venv/bin/pip install -e .
.venv/bin/python -m backend.main          # 6-DoF (BasaltVIO)
.venv/bin/python -m backend.main --imu    # 3-DoF (IMU orientation only)
```

Then open <http://127.0.0.1:8000>. The overlay shows fps, capture-to-display latency,
dropped frames and the camera intrinsics.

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

### 4. Position tracking (6-DoF) ✅
- Feed the stereo frames (640×400 @ 60 fps) and the calibrated IMU into `BasaltVIO`.
- Timestamp each pose with its `passthrough` frame. The transforms themselves carry none.
- Hold each color frame until the VIO pose after it arrives (at most 80 ms), then interpolate
  the pose at the frame's exact capture time.
- Check frames, directions and scale with `tools/vio_check.py`, a guided session with
  pan/tilt/roll and measured truck/dolly moves.
- **Done when:** you can walk around a virtual object and it stays fixed in the room.
  Verified on 2026-10-27: frames correct (0.7° residual), truck 30.0 cm for 30 cm,
  dolly 23.4 cm for 30 cm (hand-measured), and all rotations in the right direction.

### 4b. VIO calibration (optional, later)
- `tools/vio_calibrate.py` measures the IMU noise with the camera resting still. It then
  runs an A/B drift test of BasaltVIO with the default noise settings vs the measured ones,
  and saves `calibration/vio_noise.json`. The app doesn't use the result yet. Apply it in
  `backend/pipeline.py` only if the measured settings drift clearly less.
- Notes from the step 4 run: the camera ended about 33 cm from where it started after
  4.6 min, and PEDESTAL measured poorly. Both may be down to the tripod rather than the VIO.
  PEDESTAL is skipped in `tools/vio_check.py` (`SKIP`) until there's a steadier rig.

### 5. Understanding the scene
- Turn depth into a point cloud and fit a ground plane with RANSAC. Send the planes to the
  browser.
- Add hit-testing: click on the video → ray → plane intersection → place an anchor.
- Optional: use the depth map to hide virtual objects behind real ones (occlusion).

### 6. Content and polish
- Load glTF models, add lighting that roughly matches the room, add shadows on detected
  planes.
- Record and replay sessions (frames + IMU + poses) to test without the camera.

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
  "tracking": "ok" }
```
`p` is the position in meters and `q` is the orientation as an `[x, y, z, w]` quaternion,
both already in the Three.js world frame. `tracking` is `ok` (VIO pose interpolated at
the frame time), `limited` (VIO late; nearest pose), `orientation` (3-DoF `--imu` mode) or
`lost`.

Server → client, when the scene changes (JSON text):
```json
{ "type": "planes", "planes": [ { "id": 1, "normal": [0, 1, 0], "d": 0.0,
  "polygon": [[x, z], ...] } ] }
```

## Planned repository layout

```
ext-ar/
├── backend/
│   ├── main.py            # FastAPI app, WebSocket endpoint
│   ├── pipeline.py        # depthai pipeline setup
│   ├── tracking.py        # VIO / IMU fusion, frame conversions
│   ├── planes.py          # depth → point cloud → RANSAC planes
│   └── recorder.py        # record/replay sessions
├── web/
│   ├── index.html
│   ├── main.js            # connects to the WebSocket, runs the render loop
│   ├── camera.js          # intrinsics → projection, pose → camera transform
│   ├── background.js      # video frame → background texture
│   └── scene.js           # AR content, anchors, hit-testing
├── pyproject.toml
└── readme.md
```

## Requirements

- OAK-D family camera with an IMU on a USB 3 port
- Python 3.10+ and `depthai` 3.x (tested with 3.11.0 on Python 3.14)
- A Chromium- or Firefox-based browser (WebCodecs is needed only for the H.264 path)

## Verified hardware

Checked with `tools/probe.py`, `tools/live_check.py` and `tools/vio_check.py`:

| Item | Value |
|---|---|
| Device | OAK-D (RVC2 / Myriad X), board rev R1M0E1, USB 3 SuperSpeed |
| Color camera (CAM_A) | Sony IMX378, 12 MP, autofocus, 1080p up to 60 fps |
| Stereo pair (CAM_B/C) | 2× OmniVision OV9282 global shutter mono, 1280×800, 7.5 cm baseline |
| IMU | Bosch BNO086, firmware 3.9.9: on-chip sensor fusion (rotation vectors) |
| Color intrinsics @1280×720 (undistorted stream) | fx = fy = 972.8, cx = 638.3, cy = 360.7, FOV 66.7° × 40.6° |
| Measured rates | color 30 fps, depth 30 fps (640×400), IMU ~190 Hz |
| VIO | `dai.node.BasaltVIO` runs on the host, ~60 poses/s from 640×400 stereo @ 60 fps + raw IMU |
| Also available | `RTABMapVIO`, `RTABMapSLAM`, `StereoDepth`, `VideoEncoder` |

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
- `*_RAW` accel/gyro axes are rotated 90° about Z from the `*_CALIBRATED` axes, and the
  factory IMU extrinsics refer to the calibrated axes. Luxonis' Basalt example feeds RAW. On
  this unit that makes Basalt's IMU and cameras disagree (a 90° roll error), so ext-ar feeds
  CALIBRATED. Raw data rotated into the calibrated axes behaves the same as calibrated.
- `BasaltVIO` (3.11) outputs the **left stereo camera** pose in FLU axes (x forward,
  y left, z up) in a z-up world (see `src/basalt/BasaltVIO.cpp`), not the IMU's pose. The
  transforms have no timestamp, so pair them one-to-one with `passthrough` frames.
  A pose is ready about 25 ms after capture.
- With accel/gyro enabled, the BNO086 stops updating the game rotation vector, so the
  3-DoF fallback only works in `--imu` mode.
- VIO while still: 2–11 mm jitter, 1–7 cm drift over 10–13 s, varying from run to run.
  Still to be tuned. Apply them before
  using IMU orientation for the virtual camera.

## Open questions

- Is VIO accuracy on the host good enough, or is full SLAM (loop closure, saved maps)
  needed?
- Single viewer on localhost, or several clients on the network (WebRTC would then be the
  better choice)?
