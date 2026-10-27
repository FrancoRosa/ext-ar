"""Optional VIO calibration: measure the IMU noise and test whether it reduces BasaltVIO drift.

Put the camera on a stable surface (not handheld, ideally not a wobbly tripod), pointed at a
textured part of the room, and leave it still for the whole run.

  1. Noise: records the calibrated accelerometer/gyroscope while still and computes their noise
     density (per-sample std / sqrt(rate)), the unit Basalt's accel/gyro noise settings use.
  2. A/B drift test: runs BasaltVIO alternately with its default noise settings and with the
     measured ones, and compares how far the pose drifts while the camera is still.

Results go to calibration/vio_noise.json. The app does not use them yet. If the measured
settings drift clearly less, apply them in backend/pipeline.py with
vio.setAccelNoiseStd(...) / vio.setGyroNoiseStd(...).

Note: depthai 3.11's BasaltVIO takes *variances* in setAccelNoiseStd/setGyroNoiseStd (it
square-roots them, see src/basalt/BasaltVIO.cpp), so the json stores both. Its
setAccelBias/setGyroBias look wrong in 3.11 (they skip the bias terms), so they aren't used;
Basalt estimates the biases online anyway.

Run (with the server stopped):  .venv/bin/python tools/vio_calibrate.py [--noise-seconds 30] [--ab-seconds 20] [--rounds 2]
"""
import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import depthai as dai
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from backend.tracking import PoseTracker  # noqa: E402
from imu_convention import B, DIM, G, R, X, Y, wait_for_enter  # noqa: E402

OUT = ROOT / "calibration" / "vio_noise.json"
IMU_RATE = 200
WARMUP = 5  # s of VIO start-up excluded from the drift numbers
S = dai.IMUSensor
SENSORS = [S.ACCELEROMETER_CALIBRATED, S.GYROSCOPE_CALIBRATED]


def measure_noise(seconds):
    with dai.Pipeline() as p:
        imu = p.create(dai.node.IMU)
        imu.enableIMUSensor(SENSORS, IMU_RATE)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        q = imu.out.createOutputQueue(maxSize=100, blocking=False)
        p.start()
        rows, t0 = [], time.time()
        while (el := time.time() - t0) < seconds:
            while (m := q.tryGet()) is not None:
                for pk in m.packets:
                    a, g = pk.acceleroMeter, pk.gyroscope
                    rows.append((g.getTimestamp().total_seconds(), a.x, a.y, a.z, g.x, g.y, g.z))
            print(f"\r  recording IMU noise… {seconds - el:4.0f} s left ", end="", flush=True)
            time.sleep(0.002)
    print()
    d = np.unique(np.array(rows), axis=0)
    rate = len(d) / (d[-1, 0] - d[0, 0])
    acc, gyr = d[:, 1:4], d[:, 4:7]
    # remove slow trends (bias drift / tiny tilt changes) before taking the white-noise std
    k = int(rate)  # 1 s moving average
    detrend = lambda x: x[k:-k] - np.array([np.convolve(c, np.ones(2 * k + 1) / (2 * k + 1), "valid") for c in x.T]).T[:len(x) - 2 * k]
    acc_std, gyr_std = detrend(acc).std(axis=0), detrend(gyr).std(axis=0)
    acc_density, gyr_density = acc_std / np.sqrt(rate), gyr_std / np.sqrt(rate)
    motion = np.degrees(np.linalg.norm(gyr, axis=1)).max()
    return {
        "rate_hz": rate,
        "accel_std": acc_std.tolist(), "gyro_std": gyr_std.tolist(),
        "accel_noise_density": acc_density.tolist(), "gyro_noise_density": gyr_density.tolist(),
        "accel_noise_variance": (acc_density ** 2).tolist(), "gyro_noise_variance": (gyr_density ** 2).tolist(),
        "gyro_bias": gyr.mean(axis=0).tolist(),
        "max_rotation_rate_deg_s": motion,
    }


def vio_drift(seconds, noise=None):
    """Run BasaltVIO with the camera still; return drift (cm) and jitter (mm) of the color camera."""
    with dai.Pipeline() as p:
        left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        imu = p.create(dai.node.IMU)
        imu.enableIMUSensor(SENSORS, IMU_RATE)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        vio = p.create(dai.node.BasaltVIO)
        if noise:
            vio.setAccelNoiseStd(noise["accel_noise_variance"])
            vio.setGyroNoiseStd(noise["gyro_noise_variance"])
        left.requestOutput((640, 400), fps=60).link(vio.left)
        right.requestOutput((640, 400), fps=60).link(vio.right)
        imu.out.link(vio.imu)
        q = vio.transform.createOutputQueue(maxSize=100, blocking=False)
        calib = p.getDefaultDevice().readCalibration()
        tr = PoseTracker(np.eye(4), np.array(calib.getCameraExtrinsics(dai.CameraBoardSocket.CAM_A,
                                                                        dai.CameraBoardSocket.CAM_B)))
        p.start()
        P, n, t0 = [], 0, time.time()
        while (el := time.time() - t0) < seconds + WARMUP:
            while (m := q.tryGet()) is not None:
                if el > WARMUP:
                    n += 1
                    t, r = m.getTranslation(), m.getQuaternion()
                    P.append(tr.camera_pose_vio([t.x, t.y, t.z], [r.qx, r.qy, r.qz, r.qw])[0])
            time.sleep(0.002)
    P = np.array(P)
    return {
        "drift_cm": float(np.linalg.norm(P[-1] - P[0]) * 100),
        "max_excursion_cm": float(np.linalg.norm(P - P[0], axis=1).max() * 100),
        "jitter_mm": float(np.std(P - np.linspace(P[0], P[-1], len(P)), axis=0).mean() * 1000),
        "poses_per_s": n / seconds,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--noise-seconds", type=float, default=30)
    ap.add_argument("--ab-seconds", type=float, default=20)
    ap.add_argument("--rounds", type=int, default=2)
    args = ap.parse_args()
    total = args.noise_seconds + args.rounds * 2 * (args.ab_seconds + WARMUP + 3)

    print(f"{B}Optional VIO calibration{X}  (about {total / 60:.0f} min)")
    print("Put the camera on a stable surface, pointed at a textured part of the room.")
    print("Don't touch it until the end.")
    wait_for_enter()

    print(f"\n{B}1. IMU noise{X}")
    noise = measure_noise(args.noise_seconds)
    if noise["max_rotation_rate_deg_s"] > 5:
        print(f"  {Y}the camera moved (up to {noise['max_rotation_rate_deg_s']:.0f}°/s) — results may be off{X}")
    fmt = lambda v, f="{:.2e}": " ".join(f.format(x) for x in v)
    print(f"  rate {noise['rate_hz']:.0f} Hz")
    print(f"  accel noise density {fmt(noise['accel_noise_density'])}  m/s²/√Hz")
    print(f"  gyro  noise density {fmt(noise['gyro_noise_density'])}  rad/s/√Hz")
    print(f"  gyro bias           {fmt(np.degrees(noise['gyro_bias']), '{:+.3f}')}  °/s")

    print(f"\n{B}2. A/B drift test{X} (default vs measured noise, {args.rounds} rounds each, camera still)")
    runs = {"default": [], "measured": []}
    for r in range(args.rounds):
        for name in ("default", "measured"):
            print(f"  round {r + 1}/{args.rounds} {name:8}… ", end="", flush=True)
            res = vio_drift(args.ab_seconds, noise if name == "measured" else None)
            runs[name].append(res)
            print(f"drift {res['drift_cm']:5.1f} cm, max {res['max_excursion_cm']:5.1f} cm, "
                  f"jitter {res['jitter_mm']:4.1f} mm, {res['poses_per_s']:.0f} poses/s")

    summary = {k: {m: float(np.mean([x[m] for x in v])) for m in v[0]} for k, v in runs.items()}
    better = summary["measured"]["drift_cm"] < 0.7 * summary["default"]["drift_cm"]
    print(f"\n{B}Result{X}")
    for k, s in summary.items():
        print(f"  {k:8} mean drift {s['drift_cm']:5.1f} cm / {args.ab_seconds:.0f} s, jitter {s['jitter_mm']:4.1f} mm")
    if better:
        print(f"  {G}measured noise drifts clearly less: worth applying in backend/pipeline.py{X}")
    else:
        print(f"  {R if summary['measured']['drift_cm'] > summary['default']['drift_cm'] else Y}"
              f"no clear improvement: keep the defaults{X}")

    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps({
        "date": datetime.now().isoformat(timespec="seconds"),
        "noise": noise, "ab_seconds": args.ab_seconds, "runs": runs, "summary": summary,
        "recommend_measured": bool(better),
    }, indent=2) + "\n")
    print(f"\n{DIM}saved {OUT.relative_to(ROOT)}{X}")


if __name__ == "__main__":
    main()
