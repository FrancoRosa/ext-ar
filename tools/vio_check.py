"""Guided VIO check: works out what frame BasaltVIO's poses are in, and how accurate they are.

Move at your own pace, hold the camera in each asked position and press ENTER. Have a ruler
or tape measure at hand for the TRUCK / DOLLY moves. It checks:

  1. Frames: BasaltVIO reports the left camera (FLU axes). Converted to the IMU, its angular
     rate must match the gyroscope (the fitted residual rotation should be ~0°).
  2. World frame: gravity, rotated into the VIO world, must point up (+Z).
  3. Translation: TRUCK/DOLLY must move the color camera along its own x / z by the distance
     you moved it. (PEDESTAL is skipped for now, see SKIP.)
  4. Drift and jitter while holding still.

The report is printed and saved to tools/vio_report.txt (raw data: tools/vio_record.npz).

Run (with the server stopped):  .venv/bin/python tools/vio_check.py
Re-run the analysis only:       .venv/bin/python tools/vio_check.py --analyse
"""
import re
import sys
import threading
import time
from pathlib import Path

import depthai as dai
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
from backend.tracking import A_FC, quat_to_mat  # noqa: E402
from imu_convention import B, C, DIM, G, ICONS, R, X, Y, wait_for_enter  # noqa: E402

REPORT = ROOT / "tools" / "vio_report.txt"
RECORD = ROOT / "tools" / "vio_record.npz"
DIST = {"truck": 30, "pedestal": 20, "dolly": 30}  # cm asked for

ICONS = dict(ICONS)
ICONS.update({
    "truck": r"""
          ┌─────────┐
          │  ( ◉ )  │   ════►     TRUCK
          └─────────┘             slide sideways, keep facing ahead
         ◄═══ ruler ═══►          (don't turn it)
""",
    "pedestal": r"""
               ▲
               ║          PEDESTAL
          ┌─────────┐     raise straight up, keep facing ahead
          │  ( ◉ )  │     (don't tilt it)
          └─────────┘
               ║
               ▼
""",
    "dolly": r"""
          ┌─────────┐
          │  ( ◉ )  │ ═══► toward the scene     DOLLY
          └─────────┘                           push straight forward
                                                (don't turn it)
""",
})

# (phase, where to put the camera before pressing ENTER, sign of the move into it)
SCRIPT = [
    ("hold", "Hold the camera LEVEL, facing the room — keep it still for ~5 s", 0),
    ("pan", "→  PAN RIGHT about 45° and hold it there", +1),
    ("pan", "←  PAN back LEFT to the center and hold it there", -1),
    ("tilt", "▲  TILT UP about 30° and hold it there", +1),
    ("tilt", "▼  TILT back DOWN to level and hold it there", -1),
    ("roll", "↻  ROLL CLOCKWISE about 30° (as seen from behind the camera) and hold it there", +1),
    ("roll", "↺  ROLL back to level and hold it there", -1),
    ("truck", f"→  TRUCK RIGHT {DIST['truck']} cm (measure it) and hold it there", +1),
    ("truck", "←  TRUCK back LEFT to the start and hold it there", -1),
    ("pedestal", f"▲  PEDESTAL UP {DIST['pedestal']} cm (measure it) and hold it there", +1),
    ("pedestal", "▼  PEDESTAL back DOWN to the start and hold it there", -1),
    ("dolly", f"↑  DOLLY FORWARD {DIST['dolly']} cm toward the scene (measure it) and hold it there", +1),
    ("dolly", "↓  DOLLY back to the start and hold it there", -1),
]
# Moves left out for now (their segments stay in SCRIPT so saved recordings keep their indices).
# PEDESTAL is hard to do cleanly by hand and gave poor results; revisit with a better check.
SKIP = {"pedestal"}
# expected axis of the color camera (OpenCV: x right, y down, z forward) and its sign for the + move
ROT_AXIS = {"pan": (1, +1), "tilt": (0, +1), "roll": (2, +1)}
MOVE_AXIS = {"truck": (0, +1), "pedestal": (1, -1), "dolly": (2, +1)}


def record():
    with dai.Pipeline() as p:
        left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        imu = p.create(dai.node.IMU)
        imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_CALIBRATED, dai.IMUSensor.GYROSCOPE_CALIBRATED], 200)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        vio = p.create(dai.node.BasaltVIO)
        left.requestOutput((640, 400), fps=60).link(vio.left)
        right.requestOutput((640, 400), fps=60).link(vio.right)
        imu.out.link(vio.imu)
        q_vio = vio.transform.createOutputQueue(maxSize=200, blocking=False)
        # Transforms carry no timestamp; the passthrough (left frame the pose was computed from)
        # does, and the two come out one-to-one, so pair them in order.
        q_pass = vio.passthrough.createOutputQueue(maxSize=200, blocking=False)
        q_imu = imu.out.createOutputQueue(maxSize=200, blocking=False)
        calib = p.getDefaultDevice().readCalibration()
        S = dai.CameraBoardSocket
        ext = {"T_CI": np.array(calib.getImuToCameraExtrinsics(S.CAM_A, True)),
               "T_LI": np.array(calib.getImuToCameraExtrinsics(S.CAM_B, True)),
               "T_LC": np.array(calib.getCameraExtrinsics(S.CAM_A, S.CAM_B))}
        p.start()

        poses, imus, state = [], [], {"idx": 0, "run": True}
        pending, stamps = [], []

        def reader():
            while state["run"]:
                busy = False
                while (m := q_vio.tryGet()) is not None:
                    busy = True
                    pending.append(m)
                while (f := q_pass.tryGet()) is not None:
                    busy = True
                    stamps.append(f.getTimestamp().total_seconds())
                while pending and stamps:
                    m, ts = pending.pop(0), stamps.pop(0)
                    t, r = m.getTranslation(), m.getQuaternion()
                    poses.append((ts, state["idx"], t.x, t.y, t.z, r.qx, r.qy, r.qz, r.qw))
                while (m := q_imu.tryGet()) is not None:
                    busy = True
                    for pk in m.packets:
                        a, g = pk.acceleroMeter, pk.gyroscope
                        imus.append((g.getTimestamp().total_seconds(), state["idx"],
                                     a.x, a.y, a.z, g.x, g.y, g.z))
                if not busy:
                    time.sleep(0.001)

        th = threading.Thread(target=reader, daemon=True)
        th.start()
        print("starting VIO…", end="", flush=True)
        while len(poses) < 60:
            time.sleep(0.05)
        print(" ready\n")
        print(f"{B}Guided VIO check{X} — no rush: move to each position, hold it, then press ENTER.")
        print("Keep the camera pointed at a textured part of the room the whole time.")
        steps = [(i, s) for i, s in enumerate(SCRIPT) if s[0] not in SKIP]
        for n, (idx, (phase, label, sign)) in enumerate(steps):
            if n == 0 or steps[n - 1][1][0] != phase:
                print(C + ICONS[phase] + X)
            state["idx"] = idx
            print(f"  {B}{G if sign else Y}[{n + 1}/{len(steps)}]  {label}{X}")
            wait_for_enter()
        time.sleep(0.2)
        state["run"] = False
        th.join()
    print()
    P, I = np.array(poses), np.array(imus)
    np.savez(RECORD, poses=P, imu=I, **ext)
    return P, I, ext


def log_so3(M):
    """Rotation matrix -> rotation vector."""
    c = np.clip((np.trace(M) - 1) / 2, -1, 1)
    th = np.arccos(c)
    v = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    return v / 2 if th < 1e-6 else v * th / (2 * np.sin(th))


def kabsch(src, dst):
    """Rotation Rm minimising sum ||dst - Rm src||^2."""
    U, _, Vt = np.linalg.svd(src.T @ dst)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


def analyse(P, I, ext):
    out = []
    say = out.append
    tp, sp, pos = P[:, 0], P[:, 1].astype(int), P[:, 2:5]
    R_WL = np.array([quat_to_mat(*q) @ A_FC for q in P[:, 5:9]])  # left camera, OpenCV axes
    R_LI = ext["T_LI"][:3, :3]
    R_LC, t_LC = ext["T_LC"][:3, :3], ext["T_LC"][:3, 3] / 100
    Rv = R_WL @ R_LI                                               # IMU orientation from VIO
    pos = pos + np.einsum("nij,j->ni", R_WL, t_LC)                 # color camera position
    ti, si, acc, gyr = I[:, 0], I[:, 1].astype(int), I[:, 2:5], I[:, 5:8]
    say(f"{len(P)} VIO poses ({len(P) / (tp[-1] - tp[0]):.0f}/s), {len(I)} IMU samples over {tp[-1] - tp[0]:.0f} s\n")

    # 1. body frame: VIO body rate vs gyro
    w_vio, w_imu = [], []
    for k in range(len(P) - 1):
        dt = tp[k + 1] - tp[k]
        if not 0 < dt < 0.05:
            continue
        m = (ti >= tp[k]) & (ti < tp[k + 1])
        if not m.any():
            continue
        g = gyr[m].mean(axis=0)
        if np.linalg.norm(g) < 0.2:
            continue
        w_vio.append(log_so3(Rv[k].T @ Rv[k + 1]) / dt)
        w_imu.append(g)
    w_vio, w_imu = np.array(w_vio), np.array(w_imu)
    say(f"{B}1. VIO (converted to the IMU) angular rate vs gyroscope{X}")
    if len(w_vio) < 20:
        say(f"   {R}not enough rotation recorded{X}")
        Rm = np.eye(3)
    else:
        Rm = kabsch(w_imu, w_vio)  # w_body = Rm w_imu
        err = np.degrees(np.linalg.norm(w_vio - w_imu @ Rm.T, axis=1).mean())
        ang = np.degrees(np.linalg.norm(log_so3(Rm)))
        say(f"   residual rotation {ang:.1f}° (should be ~0), rate error after fit {err:.1f}°/s  "
            + (f"{G}ok{X}" if ang < 5 else f"{R}frames disagree{X}"))
    say("")

    # 2. world frame: gravity in the VIO world, and drift while still
    say(f"{B}2. World frame and stillness (step 1, holding still){X}")
    hold = sp == 0
    a0 = acc[si == 0].mean(axis=0)
    up = Rv[hold][-1] @ a0
    say(f"   gravity reaction in VIO world: {np.round(up / np.linalg.norm(up), 3)}"
        f"  -> {np.degrees(np.arccos(abs(up[2]) / np.linalg.norm(up))):.1f}° from the Z axis")
    ph = pos[hold]
    if len(ph) > 30:
        ph = ph[len(ph) // 3:]  # skip the start-up
        drift = np.linalg.norm(ph[-1] - ph[0]) * 100
        jitter = np.std(ph - np.linspace(ph[0], ph[-1], len(ph)), axis=0).mean() * 1000
        say(f"   drift {drift:.1f} cm over {tp[hold][-1] - tp[hold][len(tp[hold]) // 3]:.1f} s, jitter {jitter:.1f} mm")
    say("")

    # 3. rotations and translations in the color camera frame
    R_WC = R_WL @ R_LC  # color camera, OpenCV axes
    say(f"{B}3. Moves seen in the color camera frame{X}")
    say("   segment                                   x       y       z      verdict")
    ok = True
    for idx, (phase, label, sign) in enumerate(SCRIPT):
        if sign == 0 or phase in SKIP:
            continue
        m = np.where(sp == idx)[0]
        if len(m) < 2:
            say(f"   {label[:40]:<40} {R}no data{X}")
            ok = False
            continue
        R0, R1 = R_WC[m[0]], R_WC[m[-1]]
        if phase in ROT_AXIS:
            v = np.degrees(log_so3(R0.T @ R1))
            ax, s = ROT_AXIS[phase]
            unit = "°"
            good = int(np.argmax(abs(v))) == ax and np.sign(v[ax]) == s * sign and abs(v[ax]) > 10
        else:
            v = R0.T @ (pos[m[-1]] - pos[m[0]]) * 100
            ax, s = MOVE_AXIS[phase]
            unit = "cm"
            good = int(np.argmax(abs(v))) == ax and np.sign(v[ax]) == s * sign and abs(v[ax]) > 5
        ok &= good
        verdict = f"{G}ok{X}" if good else f"{R}check{X}"
        if phase in MOVE_AXIS:
            verdict += f"  ({abs(v[ax]):.1f} cm of {DIST[phase]} asked)" if sign > 0 else ""
        say(f"   {label[:40]:<40} {v[0]:6.1f}  {v[1]:6.1f}  {v[2]:6.1f} {unit:<2}  {verdict}")
    say("")

    # 4. loop closure: every "back" move returns to the start
    end = pos[sp == len(SCRIPT) - 1]
    if len(end):
        say(f"{B}4. Return to start{X}")
        say(f"   final position vs start: {np.linalg.norm(end[-1] - pos[hold][-1]) * 100:.1f} cm "
            "(you returned the camera by hand, so a few cm is normal)")
        say("")

    say(f"{B}Result{X}")
    frames_ok = np.degrees(np.linalg.norm(log_so3(Rm))) < 5
    say(f"   frames check: {'ok' if frames_ok else 'PROBLEM'};  moves check: {'ok' if ok else 'PROBLEM'}")
    return out


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--analyse":
        z = np.load(RECORD)
        P, I, ext = z["poses"], z["imu"], {k: z[k] for k in ("T_CI", "T_LI", "T_LC")}
    else:
        P, I, ext = record()
    lines = analyse(P, I, ext)
    print("\n".join(lines))
    REPORT.write_text("\n".join(re.sub(r"\033\[[0-9;]*m", "", s) for s in lines) + "\n")
    print(f"\n{DIM}saved {REPORT.relative_to(ROOT)}{X}")


if __name__ == "__main__":
    main()
