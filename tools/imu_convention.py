"""Guided IMU check: works out how the BNO086 game rotation vector maps onto the camera.

It walks you through camera moves one at a time (HOLD, PAN, TILT, ROLL). Move at your own
pace, hold the camera in the asked position and press ENTER; the IMU is recorded throughout.
Then it checks three things:

  1. Extrinsics: the gyroscope, rotated into the camera frame, must spin around the right
     camera axis for each move (pan -> y, tilt -> x, roll -> z).
  2. Rotation vector convention: for every candidate (axis order, signs, inverted or not),
     gravity must point straight up and the rotation rate must match the gyroscope.
  3. Full chain: with the best candidate, the Three.js camera must yaw on PAN, pitch on TILT
     and roll on ROLL, in the right direction, without touching the other two angles.

The report is printed and also saved to tools/imu_report.txt (raw data: tools/imu_record.npz).

Run (with the server stopped):  .venv/bin/python tools/imu_convention.py
"""
import itertools
import sys
import threading
import time
from pathlib import Path

import depthai as dai
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backend import tracking  # noqa: E402
from backend.tracking import F_CG, M_TW, quat_to_mat  # noqa: E402

REPORT = ROOT / "tools" / "imu_report.txt"
RECORD = ROOT / "tools" / "imu_record.npz"
TTY = sys.stdout.isatty()

B, DIM, R, G, Y, C, X = (("\033[1m", "\033[2m", "\033[31m", "\033[32m", "\033[33m", "\033[36m", "\033[0m")
                         if TTY else ("",) * 7)

ICONS = {
    "hold": r"""
          ┌─────────┐
          │  ( ◉ )  │      HOLD STILL
          └────┬────┘      camera level, facing straight ahead
               ┴
""",
    "pan": r"""
                ▲ vertical axis
          ┌─────┼───┐
     ◄──  │  ( ◉ )  │  ──►     PAN
          └─────┼───┘          turn left/right in place
               ┴               like shaking your head "no"
""",
    "tilt": r"""
               ▲
          ┌─────────┐
     ─────│  ( ◉ )  │─────     TILT
          └─────────┘          aim up/down in place
               ▼               like nodding "yes"
""",
    "roll": r"""
             ↻     ↺
          ┌─────────┐
          │  ( ◉ )──┼──── lens axis      ROLL (dutch angle)
          └─────────┘                    rotate around the lens axis
                                         like a steering wheel
""",
}

# (phase, where to put the camera before pressing ENTER, expected sign of the move into it)
# The samples between two ENTER presses form one segment. Signs follow the camera frame:
# pan right, tilt up and roll clockwise (seen from behind the camera) are +.
SCRIPT = [
    ("hold", "Hold the camera LEVEL, facing straight ahead", 0),
    ("pan", "→  PAN RIGHT about 45° and hold it there", +1),
    ("pan", "←  PAN back LEFT to the center and hold it there", -1),
    ("tilt", "▲  TILT UP about 30° and hold it there", +1),
    ("tilt", "▼  TILT back DOWN to level and hold it there", -1),
    ("roll", "↻  ROLL CLOCKWISE about 30° (as seen from behind the camera) and hold it there", +1),
    ("roll", "↺  ROLL back to level and hold it there", -1),
]
CAM_AXIS = {"pan": 1, "tilt": 0, "roll": 2}  # camera axis (OpenCV: x right, y down, z forward)
AXIS_NAME = "xyz"


def wait_for_enter():
    if sys.stdin.isatty():  # drop keys pressed before the prompt, so a double ENTER can't skip a step
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    try:
        input(f"     {DIM}press ENTER when the camera is in position…{X} ")
    except EOFError:  # no interactive stdin (e.g. run through a pipe): give 5 s instead
        print("(no keyboard input, continuing in 5 s)")
        time.sleep(5)


def record():
    with dai.Pipeline() as p:
        imu = p.create(dai.node.IMU)
        imu.enableIMUSensor([dai.IMUSensor.GAME_ROTATION_VECTOR, dai.IMUSensor.ACCELEROMETER_CALIBRATED,
                             dai.IMUSensor.GYROSCOPE_CALIBRATED], 100)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        q = imu.out.createOutputQueue(maxSize=100, blocking=False)
        R_CI = np.array(p.getDefaultDevice().readCalibration()
                        .getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A, True))[:3, :3]
        p.start()

        # Read the IMU in the background while the main thread waits for ENTER.
        rows, state = [], {"idx": 0, "run": True}

        def reader():
            while state["run"]:
                m = q.tryGet()
                if m is None:
                    time.sleep(0.001)
                    continue
                for pk in m.packets:
                    a, g, r = pk.acceleroMeter, pk.gyroscope, pk.rotationVector
                    rows.append((r.getTimestamp().total_seconds(), state["idx"], r.i, r.j, r.k, r.real,
                                 a.x, a.y, a.z, g.x, g.y, g.z))

        th = threading.Thread(target=reader, daemon=True)
        th.start()
        print("starting the IMU…", end="", flush=True)
        while len(rows) < 50:  # the BNO086 takes a few seconds before it streams
            time.sleep(0.05)
        print(" ready\n")

        print(f"{B}Guided IMU check{X} — no rush: move to each position, hold it, then press ENTER.")
        print("Keep the camera in one spot: only rotate it, don't slide it (no TRACK/DOLLY moves).")
        for idx, (phase, label, sign) in enumerate(SCRIPT):
            if idx == 0 or SCRIPT[idx - 1][0] != phase:
                print(C + ICONS[phase] + X)
            state["idx"] = idx
            print(f"  {B}{G if sign else Y}[{idx + 1}/{len(SCRIPT)}]  {label}{X}")
            wait_for_enter()
        time.sleep(0.2)  # let the last samples arrive
        state["run"] = False
        th.join()
    print()
    d = np.array(rows)
    np.savez(RECORD, data=d, R_CI=R_CI)
    return d, R_CI


def rv_matrix(qv, order, sign, transpose):
    v = np.asarray(qv[:3])[list(order)] * sign
    M = quat_to_mat(*v, qv[3])
    return M.T if transpose else M


def euler_yxz(M):
    """Three.js 'YXZ' Euler (yaw, pitch, roll) in degrees."""
    return np.degrees([np.arctan2(M[0, 2], M[2, 2]), np.arcsin(-np.clip(M[1, 2], -1, 1)),
                       np.arctan2(M[1, 0], M[1, 1])])


def analyse(d, R_CI):
    out = []
    say = out.append
    t, seg, Q, A, Gy = d[:, 0], d[:, 1].astype(int), d[:, 2:6], d[:, 6:9], d[:, 9:12]
    dt = np.diff(t, prepend=t[0])

    # 1. extrinsics: integrate gyro (in camera frame) over each signed segment
    say(f"{B}1. Gyroscope in the camera frame (checks the IMU->camera extrinsics){X}")
    say("   segment                          rotation about camera x / y / z (deg)   verdict")
    ok_ext = True
    for idx, (phase, label, sign) in enumerate(SCRIPT):
        if sign == 0:
            continue
        m = seg == idx
        ang = np.degrees((Gy[m] * dt[m, None]).sum(axis=0) @ R_CI.T)
        if not m.any():
            say(f"   {label[:32]:<32} {R}no data recorded{X}")
            ok_ext = False
            continue
        ax = CAM_AXIS[phase]
        dominant = int(np.argmax(np.abs(ang)))
        good = dominant == ax and np.sign(ang[ax]) == sign and abs(ang[ax]) > 10
        ok_ext &= good
        verdict = f"{G}ok{X}" if good else f"{R}expected {'+' if sign > 0 else '-'}{AXIS_NAME[ax]}{X}"
        if abs(ang).max() < 10:
            verdict = f"{Y}too little motion{X}"
        say(f"   {label[:32]:<32} {ang[0]:7.1f} {ang[1]:7.1f} {ang[2]:7.1f}        {verdict}")
    say("")

    # 2. rotation vector convention
    still = np.linalg.norm(Gy, axis=1) < 0.2
    results = []
    for order in itertools.permutations(range(3)):
        for sign in itertools.product((1, -1), repeat=3):
            for transpose in (False, True):
                Rs = np.array([rv_matrix(qv, order, sign, transpose) for qv in Q])
                up = np.einsum("nij,nj->ni", Rs, A)[still]
                grav = np.degrees(np.arccos(np.clip(up[:, 2] / np.linalg.norm(up, axis=1), -1, 1))).mean()
                D = np.einsum("nji,njk->nik", Rs[:-1], Rs[1:])  # R_k^T R_k+1
                w = np.stack([D[:, 2, 1] - D[:, 1, 2], D[:, 0, 2] - D[:, 2, 0], D[:, 1, 0] - D[:, 0, 1]], 1) / 2
                h = np.diff(t)
                # only while rotating: when still, every candidate trivially matches
                good = (h > 0) & (h < 0.05) & (np.linalg.norm(Gy[:-1], axis=1) > 0.1)
                gyro = np.degrees(np.mean(np.linalg.norm(w[good] / h[good, None] - Gy[:-1][good], axis=1))) if good.any() else 1e9
                results.append((grav / 2 + gyro, grav, gyro, order, sign, transpose))
    results.sort(key=lambda r: r[0])
    say(f"{B}2. Rotation vector convention (lower is better){X}")
    say("   gravity err | gyro err   | order     | signs        | inverted")
    for _, grav, gyro, order, sign, tr in results[:5]:
        gyro_s = f"{gyro:6.2f}°/s" if gyro < 1e8 else "   n/a  "
        say(f"     {grav:6.2f}°   | {gyro_s} | {order} | {str(sign):12} | {tr}")
    best = results[0]
    current = (tuple(tracking.RV_ORDER), tuple(tracking.RV_SIGN), tracking.RV_TRANSPOSE)
    say("")

    # 3. full chain with the best candidate
    _, _, _, order, sign, tr = best
    R_IC = R_CI.T
    eul = np.array([euler_yxz(M_TW @ rv_matrix(qv, order, sign, tr) @ R_IC @ F_CG) for qv in Q])
    eul[:, 0] = np.degrees(np.unwrap(np.radians(eul[:, 0])))
    eul[:, 2] = np.degrees(np.unwrap(np.radians(eul[:, 2])))
    # Three.js signs: pan right -> yaw -, tilt up -> pitch +, roll clockwise -> roll -
    expect = {"pan": (0, -1), "tilt": (1, +1), "roll": (2, -1)}
    say(f"{B}3. Resulting Three.js camera with the best convention{X}")
    say("   segment                          Δyaw    Δpitch   Δroll    verdict")
    ok_chain = True
    for idx, (phase, label, s) in enumerate(SCRIPT):
        if s == 0:
            continue
        m = np.where(seg == idx)[0]
        if len(m) < 2:
            say(f"   {label[:32]:<32} {R}no data recorded{X}")
            ok_chain = False
            continue
        delta = eul[m[-1]] - eul[m[0]]
        k, ks = expect[phase]
        others = [abs(delta[j]) for j in range(3) if j != k]
        good = np.sign(delta[k]) == ks * s and abs(delta[k]) > 10 and max(others) < 0.35 * abs(delta[k])
        ok_chain &= good
        say(f"   {label[:32]:<32} {delta[0]:6.1f}  {delta[1]:6.1f}  {delta[2]:6.1f}    "
            + (f"{G}ok{X}" if good else f"{R}check{X}"))
    say("")

    say(f"{B}Result{X}")
    say(f"   best:    RV_ORDER = {order}  RV_SIGN = {sign}  RV_TRANSPOSE = {tr}")
    say(f"   current: RV_ORDER = {current[0]}  RV_SIGN = {current[1]}  RV_TRANSPOSE = {current[2]}")
    # Different constants can describe the same rotation (and the world yaw is arbitrary),
    # so compare the rotations themselves: equivalent if R_cur R_best^T is one fixed yaw.
    E = np.array([rv_matrix(qv, *current) @ rv_matrix(qv, order, sign, tr).T for qv in Q])
    same = np.allclose(E, E[0], atol=1e-3) and np.allclose(E[0][2], [0, 0, 1], atol=1e-3)
    if same:
        say(f"   {G}backend/tracking.py already uses the best convention.{X}")
    else:
        say(f"   {Y}update backend/tracking.py to the best convention.{X}")
    say(f"   extrinsics check: {'ok' if ok_ext else 'PROBLEM'}   full chain check: {'ok' if ok_chain else 'PROBLEM'}")
    return out


def main():
    d, R_CI = record()
    lines = analyse(d, R_CI)
    print("\n".join(lines))
    import re
    REPORT.write_text("\n".join(re.sub(r"\033\[[0-9;]*m", "", s) for s in lines) + "\n")
    print(f"\n{DIM}saved {REPORT.relative_to(ROOT)} and {RECORD.relative_to(ROOT)}{X}")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--analyse":  # re-run the analysis on the last recording
        z = np.load(RECORD)
        print("\n".join(analyse(z["data"], z["R_CI"])))
    else:
        main()
