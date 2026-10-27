"""Run IMU + color + stereo depth for a few seconds and report measured rates."""
import time
import depthai as dai

with dai.Pipeline() as p:
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor([dai.IMUSensor.ROTATION_VECTOR, 
                         dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)

    cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
    rgb = cam.requestOutput((1280, 720), dai.ImgFrame.Type.NV12, fps=30)
    left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
    stereo = p.create(dai.node.StereoDepth)
    left.requestOutput((640, 400), fps=30).link(stereo.left)
    right.requestOutput((640, 400), fps=30).link(stereo.right)

    q_imu = imu.out.createOutputQueue(maxSize=50, blocking=False)
    q_rgb = rgb.createOutputQueue(maxSize=4, blocking=False)
    q_depth = stereo.depth.createOutputQueue(maxSize=4, blocking=False)
    p.start()

    n = {"imu": 0, "rgb": 0, "depth": 0}
    last_rv = last_frame = last_depth = None
    t0 = time.time()
    while time.time() - t0 < 5:
        while (m := q_imu.tryGet()) is not None:
            for pkt in m.packets:
                n["imu"] += 1
                last_rv = pkt.rotationVector
        if (f := q_rgb.tryGet()) is not None:
            n["rgb"] += 1; last_frame = f
        if (d := q_depth.tryGet()) is not None:
            n["depth"] += 1; last_depth = d
        time.sleep(0.001)
    dt = time.time() - t0
    print({k: f"{v / dt:.1f}/s" for k, v in n.items()})
    if last_rv:
        print(f"rotation vector q=({last_rv.i:.3f},{last_rv.j:.3f},{last_rv.k:.3f},{last_rv.real:.3f}) acc={last_rv.rotationVectorAccuracy:.3f}rad")
    if last_frame:
        print("rgb frame", last_frame.getWidth(), "x", last_frame.getHeight())
    if last_depth:
        a = last_depth.getFrame(); v = a[a > 0]
        print("depth", a.shape, f"valid {v.size / a.size:.0%}", f"median {int(sorted(v.tolist())[v.size // 2]) if v.size else 0} mm")
