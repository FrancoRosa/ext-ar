"""Run the host-side BasaltVIO node for a few seconds and print the pose stream."""
import time
import depthai as dai

with dai.Pipeline() as p:
    left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)

    vio = p.create(dai.node.BasaltVIO)
    left.requestOutput((640, 400), fps=60).link(vio.left)
    right.requestOutput((640, 400), fps=60).link(vio.right)
    imu.out.link(vio.imu)
    q = vio.transform.createOutputQueue(maxSize=10, blocking=False)
    p.start()

    n, t0, last = 0, time.time(), None
    while time.time() - t0 < 8:
        if (m := q.tryGet()) is not None:
            n += 1; last = m
        time.sleep(0.001)
    print(f"poses: {n / (time.time() - t0):.1f}/s")
    if last:
        t, r = last.getTranslation(), last.getQuaternion()
        print(f"t=({t.x:.3f},{t.y:.3f},{t.z:.3f}) m  q=({r.qx:.3f},{r.qy:.3f},{r.qz:.3f},{r.qw:.3f})")
