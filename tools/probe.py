"""Print what the connected OAK device offers: model, sensors, IMU, calibration, VIO nodes."""
import depthai as dai

print("depthai", dai.__version__)
for info in dai.Device.getAllAvailableDevices():
    print("found:", info.getDeviceId(), info.state, info.protocol)

with dai.Device() as dev:
    print("\n== Device ==")
    print("name:", dev.getDeviceName())
    print("product:", dev.getProductName() if hasattr(dev, "getProductName") else "?")
    print("platform:", dev.getPlatformAsString())
    print("usb speed:", dev.getUsbSpeed())
    try:
        eeprom = dev.readCalibration().getEepromData()
        print("board:", eeprom.boardName, "rev", eeprom.boardRev, "product:", eeprom.productName)
    except Exception as e:
        print("eeprom:", e)

    print("\n== Cameras ==")
    for c in dev.getConnectedCameraFeatures():
        print(f"{c.socket}: {c.sensorName} {c.width}x{c.height} types={c.supportedTypes} focus={c.hasAutofocus}")
        for cfg in c.configs:
            print(f"    {cfg.width}x{cfg.height} fps {cfg.minFps:.0f}-{cfg.maxFps:.0f} {cfg.type}")

    print("\n== IMU ==")
    try:
        print("type:", dev.getConnectedIMU())
        print("firmware:", dev.getIMUFirmwareVersion())
    except Exception as e:
        print("imu:", e)

    print("\n== Calibration ==")
    calib = dev.readCalibration()
    S = dai.CameraBoardSocket
    for sock in (S.CAM_A, S.CAM_B, S.CAM_C):
        try:
            w, h = calib.getCameraIntrinsics(sock)  # probe
        except Exception:
            pass
        try:
            K = calib.getCameraIntrinsics(sock, 1280, 720)
            print(sock, "K@1280x720:", [[round(v, 2) for v in r] for r in K],
                  "hfov:", round(calib.getFov(sock), 2))
        except Exception as e:
            print(sock, "calib:", e)
    try:
        print("baseline cm:", round(calib.getBaselineDistance(), 3))
    except Exception as e:
        print("baseline:", e)
    try:
        ext = calib.getImuToCameraExtrinsics(S.CAM_A, True)
        print("IMU->CAM_A extrinsics:", [[round(v, 4) for v in r] for r in ext])
    except Exception as e:
        print("imu extrinsics:", e)

print("\n== VIO/SLAM nodes in this depthai build ==")
for n in ("BasaltVIO", "RTABMapVIO", "RTABMapSLAM", "IMU", "StereoDepth", "VideoEncoder"):
    print(f"{n}: {hasattr(dai.node, n)}")
