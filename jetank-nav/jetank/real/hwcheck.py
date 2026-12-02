"""Bring-up checks to run first when the hardware arrives. Run them on the Jetson."""
import time

from .backend import HCSR04, JetbotDrive, UdpPoseSource

_MOTOR_DUTY = 0.4
_MOTOR_PULSE_S = 0.5
_SONAR_SAMPLES = 20
_POSE_WAIT_S = 3.0


def check_sonar(hardware):
    sensor = HCSR04(hardware)
    try:
        readings = []
        for _ in range(_SONAR_SAMPLES):
            readings.append(sensor.read())
            time.sleep(0.06)
    finally:
        sensor.close()
    valid = sorted(r for r in readings if r is not None)
    if not valid:
        return False, "no echo in {} tries (check wiring and level shifter)".format(_SONAR_SAMPLES)
    return True, "{}/{} echoes, min {:.3f} m, median {:.3f} m, max {:.3f} m".format(
        len(valid), _SONAR_SAMPLES, valid[0], valid[len(valid) // 2], valid[-1])


def check_camera(hardware):
    import cv2
    capture = cv2.VideoCapture(hardware.camera_gstreamer, cv2.CAP_GSTREAMER)
    try:
        ok, frame = capture.read()
    finally:
        capture.release()
    if not ok or frame is None:
        return False, "no frame from the GStreamer pipeline"
    return True, "frame {}x{}".format(frame.shape[1], frame.shape[0])


def check_pose(hardware):
    source = UdpPoseSource(hardware)
    try:
        deadline = time.monotonic() + _POSE_WAIT_S
        count = 0
        while time.monotonic() < deadline:
            if source.read() is not None:
                count += 1
            time.sleep(0.02)
    finally:
        source.close()
    if count == 0:
        return False, "no pose packet in {:.0f} s (expected until SLAM is running)".format(_POSE_WAIT_S)
    return True, "{} pose packets in {:.0f} s".format(count, _POSE_WAIT_S)


def check_motors(hardware):
    """Pulses the tracks. Lift the robot off the ground and watch the direction."""
    drive = JetbotDrive(hardware)
    try:
        for label, left, right in (("forward", 1, 1), ("turn left", -1, 1)):
            print("  motors: {} for {} s".format(label, _MOTOR_PULSE_S))
            drive.set_wheels(left * _MOTOR_DUTY, right * _MOTOR_DUTY)
            time.sleep(_MOTOR_PULSE_S)
            drive.stop()
            time.sleep(0.5)
    finally:
        drive.close()
    return True, "pulses sent; if a direction looked wrong, flip motor_*_sign in the config"


def run_checks(cfg, include_motors):
    hardware = cfg.hardware
    checks = [("sonar", check_sonar), ("camera", check_camera), ("pose", check_pose)]
    if include_motors:
        checks.insert(0, ("motors", check_motors))
    failed = 0
    for name, check in checks:
        try:
            ok, detail = check(hardware)
        except Exception as error:  # Report every subsystem, even if one is broken.
            ok, detail = False, "{}: {}".format(type(error).__name__, error)
        failed += 0 if ok else 1
        print("[{}] {}: {}".format("PASS" if ok else "FAIL", name, detail))
    return failed
