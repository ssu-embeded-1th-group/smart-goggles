"""Collect and persist an AK8963 calibration for the assembled goggles."""

import argparse
import json
import math
from pathlib import Path
import tempfile
import time


CALIBRATION_PATH = Path(__file__).with_name("compass_calibration.json")
FORWARD_AXES = {"X": 1, "Y": 2, "Z": 3, "-X": -1, "-Y": -2, "-Z": -3}


def apply_calibration(bridge, calibration):
    declination = calibration["declination"]
    if not bridge.call(
        "set_mag_calibration",
        *calibration["offset"], *calibration["scale"],
        361.0 if declination is None else declination,
        FORWARD_AXES[calibration["forward_axis"]],
    ):
        raise RuntimeError("The MCU rejected the compass calibration.")


def fit_calibration(samples, declination, forward_axis):
    if len(samples) < 60:
        raise ValueError("Too few fresh compass samples. Repeat while rotating the goggles on all three axes.")
    limits = []
    for axis in zip(*samples):
        ordered = sorted(axis)
        trim = len(ordered) // 50
        limits.append((ordered[trim], ordered[-trim - 1]))
    radii = [(high - low) / 2 for low, high in limits]
    if min(radii) < 10.0 or max(radii) > 100.0 or max(radii) / min(radii) > 3.0:
        raise ValueError(f"Insufficient three-axis rotation or magnetic interference (radii in µT: {radii}).")
    radius = sum(radii) / len(radii)
    return {
        "offset": [(low + high) / 2 for low, high in limits],
        "scale": [radius / measured for measured in radii],
        "declination": declination,
        "forward_axis": forward_axis,
    }


def collect_samples(bridge):
    if not bridge.call("set_mag_calibrating", True):
        raise RuntimeError("The AK8963 is not initialized.")
    samples = []
    seen = set()
    try:
        print("Rotate the assembled goggles slowly around all three axes for 30 seconds.", flush=True)
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            payload = bridge.call("read_mag")
            if payload:
                stamp, *axis = payload.split(",")
                if stamp not in seen:
                    seen.add(stamp)
                    samples.append(tuple(map(float, axis)))
            time.sleep(0.12)
    finally:
        bridge.call("set_mag_calibrating", False)
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--declination", type=float, help="Local east-positive magnetic declination in degrees")
    parser.add_argument("--forward-axis", choices=FORWARD_AXES, help="IMU axis pointing in the viewing direction")
    parser.add_argument("--keep-samples", action="store_true", help="Update heading settings using the saved calibration")
    args = parser.parse_args()
    if args.declination is not None and (not math.isfinite(args.declination) or abs(args.declination) > 180):
        parser.error("declination must be between -180 and 180 degrees")

    from arduino.app_utils import Bridge

    saved = json.loads(CALIBRATION_PATH.read_text()) if CALIBRATION_PATH.exists() else {}
    declination = saved.get("declination") if args.declination is None else args.declination
    forward_axis = args.forward_axis or saved.get("forward_axis", "X")
    if args.keep_samples:
        if not saved:
            parser.error("no saved compass calibration")
        calibration = {**saved, "declination": declination, "forward_axis": forward_axis}
    else:
        calibration = fit_calibration(collect_samples(Bridge), declination, forward_axis)

    with tempfile.NamedTemporaryFile(mode="w", dir=CALIBRATION_PATH.parent, delete=False) as output:
        pending = Path(output.name)
        json.dump(calibration, output, indent=2, allow_nan=False)
        output.write("\n")
    try:
        apply_calibration(Bridge, calibration)
        pending.replace(CALIBRATION_PATH)
    finally:
        pending.unlink(missing_ok=True)
    print(f"Saved {CALIBRATION_PATH}: {calibration}")


if __name__ == "__main__":
    main()
