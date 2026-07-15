"""
Simple Conveyor-Belt Sorting System (Simulation)

Pipeline:
Arrival Sensor -> Camera Trigger -> Barcode Read -> Package Tracking
-> Sorting Switch -> Air-Jet Actuator -> Bin

This script simulates a common warehouse pattern where a photo-eye sensor
triggers one camera decode event. The "sensor" is implemented as motion
detection in a narrow ROI.

Requirements:
    pip install opencv-python pyzbar numpy
"""

import time
import platform
from dataclasses import dataclass
from typing import Dict, Optional

import cv2
import numpy as np
from pyzbar import pyzbar


# --------------------------------------------------------
# CONFIG
# --------------------------------------------------------
CAMERA_INDEX = 0
CAMERA_INDEX_CANDIDATES = [CAMERA_INDEX, 1, 2, 3, 4]
BELT_SPEED_CM_S = 20.0
CAMERA_TO_BIN_DISTANCE_CM = 60.0

BIN_MAP: Dict[str, str] = {
    "SKU-A": "Bin 1",
    "SKU-B": "Bin 2",
    "SKU-C": "Bin 3",
}
DEFAULT_BIN = "Reject Bin"

# Arrival sensor (simulated photo-eye) settings
SENSOR_ROI = (0.40, 0.0, 0.60, 1.0)  # x1, y1, x2, y2 in frame fractions
SENSOR_DIFF_THRESHOLD = 18.0
SENSOR_CLEAR_FRAMES = 5


# --------------------------------------------------------
# HARDWARE STUBS (replace with GPIO/PLC code on real line)
# --------------------------------------------------------
def set_sorting_switch(target_bin: str) -> None:
    print(f"[SWITCH] Route set to: {target_bin}")


def fire_air_jet(target_bin: str, barcode_value: str) -> None:
    print(f"[AIR-JET] Fired for {barcode_value} -> {target_bin}")


# --------------------------------------------------------
# DATA MODEL
# --------------------------------------------------------
@dataclass
class Package:
    barcode: str
    target_bin: str
    detected_at: float
    eject_at: float


# --------------------------------------------------------
# HELPERS
# --------------------------------------------------------
def roi_from_fraction(frame: np.ndarray, frac_roi: tuple[float, float, float, float]) -> np.ndarray:
    h, w = frame.shape[:2]
    x1 = int(frac_roi[0] * w)
    y1 = int(frac_roi[1] * h)
    x2 = int(frac_roi[2] * w)
    y2 = int(frac_roi[3] * h)
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w, x2), min(h, y2)
    return frame[y1:y2, x1:x2]


def decode_barcode_once(frame: np.ndarray) -> Optional[str]:
    decoded = pyzbar.decode(frame)
    if not decoded:
        return None
    for item in decoded:
        try:
            value = item.data.decode("utf-8").strip()
        except UnicodeDecodeError:
            continue
        if value:
            return value
    return None


def compute_eject_time(detected_at: float) -> float:
    travel_s = CAMERA_TO_BIN_DISTANCE_CM / BELT_SPEED_CM_S
    return detected_at + travel_s


def choose_bin(barcode: str) -> str:
    return BIN_MAP.get(barcode, DEFAULT_BIN)


def open_first_available_camera() -> tuple[Optional[cv2.VideoCapture], Optional[int]]:
    is_windows = platform.system().lower() == "windows"
    backend = cv2.CAP_DSHOW if is_windows else cv2.CAP_ANY

    for idx in CAMERA_INDEX_CANDIDATES:
        cap = cv2.VideoCapture(idx, backend)
        if not cap.isOpened():
            cap.release()
            continue

        ok, _ = cap.read()
        if ok:
            return cap, idx

        cap.release()

    return None, None


# --------------------------------------------------------
# MAIN LOOP
# --------------------------------------------------------
def main() -> None:
    cap, active_camera_idx = open_first_available_camera()
    if cap is None:
        print("ERROR: Unable to open any camera device.")
        print(f"Tried indexes: {CAMERA_INDEX_CANDIDATES}")
        print("Tip: close apps using the camera, reconnect webcam, then retry.")
        return

    prev_gray: Optional[np.ndarray] = None
    sensor_armed = True
    clear_count = 0
    queue: list[Package] = []

    print(f"Conveyor simulation running on camera index {active_camera_idx}. Press 'q' to quit.")

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("WARNING: Camera frame read failed")
                continue

            now = time.time()
            roi = roi_from_fraction(frame, SENSOR_ROI)
            roi_gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

            # Simulated photo-eye: detect beam break via ROI frame difference.
            motion_score = 0.0
            if prev_gray is not None:
                diff = cv2.absdiff(roi_gray, prev_gray)
                motion_score = float(np.mean(diff))

            beam_broken = motion_score > SENSOR_DIFF_THRESHOLD

            if sensor_armed and beam_broken:
                barcode_value = decode_barcode_once(frame)
                if barcode_value is None:
                    barcode_value = "UNREADABLE"

                target_bin = choose_bin(barcode_value)
                pkg = Package(
                    barcode=barcode_value,
                    target_bin=target_bin,
                    detected_at=now,
                    eject_at=compute_eject_time(now),
                )
                queue.append(pkg)
                set_sorting_switch(target_bin)
                print(f"[TRACK] Detected: {barcode_value} -> {target_bin}")
                sensor_armed = False
                clear_count = 0

            if not beam_broken:
                clear_count += 1
                if clear_count >= SENSOR_CLEAR_FRAMES:
                    sensor_armed = True
            else:
                clear_count = 0

            while queue and queue[0].eject_at <= now:
                pkg = queue.pop(0)
                fire_air_jet(pkg.target_bin, pkg.barcode)

            cv2.putText(
                frame,
                f"Motion score: {motion_score:.1f}",
                (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
            )
            cv2.putText(
                frame,
                f"Sensor armed: {sensor_armed}",
                (20, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2,
            )
            cv2.putText(
                frame,
                f"Queued packages: {len(queue)}",
                (20, 90),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (255, 255, 0),
                2,
            )

            h, w = frame.shape[:2]
            x1 = int(SENSOR_ROI[0] * w)
            y1 = int(SENSOR_ROI[1] * h)
            x2 = int(SENSOR_ROI[2] * w)
            y2 = int(SENSOR_ROI[3] * h)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 200, 255), 2)

            cv2.imshow("Conveyor Sorter", frame)
            prev_gray = roi_gray

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
