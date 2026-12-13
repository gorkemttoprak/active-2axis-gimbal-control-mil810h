"""
MIL-STD-810H Modal Separation & NFOV Optical Jitter Verification Bridge
Project: TUBITAK 2209-A & MTU-1 (2-Axis Active Gimbal Stabilization)
"""
import math
import csv
from pathlib import Path

NFOV_DEG = 3.0
RES_HORIZONTAL = 1920
CHASSIS_BAND_HZ = (15.0, 45.0)

def mrad_to_nfov_pixels(rms_mrad: float) -> float:
    ifov_mrad = (math.radians(NFOV_DEG) / RES_HORIZONTAL) * 1000.0
    return round(rms_mrad / ifov_mrad, 2)

def verify_modal_separation(modes_hz: list[float]) -> dict:
    conflicts = [f for f in modes_hz if CHASSIS_BAND_HZ[0] <= f <= CHASSIS_BAND_HZ[1]]
    return {
        "modes_hz": modes_hz,
        "chassis_band_hz": CHASSIS_BAND_HZ,
        "resonance_free": len(conflicts) == 0,
        "conflicting_modes": conflicts,
    }

if __name__ == "__main__":
    pitch_rms, roll_rms = 0.3073, 0.2609
    modal_check = verify_modal_separation([7.97, 54.89, 101.79])
    print(f"Pitch NFOV Jitter: {mrad_to_nfov_pixels(pitch_rms)} px")
    print(f"Roll NFOV Jitter : {mrad_to_nfov_pixels(roll_rms)} px")
    print(f"Modal Check      : {modal_check}")