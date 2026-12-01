"""Shared robot base-frame geometry: +X left, +Y down, +Z up."""

from pathlib import Path

DATASET_DIR = Path(__file__).resolve().parent.parent / "Dataset"
COORDINATES_DIR = DATASET_DIR / "Coordinates"
MAGNETIC_DIR = DATASET_DIR / "Magnetic"

# Installation calibration: PCB sensor 1 (upper left), in robot millimetres.
SENSOR_1_X_MM = 
SENSOR_1_Y_MM = 
SENSOR_Z_MM = 

SENSOR_PITCH_X_MM = 17.5
SENSOR_PITCH_Y_MM = 17.5

SENSOR_ROWS = 5
SENSOR_COLS = 5

# ROI Configuration
ROI_X_MIN_MM = SENSOR_1_X_MM - (SENSOR_COLS - 1) * SENSOR_PITCH_X_MM
ROI_X_MAX_MM = SENSOR_1_X_MM

ROI_Y_MIN_MM = SENSOR_1_Y_MM
ROI_Y_MAX_MM = SENSOR_1_Y_MM + (SENSOR_ROWS - 1) * SENSOR_PITCH_Y_MM

SCAN_Z_MIN_MM = SENSOR_Z_MM + 35.0
SCAN_Z_MAX_MM = SCAN_Z_MIN_MM + 75.0


def validate_roi(path, name):
    """Reject tooltip positions outside the shared rectangular scan volume."""
    bounds = ((ROI_X_MIN_MM, ROI_X_MAX_MM),
              (ROI_Y_MIN_MM, ROI_Y_MAX_MM),
              (SCAN_Z_MIN_MM, SCAN_Z_MAX_MM))
    for index, point in enumerate(path, start=1):
        for axis, value, (low, high) in zip("XYZ", point, bounds):
            if not low - 1e-9 <= value <= high + 1e-9:
                raise ValueError(f"{name} point {index}: {axis}={value:.3f} mm "
                                 f"outside ROI [{low:.3f}, {high:.3f}] mm")
