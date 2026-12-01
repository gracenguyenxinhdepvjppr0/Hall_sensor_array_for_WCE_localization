"""Tính từ trường lưỡng cực tại mảng Hall 4x4 cho từng pose nam châm.

CSV quỹ đạo: x/y/z theo mét, mx/my/mz là hướng moment trong hệ robot/base.
CSV sensor: x_mm/y_mm/z_mm theo milimét, trong cùng hệ tọa độ.
Moment từ (A*m^2) không có trong hai CSV nên phải truyền vào hoặc nhập khi chạy.
Kết quả: một dòng cho mỗi pose; 48 thành phần Bx/By/Bz theo sensor, đơn vị mT.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8", errors="replace")

MU0_OVER_4PI = 1.0e-7  # T*m/A
BR_T = 1.4
MAGNET_VOLUME_M3 = 1.57e-6
MU0 = 4.0 * math.pi * 1.0e-7
DEFAULT_MOMENT_AM2 = 0.874556412 # BR_T * MAGNET_VOLUME_M3 / MU0
NUM_SENSORS = 16
AXES = (("Bx", 0), ("By", 1), ("Bz", 2))

COORDINATES_CSV = Path(
    r"C:\Users\Admin\OneDrive\Documents\Hall_sensor_array\Git\Robot"
    r"\DATA\Helix_points_coordinates_291126.csv"
)
SENSOR_POSITIONS_CSV = Path(
    r"C:\Users\Admin\OneDrive\Documents\Hall_sensor_array\Git\Robot"
    r"\Hall_sensor_positions_4x4_absolute_mm.csv"
)
DEFAULT_OUTPUT_CSV = Path(__file__).resolve().parent / "Helix_B_model_291126.csv"


def read_csv_rows(path: Path) -> List[Dict[str, str]]:
    if not path.is_file():
        raise FileNotFoundError("Không tìm thấy CSV: {}".format(path))
    with path.open("r", newline="", encoding="utf-8-sig") as file:
        reader = csv.DictReader(file)
        if not reader.fieldnames:
            raise ValueError("CSV không có hàng tiêu đề: {}".format(path))
        rows = list(reader)
    if not rows:
        raise ValueError("CSV không có dữ liệu: {}".format(path))
    return rows


def require_columns(rows: Sequence[Dict[str, str]], columns: Iterable[str], path: Path) -> None:
    available = set(rows[0].keys())
    missing = [column for column in columns if column not in available]
    if missing:
        raise ValueError("{} thiếu cột {}".format(path, missing))


def finite_float(row: Dict[str, str], column: str, row_number: int) -> float:
    try:
        value = float(row[column])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(
            "Giá trị không hợp lệ tại dòng {}, cột '{}'".format(row_number, column)
        ) from exc
    if not math.isfinite(value):
        raise ValueError(
            "Giá trị không hữu hạn tại dòng {}, cột '{}'".format(row_number, column)
        )
    return value


def dipole_field_tesla(
    sensor_position_m: Tuple[float, float, float],
    magnet_position_m: Tuple[float, float, float],
    moment_am2: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Tính B tại sensor; vector r hướng từ tâm nam châm tới sensor."""
    r = tuple(sensor_position_m[i] - magnet_position_m[i] for i in range(3))
    distance = math.sqrt(sum(component * component for component in r))
    if distance <= 1.0e-12:
        raise ValueError("Sensor trùng tâm nam châm; mô hình lưỡng cực không xác định.")

    r_hat = tuple(component / distance for component in r)
    projection = sum(moment_am2[i] * r_hat[i] for i in range(3))
    scale = MU0_OVER_4PI / (distance ** 3)
    return tuple(
        scale * (3.0 * projection * r_hat[i] - moment_am2[i])
        for i in range(3)
    )


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Tính B theo mô hình lưỡng cực tại 16 sensor cho từng pose Helix."
    )
    parser.add_argument(
        "--moment-am2",
        type=float,
        default=DEFAULT_MOMENT_AM2,
        help="Độ lớn moment A*m^2 (mặc định Br*V/mu0 = 1.7491128).",
    )
    parser.add_argument(
        "--polarity",
        type=float,
        choices=(-1.0, 1.0),
        default=1.0,
        help="Dùng -1 nếu hướng cực thực ngược với mx,my,mz (mặc định +1).",
    )
    parser.add_argument("--coordinates", type=Path, default=COORDINATES_CSV)
    parser.add_argument("--sensors", type=Path, default=SENSOR_POSITIONS_CSV)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_CSV)
    return parser.parse_args()


def get_moment_magnitude(value: Optional[float]) -> float:
    if value is None:
        try:
            value = float(input("Nhập moment từ nam châm (A*m^2): ").strip())
        except (EOFError, ValueError) as exc:
            raise ValueError("Cần nhập moment từ hợp lệ, đơn vị A*m^2.") from exc
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError("Moment từ phải là số hữu hạn lớn hơn 0 A*m^2.")
    return value


def main() -> None:
    args = parse_arguments()
    moment_magnitude = get_moment_magnitude(args.moment_am2)

    poses = read_csv_rows(args.coordinates)
    require_columns(poses, ("sample_id", "x", "y", "z", "mx", "my", "mz"), args.coordinates)
    sensor_rows = read_csv_rows(args.sensors)
    require_columns(sensor_rows, ("x_mm", "y_mm", "z_mm"), args.sensors)
    if len(sensor_rows) != NUM_SENSORS:
        raise ValueError(
            "Cần {} sensor; CSV có {} dòng.".format(NUM_SENSORS, len(sensor_rows))
        )

    # Sensor CSV dùng mm, còn quỹ đạo nam châm dùng m.
    sensor_positions_m = [
        tuple(finite_float(row, axis, index + 2) / 1000.0 for axis in ("x_mm", "y_mm", "z_mm"))
        for index, row in enumerate(sensor_rows)
    ]
    angle_columns = [column for column in ("pitch", "yaw") if column in poses[0]]
    output_columns = ["sample_id", "x_m", "y_m", "z_m"]
    output_columns.extend("{}_deg".format(column) for column in angle_columns)
    output_columns.extend(("mx", "my", "mz"))
    output_columns.extend(
        "{}_sensor_{:02d}_mT".format(axis, sensor_id)
        for axis, _ in AXES
        for sensor_id in range(1, NUM_SENSORS + 1)
    )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=output_columns)
        writer.writeheader()

        for row_number, pose in enumerate(poses, start=2):
            magnet_position_m = tuple(
                finite_float(pose, axis, row_number) for axis in ("x", "y", "z")
            )
            direction = tuple(
                finite_float(pose, axis, row_number) for axis in ("mx", "my", "mz")
            )
            direction_norm = math.sqrt(sum(component * component for component in direction))
            if direction_norm <= 1.0e-12:
                raise ValueError("Vector mx,my,mz bằng 0 tại dòng {}.".format(row_number))
            moment = tuple(
                args.polarity * moment_magnitude * component / direction_norm
                for component in direction
            )

            output_row = {
                "sample_id": pose["sample_id"],
                "x_m": magnet_position_m[0],
                "y_m": magnet_position_m[1],
                "z_m": magnet_position_m[2],
                "mx": direction[0],
                "my": direction[1],
                "mz": direction[2],
            }
            for column in angle_columns:
                output_row["{}_deg".format(column)] = pose[column]

            fields_mT = []
            for sensor_position_m in sensor_positions_m:
                field_tesla = dipole_field_tesla(
                    sensor_position_m, magnet_position_m, moment
                )
                fields_mT.append(tuple(component * 1000.0 for component in field_tesla))

            for axis_name, axis_index in AXES:
                for sensor_index, field_mT in enumerate(fields_mT, start=1):
                    output_row["{}_sensor_{:02d}_mT".format(axis_name, sensor_index)] = (
                        field_mT[axis_index]
                    )
            writer.writerow(output_row)

    print("Đã tính {} pose × {} sensor.".format(len(poses), len(sensor_positions_m)))
    print("Moment: {:.9g} A*m^2; polarity: {:+g}".format(moment_magnitude, args.polarity))
    print("File kết quả: {}".format(args.output.resolve()))
    print("Kết quả là từ trường nam châm, chưa cộng từ trường nền hay offset sensor.")


if __name__ == "__main__":
    try:
        main()
    except (FileNotFoundError, ValueError) as error:
        raise SystemExit("Lỗi: {}".format(error)) from error


