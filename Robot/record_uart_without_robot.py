"""Capture 16 Hall sensors over UART without connecting to the robot.

Uses the STM32 CAPTURE protocol shared with robot_ABB_grid.py:
ACK -> five Bx/By/Bz frames -> DONE. The five scans are averaged by
uart_frame_utils.acquire_sensor_average and saved in the same axis-major
column order as the robot collection scripts.
"""

from __future__ import annotations

import argparse
import csv
import sys
from datetime import datetime
from pathlib import Path


# Reuse the exact UART parser used by robot_ABB_grid.py.
GIT_DIR = Path(__file__).resolve().parent.parent
ROBOT_CODE_DIR = GIT_DIR / "Robot"
if str(ROBOT_CODE_DIR) not in sys.path:
    sys.path.insert(0, str(ROBOT_CODE_DIR))

from uart_frame_utils import (  # noqa: E402
    NUM_SAMPLES,
    acquire_sensor_average,
    magnetic_csv_headers,
    open_sensor_uart,
)


DEFAULT_PORT = "COM4"
DEFAULT_BAUD = 921600
DEFAULT_TIMEOUT_S = 2.0
MAX_SAMPLE_ID = 0xFFFFFFFF


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Read the 16-sensor STM32 UART stream and save averaged Bx/By/Bz "
            "rows to CSV; no robot connection or robot feedback is used."
        )
    )
    parser.add_argument("--port", default=DEFAULT_PORT, help="UART COM port (default: COM5).")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="UART baud rate.")
    parser.add_argument(
        "--start-id", type=int, default=1, help="First capture sample_id (default: 1)."
    )
    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="Number of records; 0 captures continuously until Ctrl+C (default: 0).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output CSV path. By default, a timestamped CSV is created beside this script.",
    )
    return parser.parse_args()


def default_output_path() -> Path:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path(__file__).resolve().parent / "UART_data_no_robot_{}.csv".format(timestamp)


def main() -> int:
    args = parse_args()
    if args.baud <= 0:
        raise ValueError("--baud must be positive")
    if args.start_id < 0 or args.start_id > MAX_SAMPLE_ID:
        raise ValueError("--start-id must be between 0 and 4294967295")
    if args.count < 0:
        raise ValueError("--count cannot be negative")

    output_path = args.output or default_output_path()
    output_path = output_path.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    ser = open_sensor_uart(args.port, args.baud, DEFAULT_TIMEOUT_S)
    rows_written = 0
    sample_id = args.start_id

    try:
        # Exclusive creation prevents accidental overwriting of an earlier capture.
        with output_path.open("x", newline="", encoding="utf-8") as output_file:
            writer = csv.writer(output_file)
            writer.writerow(["sample_id"] + magnetic_csv_headers())
            output_file.flush()

            print("UART ready: {} @ {} baud".format(args.port, args.baud))
            print("Each row averages {} UART scans.".format(NUM_SAMPLES))
            print("CSV: {}".format(output_path))
            print("Press Ctrl+C to stop." if args.count == 0 else "")

            while args.count == 0 or rows_written < args.count:
                if sample_id > MAX_SAMPLE_ID:
                    raise OverflowError("sample_id exceeded the unsigned 32-bit range")

                averaged = acquire_sensor_average(
                    ser,
                    sample_id,
                    NUM_SAMPLES,
                    DEFAULT_TIMEOUT_S,
                )
                if averaged is None:
                    print("Capture {} failed; no CSV row written.".format(sample_id))
                    sample_id += 1
                    continue

                if len(averaged) != 48:
                    raise RuntimeError(
                        "Expected 48 magnetic channels, received {}".format(len(averaged))
                    )

                writer.writerow([sample_id] + [float(value) for value in averaged])
                output_file.flush()
                rows_written += 1
                print("Saved sample_id={} ({}/{})".format(
                    sample_id,
                    rows_written,
                    args.count if args.count else "continuous",
                ))
                sample_id += 1

    except FileExistsError:
        raise FileExistsError(
            "Output already exists; choose a different --output path: {}".format(output_path)
        )
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        ser.close()

    print("Finished. CSV rows saved: {}".format(rows_written))
    print("Output: {}".format(output_path))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, OverflowError, RuntimeError) as error:
        raise SystemExit("Error: {}".format(error)) from error
