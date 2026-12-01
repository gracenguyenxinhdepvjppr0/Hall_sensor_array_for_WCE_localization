import contextlib
import io
import math
import re
import socket
import sys
import unittest
from unittest.mock import patch

import numpy as np

from collection_utils import (
    FRAME_HEADER,
    FRAME_STRUCT,
    FRAME_TAIL,
    PAYLOAD_SIZE,
    ROBOT_POSE_ACK_REGEX,
    TOTAL_VALUES,
    magnetic_csv_headers,
    parse_collection_args,
    read_sensor_frame,
    wait_for_robot_ack,
)
from array_geometry import (ROI_X_MIN_MM, ROI_X_MAX_MM, ROI_Y_MIN_MM,
                            ROI_Y_MAX_MM, SCAN_Z_MIN_MM, SCAN_Z_MAX_MM,
                            SENSOR_1_X_MM, SENSOR_1_Y_MM,
                            SENSOR_PITCH_X_MM, SENSOR_PITCH_Y_MM,
                            SENSOR_ROWS, SENSOR_COLS, validate_roi)
from Hall_sensor_array_coor import generate_sensor_coordinates


class FakeSerial:
    def __init__(self, data):
        self._data = bytearray(data)

    def read(self, size=1):
        if not self._data:
            return b""
        count = min(size, len(self._data))
        result = bytes(self._data[:count])
        del self._data[:count]
        return result


def make_frame(values, tail=FRAME_TAIL):
    return FRAME_HEADER + FRAME_STRUCT.pack(*values) + tail


class FirmwareProtocolTests(unittest.TestCase):
    def test_pcb_sensor_order_follows_robot_axes(self):
        coords = generate_sensor_coordinates((-0.025, 0.735, 0.0416))
        self.assertEqual(coords.shape, (25, 3))
        np.testing.assert_allclose(coords[0], [-0.025, 0.735, 0.0416])
        np.testing.assert_allclose(coords[1], [-0.0425, 0.735, 0.0416])
        np.testing.assert_allclose(coords[5], [-0.025, 0.7525, 0.0416])
        np.testing.assert_allclose(coords[-1], [-0.095, 0.805, 0.0416])

    def test_common_scan_roi(self):
        self.assertEqual(ROI_X_MAX_MM, SENSOR_1_X_MM)
        self.assertEqual(
            ROI_X_MIN_MM,
            SENSOR_1_X_MM - (SENSOR_COLS - 1) * SENSOR_PITCH_X_MM,
        )
        self.assertEqual(ROI_Y_MIN_MM, SENSOR_1_Y_MM)
        self.assertEqual(
            ROI_Y_MAX_MM,
            SENSOR_1_Y_MM + (SENSOR_ROWS - 1) * SENSOR_PITCH_Y_MM,
        )
        validate_roi([(ROI_X_MIN_MM, ROI_Y_MIN_MM, SCAN_Z_MIN_MM),
                      (ROI_X_MAX_MM, ROI_Y_MAX_MM, SCAN_Z_MAX_MM)], "test")
        with self.assertRaises(ValueError):
            validate_roi([(ROI_X_MIN_MM - 1.0,
                           (ROI_Y_MIN_MM + ROI_Y_MAX_MM) / 2,
                           (SCAN_Z_MIN_MM + SCAN_Z_MAX_MM) / 2)], "test")

    def test_protocol_shape_and_csv_units_match_main_c(self):
        self.assertEqual(PAYLOAD_SIZE, 75 * 4)
        headers = magnetic_csv_headers()
        self.assertEqual(len(headers), TOTAL_VALUES)
        self.assertEqual(headers[:3], [
            "sensor1_Bx", "sensor1_By", "sensor1_Bz"
        ])
        self.assertEqual(headers[-1], "sensor25_Bz")

    def test_reads_little_endian_sensor_major_float_payload(self):
        expected = np.arange(TOTAL_VALUES, dtype=np.float32) / 1000.0
        serial = FakeSerial(b"noise" + make_frame(expected))

        actual = read_sensor_frame(serial, timeout=0.05)

        np.testing.assert_array_equal(actual, expected)

    def test_resynchronizes_after_bad_tail(self):
        discarded = np.full(TOTAL_VALUES, math.nan, dtype=np.float32)
        expected = np.linspace(-1.0, 1.0, TOTAL_VALUES, dtype=np.float32)
        serial = FakeSerial(
            make_frame(discarded, tail=b"\x00\x00") + make_frame(expected)
        )

        actual = read_sensor_frame(serial, timeout=0.05)

        np.testing.assert_array_equal(actual, expected)


class RobotAckTests(unittest.TestCase):
    def test_accepts_abb_pose_reply_without_accepting_command_echo(self):
        reply = "[-34.38,788.99,123.56];[180.00,-0.01,179.93]\n"
        command = "[-34.380,788.990,123.560];[0.00000,0.00000,1.00000,0.00000]"
        self.assertIsNotNone(re.search(ROBOT_POSE_ACK_REGEX, reply))
        self.assertIsNone(re.search(ROBOT_POSE_ACK_REGEX, command))

    def test_run_defaults_use_observed_ack_and_direct_output_names(self):
        with patch.object(sys, "argv", ["robot_ABB_random.py"]):
            args = parse_collection_args(
                "test", port="COM5", baud=115200,
                robot_ip="192.168.125.1", robot_port=2500,
                coord_file="random_coordinates.csv",
                magnetic_file="random_magnetic.csv", samples=5,
            )
        self.assertEqual(args.ack_regex, ROBOT_POSE_ACK_REGEX)
        self.assertEqual(args.seed, 2)
        self.assertEqual(args.coord_out, "random_coordinates.csv")
        self.assertEqual(args.magnetic_out, "random_magnetic.csv")
        self.assertTrue(args.overwrite)

    def test_run_with_timestamp_flag_adds_timestamp(self):
        with patch.object(sys, "argv", ["robot_ABB_random.py", "--timestamp"]):
            args = parse_collection_args(
                "test", port="COM5", baud=115200,
                robot_ip="192.168.125.1", robot_port=2500,
                coord_file="random_coordinates.csv",
                magnetic_file="random_magnetic.csv", samples=5,
            )
        self.assertNotEqual(args.coord_out, "random_coordinates.csv")
        self.assertNotEqual(args.magnetic_out, "random_magnetic.csv")

    def test_reports_unmatched_reply_on_timeout(self):
        class FakeRobotSocket:
            def __init__(self):
                self.replies = [b"[OTHER]"]

            def settimeout(self, _timeout):
                pass

            def recv(self, _size):
                if self.replies:
                    return self.replies.pop(0)
                raise socket.timeout

        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            accepted = wait_for_robot_ack(
                FakeRobotSocket(), r"\[(?:DONE|REACHED|IN_POSITION|1)\]", 0.1
            )

        self.assertFalse(accepted)
        self.assertIn("[OTHER]", output.getvalue())
        self.assertIn("ACK timeout", output.getvalue())


if __name__ == "__main__":
    unittest.main()
