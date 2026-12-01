import socket
import time
import re
import math
import struct
import numpy as np
import csv
import os
from pathlib import Path
from scipy.spatial.transform import Rotation as R
from collection_utils import (acquire_sensor_average, clear_socket_input,
                              generate_safe_random_orientations,
                              magnetic_csv_headers, ROBOT_POSE_ACK_REGEX,
                              open_sensor_uart, parse_collection_args,
                              prepare_output_files, read_sensor_frame,
                              validate_and_summarize_path,
                              validate_quaternion, wait_for_robot_ack)

# ==============================================================================
# ROBOT CONFIG
# ==============================================================================
ROBOT_IP   = "192.168.125.1"
ROBOT_PORT = 2500
ROBOT_ACK_REGEX = ROBOT_POSE_ACK_REGEX

# ==============================================================================
# UART CONFIG
# ==============================================================================
UART_PORT    = "COM5"
UART_BAUD    = 115200
UART_TIMEOUT = 2

NUM_SENSORS = 25
NUM_AXES = 3
TOTAL_VALUES = NUM_SENSORS * NUM_AXES
NUM_SAMPLES = 5
FRAME_HEADER = b'\xaa\xbb'
FRAME_TAIL = b'\xcc\xdd'
PAYLOAD_SIZE = TOTAL_VALUES * 4

# ==============================================================================
# FILE OUTPUT
# ==============================================================================
DATASET_DIR = Path(__file__).resolve().parent.parent / "Dataset"
COORD_FILE = DATASET_DIR / "Coordinates" / "Lissajous_points_coordinates.csv"
SENSOR_FILE = DATASET_DIR / "Magnetic" / "Lissajous_data.csv"

# ==============================================================================
# TOOL OFFSET
# ==============================================================================
TOOL_OFFSET_X = -3.0
TOOL_OFFSET_Y = 0.0
TOOL_OFFSET_Z = 98.5

# ==============================================================================
# LISSAJOUS WORKSPACE
# ==============================================================================
NUM_POINTS = 200
TOTAL_POINTS = None  # Đặt thành n để chỉ chạy n điểm Lissajous đầu tiên; None = toàn bộ

X_MIN = 190.0
X_MAX = 295.0

Y_MIN = 633.0
Y_MAX = 745.0

Z_MIN = -78.5
Z_MAX = -38.5

# start point (center of sensor array)
XC = 213.0
YC = 681.0
ZC = -78.5

# ==============================================================================
# TIMING
# ==============================================================================
POINT_DELAY = 0.5
ANGLE_DELAY = 2
WARMUP_DELAY = 2

# ==============================================================================
# REFERENCE ORIENTATION
# ==============================================================================
REFERENCE_QUAT_ABB = (0.0,0.0,1.0,0.0)

MAGNET_DIR_TOOL = np.array([1.0,0.0,0.0])

# ==============================================================================
# UART FUNCTIONS
# ==============================================================================
def open_uart():
    return open_sensor_uart(UART_PORT, UART_BAUD, UART_TIMEOUT)


def read_one_frame(ser, timeout=1.0):
    """Read firmware frame: AA BB + 75 little-endian float32 + CC DD."""
    return read_sensor_frame(ser, timeout)


def acquire_data_uart(ser, num_samples=NUM_SAMPLES):
    """Average valid triaxial frames while preserving sensor-major CSV order."""
    return acquire_sensor_average(ser, num_samples, UART_TIMEOUT)

# ==============================================================================
# MATH
# ==============================================================================
def quat_to_rot_matrix(q):

    qw,qx,qy,qz=q

    norm=math.sqrt(qw*qw+qx*qx+qy*qy+qz*qz)

    qw,qx,qy,qz=qw/norm,qx/norm,qy/norm,qz/norm

    return [
        [1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],
        [2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],
        [2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]
    ]


def compute_tcp_from_tooltip(x,y,z,quat,ox,oy,oz):

    Rm=quat_to_rot_matrix(quat)

    dx=Rm[0][0]*ox + Rm[0][1]*oy + Rm[0][2]*oz
    dy=Rm[1][0]*ox + Rm[1][1]*oy + Rm[1][2]*oz
    dz=Rm[2][0]*ox + Rm[2][1]*oy + Rm[2][2]*oz

    return x-dx,y-dy,z-dz


# ==============================================================================
# MAGNET ORIENTATION
# ==============================================================================
def magnet_vector_world(quat):

    qw,qx,qy,qz = quat

    r = R.from_quat([qx,qy,qz,qw])

    m_world = r.apply(MAGNET_DIR_TOOL)

    return m_world


def magnet_angles_from_vector(m):

    mx,my,mz = m

    norm = math.sqrt(mx*mx+my*my+mz*mz)

    if norm < 1e-9:
        return 0.0,0.0

    mx,my,mz = mx/norm,my/norm,mz/norm

    pitch = math.degrees(math.asin(mz))
    yaw   = math.degrees(math.atan2(my,mx))

    return pitch,yaw

# ==============================================================================
# LISSAJOUS TRAJECTORY
# ==============================================================================
def generate_lissajous_path():

    path=[]

    Ax=(X_MAX-X_MIN)/2
    Ay=(Y_MAX-Y_MIN)/2
    Az=(Z_MAX-Z_MIN)/2

    Cx=(X_MAX+X_MIN)/2
    Cy=(Y_MAX+Y_MIN)/2
    Cz=(Z_MAX+Z_MIN)/2

    a=3
    b=4
    c=2

    delta=math.pi/2

    for i in range(NUM_POINTS):

        t=2*math.pi*i/NUM_POINTS

        x=Cx+Ax*math.sin(a*t+delta)
        y=Cy+Ay*math.sin(b*t)
        z=Cz+Az*math.sin(c*t)

        path.append((x,y,z))

    return path

# ==============================================================================
# RANDOM ORIENTATION
# ==============================================================================
def random_orientation(ref_quat):

    w,x,y,z = ref_quat

    r_ref = R.from_quat([x,y,z,w])

    pitch = np.random.uniform(-20,20)
    yaw   = np.random.uniform(-20,20)

    r_pitch = R.from_euler('y',pitch,degrees=True)
    r_yaw   = R.from_euler('z',yaw,degrees=True)

    r_final = r_ref * r_pitch * r_yaw

    q = r_final.as_quat()

    return (q[3],q[0],q[1],q[2])

# ==============================================================================
# ROBOT COMMUNICATION
# ==============================================================================
def connect_robot():

    s=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
    s.settimeout(20)

    print("Connecting robot...")
    s.connect((ROBOT_IP,ROBOT_PORT))
    print("Connected")

    return s


def clear_socket_buffer(client):
    clear_socket_input(client)


def send_pose(client,x,y,z,quat):
    quat=validate_quaternion(quat)
    qw,qx,qy,qz=quat

    msg=f"[{x:.3f},{y:.3f},{z:.3f}];[{qw:.5f},{qx:.5f},{qy:.5f},{qz:.5f}]"

    client.sendall(msg.encode())


def wait_robot(client,timeout=20):
    return wait_for_robot_ack(client, ROBOT_ACK_REGEX, timeout)

# ==============================================================================
# MAIN
# ==============================================================================
if __name__=="__main__":

    client=None
    ser=None
    coord_file=None
    sensor_file=None

    args = parse_collection_args(
        "ABB Lissajous trajectory and MLX90393 collection",
        port=UART_PORT, baud=UART_BAUD, robot_ip=ROBOT_IP,
        robot_port=ROBOT_PORT, coord_file=COORD_FILE,
        magnetic_file=SENSOR_FILE, samples=NUM_SAMPLES)
    UART_PORT, UART_BAUD = args.port, args.baud
    ROBOT_IP, ROBOT_PORT = args.robot_ip, args.robot_port
    ROBOT_ACK_REGEX = args.ack_regex
    if args.seed is not None:
        np.random.seed(args.seed)
    path=generate_lissajous_path()
    if TOTAL_POINTS is not None:
        if type(TOTAL_POINTS) is not int or not 1 <= TOTAL_POINTS <= len(path):
            raise ValueError(f"TOTAL_POINTS phải là số nguyên từ 1 đến {len(path)}")
        path = path[:TOTAL_POINTS]
    validate_and_summarize_path(path, "Lissajous", args.max_step_mm)
    tcp_factory = lambda point, quat: compute_tcp_from_tooltip(
        *point, quat, TOOL_OFFSET_X, TOOL_OFFSET_Y, TOOL_OFFSET_Z)
    orientations = generate_safe_random_orientations(
        path, REFERENCE_QUAT_ABB, random_orientation, tcp_factory,
        args.max_step_mm)
    command_path = [tcp_factory(path[0], REFERENCE_QUAT_ABB)] + [
        tcp_factory(point, quat) for point, quat in zip(path, orientations)
    ]
    validate_and_summarize_path(command_path, "Lissajous commanded TCP",
                                args.max_step_mm)
    if args.dry_run:
        raise SystemExit(0)
    COORD_FILE, SENSOR_FILE = prepare_output_files(
        args.coord_out, args.magnetic_out, args.overwrite)
    print(f"Output CSV: {COORD_FILE} | {SENSOR_FILE}")

    try:

        client=connect_robot()
        ser=open_uart()

        total_points=len(path)

        print("="*70)
        print("SCAN SUMMARY")
        print("Trajectory : Lissajous")
        print("Total points:",total_points)
        print("="*70)

        coord_file=open(COORD_FILE,"w",newline="")
        sensor_file=open(SENSOR_FILE,"w",newline="")

        coord_writer=csv.writer(coord_file)
        sensor_writer=csv.writer(sensor_file)

        coord_writer.writerow(["x", "y", "z", "mx", "my", "mz"])
        sensor_writer.writerow(magnetic_csv_headers())

        first=path[0]

        tcp=compute_tcp_from_tooltip(
            first[0],first[1],first[2],
            REFERENCE_QUAT_ABB,
            TOOL_OFFSET_X,TOOL_OFFSET_Y,TOOL_OFFSET_Z
        )

        send_pose(client,tcp[0],tcp[1],tcp[2],REFERENCE_QUAT_ABB)

        if not wait_robot(client):
            raise RuntimeError("Robot warmup ACK missing; collection did not start")
        print("Warmup reached")
        time.sleep(WARMUP_DELAY)

        sample_id=0

        for p,(tx,ty,tz) in enumerate(path):

            quat=orientations[p]

            sample_id+=1

            tcp=compute_tcp_from_tooltip(
                tx,ty,tz,
                quat,
                TOOL_OFFSET_X,
                TOOL_OFFSET_Y,
                TOOL_OFFSET_Z
            )

            m_world=magnet_vector_world(quat)
            mx,my,mz=m_world
            pitch,yaw=magnet_angles_from_vector(m_world)

            print("\n------------------------------------------------")
            print(f"Sample {sample_id}/{total_points}")

            print(f"TCP position   : ({tcp[0]:.2f}, {tcp[1]:.2f}, {tcp[2]:.2f}) mm")
            print(f"Tooltip fixed  : ({tx:.2f}, {ty:.2f}, {tz:.2f}) mm")

            print(f"Magnet vector  : [{mx:.3f}, {my:.3f}, {mz:.3f}]")
            print(f"Magnet angles  : pitch={pitch:.2f}°, yaw={yaw:.2f}°")

            clear_socket_buffer(client)

            send_pose(client,tcp[0],tcp[1],tcp[2],quat)

            if not wait_robot(client):
                raise RuntimeError(f"Robot ACK missing at sample {sample_id}")

            time.sleep(ANGLE_DELAY)

            avg_data=acquire_data_uart(ser, args.samples)

            if avg_data is None:
                raise RuntimeError(f"Sensor read failed at sample {sample_id}")

            coord_writer.writerow([
                tx / 1000,ty / 1000,tz / 1000,
                mx, my, mz
            ])

            sensor_writer.writerow(avg_data.tolist())

            coord_file.flush()
            sensor_file.flush()

        print("\nScan finished")

    except Exception as e:

        print("Error:",e)
        raise

    finally:

        try: coord_file.close()
        except: pass

        try: sensor_file.close()
        except: pass

        try: client.close()
        except: pass

        try: ser.close()
        except: pass

        print("Disconnected")
