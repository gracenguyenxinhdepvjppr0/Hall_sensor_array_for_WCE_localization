import numpy as np
import matplotlib.pyplot as plt
import csv
import os
from datetime import datetime

# Note
# z tính từ cạnh dưới mô hình 3D không phải từ capsule, x,y 
# so với phần capsule thò ra ngoài mô hình 3D
# Thực tế tọa độ nam châm: x + 0.0215m (+21.5mm); z - 0.0985m (-98.5mm)

# ==============================================================================
# CONFIGURATION MACROS
# ==============================================================================
# Absolute robot-frame coordinate of Sensor 1 (top-left), in meters. 
# Lấy tọa độ thật nhập vào đây 
SENSOR1_X_ABS =  0.04416  # m = -0.05 mm
SENSOR1_Y_ABS =  0.73544  # m = 648.15 mm
SENSOR1_Z_ABS =  0.05182  # m = -34.94 mm

# Same physical origin in the requested frame (+X left, +Y down):
# 30 mm left and 120 mm below Sensor 1.
ORIGIN_OFFSET_X = 0.030  # m
ORIGIN_OFFSET_Y = 0.120  # m
SENSOR1_OFFSET_X = -ORIGIN_OFFSET_X  # Sensor 1 relative to new origin
SENSOR1_OFFSET_Y = -ORIGIN_OFFSET_Y

# Tool tip offset relative to the new origin, in meters.
TOOL_OFFSET_X = -0.022
TOOL_OFFSET_Y = 0.0
TOOL_OFFSET_Z = 0.09825

# Absolute robot-frame coordinate of the new origin, in meters.
ORIGIN_X = SENSOR1_X_ABS + ORIGIN_OFFSET_X 
ORIGIN_Y = SENSOR1_Y_ABS + ORIGIN_OFFSET_Y 
ORIGIN_Z = SENSOR1_Z_ABS 

# Sensor spacing (distance between adjacent sensors)
DX = 0.030  # m (horizontal spacing, X axis)
DY = 0.030  # m (vertical spacing, Y axis)

# Array dimensions
N_ROWS = 4
N_COLS = 4

# Visualization parameters
ANNOTATE = True
CIRCLE_SIZE = 200
VISUALIZE_DX = 0.030  # m
VISUALIZE_DY = 0.030  # m

def generate_sensor_coordinates(
    origin,
    dx=0.030,
    dy=0.030,
    n_rows=4,
    n_cols=4,
    sensor1_offset=(SENSOR1_OFFSET_X, SENSOR1_OFFSET_Y),
):
    """
    origin là tọa độ tuyệt đối của gốc mới trong hệ robot, đơn vị mét.
    sensor1_offset là tọa độ Sensor 1 so với gốc mới, đơn vị mét.
    +X increases from right to left; +Y increases from top to bottom.
    Trả về tọa độ tuyệt đối theo thứ tự hàng, rồi cột.
    """
    x0, y0, z0 = origin
    sensor1_x_offset, sensor1_y_offset = sensor1_offset
    coords = []
    for row in range(n_rows):    # row 0 = hàng 1 (trên cùng)
        for col in range(n_cols):# col 0 = cột 1 (trái nhất)
            x = x0 + sensor1_x_offset - col * dx
            y = y0 + sensor1_y_offset + row * dy
            z = z0
            coords.append([x, y, z])
    return np.array(coords)


def subtract_tool_offset(coords):
    """Subtract TOOL_OFFSET_X/Y/Z componentwise before exporting coordinates.

    Coordinates and TOOL_OFFSET_* are in metres and use the same axes.
    """
    positions = np.asarray(coords, dtype=float)
    if positions.ndim != 2 or positions.shape[1] != 3:
        raise ValueError("coords must have shape (N, 3)")
    if not np.all(np.isfinite(positions)):
        raise ValueError("coords must contain only finite values")

    tool_offset_m = np.array([TOOL_OFFSET_X, TOOL_OFFSET_Y, TOOL_OFFSET_Z])
    return positions - tool_offset_m


def reorder_coordinates_by_column(coords, n_rows=4, n_cols=4):
    """
    Sắp xếp lại tọa độ theo thứ tự: cột đầu tiên từ hàng đầu đến hàng cuối,
    sau đó đến cột tiếp theo, lặp lại đến cột cuối cùng.
    """
    reordered = []
    for col in range(n_cols):    # Duyệt theo cột
        for row in range(n_rows): # Duyệt theo hàng trong mỗi cột
            index = row * n_cols + col  # Tính chỉ số trong mảng gốc
            reordered.append(coords[index])
    return np.array(reordered)

def visualize_sensor_array(
    coords, dx=0.030, dy=0.030, annotate=True, circle_size=200,
    save_image=True, output_path=None,
):
    """
    Vẽ sensor array với trục X ngang và trục Y dọc.
    Nếu save_image=True, lưu ảnh vào cùng thư mục với file này.
    """
    xs = coords[:, 0]   # x coordinates (ngang)
    ys = coords[:, 1]   # y coordinates (dọc)

    fig, ax = plt.subplots(figsize=(10, 8))
    
    # X nằm ngang, Y nằm dọc
    ax.scatter(xs, ys, s=circle_size, edgecolor='k', facecolor='orange', zorder=3)

    # Annotate sensor ID (số bắt đầu từ 1)
    if annotate:
        for i, (x, y) in enumerate(zip(xs, ys)):
            ax.text(x, y, str(i+1), ha='center', va='center', fontsize=8, zorder=4)

    # Đặt ticks
    xticks = np.unique(xs)  # trục ngang (X)
    yticks = np.unique(ys)  # trục dọc (Y)

    ax.set_xticks(xticks)
    ax.set_yticks(yticks)

    # Ghi nhãn trục - X là ngang, Y là dọc
    ax.set_xlabel("X (m) - Horizontal")
    ax.set_ylabel("Y (m) - Vertical")

    ax.set_aspect('equal', adjustable='box')
    # Display the requested positive directions: +X leftward and +Y downward.
    ax.invert_xaxis()
    ax.invert_yaxis()

    # vẽ lưới
    for xt in xticks:
        ax.axvline(xt, linestyle='--', linewidth=0.7, alpha=0.5, zorder=0)
    for yt in yticks:
        ax.axhline(yt, linestyle='--', linewidth=0.7, alpha=0.5, zorder=0)

    n_rows = len(np.unique(ys))
    n_cols = len(np.unique(xs))
    ax.set_title(f"Sensor Array {n_rows}x{n_cols} (X: Horizontal, Y: Vertical) - Units: meters")

    plt.tight_layout()
    
    # Lưu ảnh vào cùng thư mục với file này
    if save_image:
        current_dir = os.path.dirname(os.path.abspath(__file__))
        if output_path is None:
            output_path = os.path.join(current_dir, "sensor_array_visualization.png")
        plt.savefig(output_path, dpi=150, bbox_inches='tight')
        print(f"Image saved: {output_path}")
    
    plt.show()


def save_to_csv_by_column(coords, filename="sensor_positions.csv", n_rows=4,
                          n_cols=4):
    """
    Ghi ra file CSV theo thứ tự: cột đầu tiên từ hàng đầu đến hàng cuối,
    sau đó đến cột tiếp theo, lặp lại đến cột cuối cùng, sau khi trừ tool offset.
    """
    # Sắp xếp lại tọa độ theo thứ tự cột
    reordered_coords = reorder_coordinates_by_column(coords, n_rows, n_cols)
    reordered_coords = subtract_tool_offset(reordered_coords)
    
    with open(filename, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x_mm", "y_mm", "z_mm"])
        for row in reordered_coords:
            writer.writerow([round(value * 1000.0, 3) for value in row])
    print(f"Saved: {os.path.abspath(filename)}")
    print("Primary coordinates: array coordinates minus tool offset; units: mm")
    
    # In thông tin về thứ tự
    print(f"Total sensors: {len(reordered_coords)}")
    print("Order: Column-major (first complete column, then next column)")


def save_trajectory_start_poses_from_sensor1(coords, filename):
    """Export absolute trajectory start poses using Sensor 1 as (x, y, z)."""
    if len(coords) == 0:
        raise ValueError("Sensor coordinate array is empty")

    sensor1_mm = np.round(np.asarray(coords[0], dtype=float) * 1000.0, 3)
    trajectory_offsets_mm = (
        ("Grid", (25.0, -25.0, 20.0)),
        ("Helical", (-45.0, 45.0, 20.0)),
        ("Lissajous", (-45.0, 45.0, 20.0)),
    )

    with open(filename, mode="w", newline="") as output_file:
        writer = csv.writer(output_file)
        writer.writerow([
            "trajectory",
            "reference_sensor_id",
            "sensor1_x_mm", "sensor1_y_mm", "sensor1_z_mm",
            "effective_offset_x_mm", "effective_offset_y_mm", "effective_offset_z_mm",
            "start_tooltip_x_mm", "start_tooltip_y_mm", "start_tooltip_z_mm",
        ])

        for trajectory, nominal_offset_mm in trajectory_offsets_mm:
            effective_offset_mm = np.asarray(nominal_offset_mm, dtype=float) - TOOL_OFFSET_MM
            start_mm = np.round(sensor1_mm + effective_offset_mm, 3)
            writer.writerow([
                trajectory,
                1,
                *sensor1_mm,
                *effective_offset_mm,
                *start_mm,
            ])

    print(f"Saved trajectory start poses: {os.path.abspath(filename)}")
    print("Reference: Sensor 1 (top-left); units: mm")



TOOL_OFFSET_MM = np.array([TOOL_OFFSET_X, TOOL_OFFSET_Y, TOOL_OFFSET_Z]) * 1000.0  # m -> mm; subtract from poses/workspaces
WORKSPACE_Z_OFFSET_MM = 20.0


def save_trajectory_workspace_bounds(sensor1_position_m, filename):
    """Export each trajectory's absolute axis-aligned workspace bounds in mm.

    Sensor 1 is supplied in meters. The workspace center is defined as
    (x - 45, y + 45, z) relative to Sensor 1.
    """
    sensor1_mm = np.asarray(sensor1_position_m, dtype=float) * 1000.0
    if sensor1_mm.shape != (3,) or not np.all(np.isfinite(sensor1_mm)):
        raise ValueError("Sensor 1 position must contain three finite coordinates")

    center_mm = sensor1_mm + np.array([-45.0, 45.0, 0.0]) - TOOL_OFFSET_MM
    workspaces = (
        ("Grid", 70.0, 70.0, 25.0),
        ("Helical", 70.0, 70.0, 30.0),
        ("Lissajous", 75.0, 70.0, 30.0),
        ("Random", 75.0, 75.0, 30.0),
    )
    headers = [
        "trajectory",
        "sensor1_x_mm", "sensor1_y_mm", "sensor1_z_mm",
        "center_xc_mm", "center_yc_mm", "center_zc_mm",
        "x_min_mm", "x_max_mm",
        "y_min_mm", "y_max_mm",
        "z_min_mm", "z_max_mm",
    ]

    with open(filename, mode="w", newline="", encoding="utf-8") as output_file:
        writer = csv.writer(output_file)
        writer.writerow(headers)
        for trajectory, half_x, half_y, height_z in workspaces:
            minimum = (
                center_mm[0] - half_x,
                center_mm[1] - half_y,
                center_mm[2] + WORKSPACE_Z_OFFSET_MM,
            )
            maximum = (
                center_mm[0] + half_x,
                center_mm[1] + half_y,
                center_mm[2] + WORKSPACE_Z_OFFSET_MM + height_z,
            )
            values = [
                *sensor1_mm,
                *center_mm,
                minimum[0], maximum[0],
                minimum[1], maximum[1],
                minimum[2], maximum[2],
            ]
            writer.writerow([trajectory, *(round(float(value), 3) for value in values)])

    print("Saved trajectory workspace bounds: {}".format(os.path.abspath(filename)))
    print(
        "Workspace center (xc, yc, zc): ({:.3f}, {:.3f}, {:.3f}) mm".format(
            *center_mm
        )
    )
    for trajectory, half_x, half_y, height_z in workspaces:
        print(
            "{}: X=[{:.3f}, {:.3f}], Y=[{:.3f}, {:.3f}], "
            "Z=[{:.3f}, {:.3f}] mm".format(
                trajectory,
                center_mm[0] - half_x, center_mm[0] + half_x,
                center_mm[1] - half_y, center_mm[1] + half_y,
                center_mm[2] + WORKSPACE_Z_OFFSET_MM, center_mm[2] + WORKSPACE_Z_OFFSET_MM + height_z,
            )
        )


# ===== Main execution =====
coords = generate_sensor_coordinates(
    origin=(ORIGIN_X, ORIGIN_Y, ORIGIN_Z),
    dx=DX,
    dy=DY,
    n_rows=N_ROWS,
    n_cols=N_COLS,
)

print(f"Absolute array origin (m): ({ORIGIN_X:.4f}, {ORIGIN_Y:.4f}, {ORIGIN_Z:.4f})")

# In tọa độ tuyệt đối theo thứ tự tạo gốc
print("Absolute Coordinates (row-major order, mm):")
print("Index, x(mm), y(mm), z(mm)")
for i, (x, y, z) in enumerate(coords, start=1):
    print(f"{i:2d}: {x * 1000:8.1f}, {y * 1000:8.1f}, {z * 1000:8.1f}")

# In ra tọa độ sau khi sắp xếp theo cột
reordered_coords = reorder_coordinates_by_column(coords, N_ROWS, N_COLS)
print("\nSensor order (top to bottom, then left to right):")
print("New Index, Original Index, x(mm), y(mm), z(mm)")
for new_idx, (x, y, z) in enumerate(reordered_coords, start=1):
    original_idx = np.where((coords == [x, y, z]).all(axis=1))[0][0] + 1
    print(f"{new_idx:2d} (was {original_idx:2d}): {x * 1000:8.1f}, {y * 1000:8.1f}, {z * 1000:8.1f}")

# Kiểm tra thứ tự
print(f"\nColumn-major order examples:")
print(f"First column (original row-major IDs): {[i+1 for i in range(0, N_ROWS * N_COLS, N_COLS)]}")
print(f"Second column (original row-major IDs): {[i+1 for i in range(1, N_ROWS * N_COLS, N_COLS)]}")
print(f"Last column (original row-major IDs): {[i+1 for i in range(N_COLS-1, N_ROWS * N_COLS, N_COLS)]}")

# Visualize với số thứ tự từ trên xuống, rồi trái sang phải
output_dir = os.path.dirname(os.path.abspath(__file__))
sensor_output_dir = os.path.join(os.path.dirname(output_dir), "Data", "Sensors")
os.makedirs(sensor_output_dir, exist_ok=True)
run_timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
visualize_sensor_array(
    reordered_coords,
    dx=VISUALIZE_DX,
    dy=VISUALIZE_DY,
    annotate=ANNOTATE,
    circle_size=CIRCLE_SIZE,
    output_path=os.path.join(
        output_dir, f"sensor_array_visualization_{run_timestamp}.png"
    ),
)

# Save only the primary, tool-offset-subtracted sensor coordinates.
csv_path = os.path.join(
    sensor_output_dir, f"Hall_sensor_positions_{run_timestamp}.csv"
)
save_to_csv_by_column(
    coords, csv_path, N_ROWS, N_COLS
)

workspace_path = os.path.join(
    output_dir, f"Trajectory_workspace_bounds_mm_{run_timestamp}.csv"
)
save_trajectory_workspace_bounds(coords[0], workspace_path)

trajectory_pose_path = os.path.join(
    output_dir, f"Trajectory_start_poses_{run_timestamp}.csv"
)
save_trajectory_start_poses_from_sensor1(coords, trajectory_pose_path)
