"""Generate PCB sensor coordinates in the ABB robot base frame (metres)."""

import csv

import numpy as np

from array_geometry import (
    COORDINATES_DIR, SENSOR_1_X_MM, SENSOR_1_Y_MM, SENSOR_Z_MM,
    SENSOR_PITCH_X_MM, SENSOR_PITCH_Y_MM, SENSOR_ROWS, SENSOR_COLS,
)


def generate_sensor_coordinates(origin, dx=0.0175, dy=0.0175,
                                n_rows=5, n_cols=5):
    """Return S1..S25 row-major: PCB right is -X, PCB down is +Y."""
    x0, y0, z0 = origin
    return np.asarray([
        (x0 - col * dx, y0 + row * dy, z0)
        for row in range(n_rows)
        for col in range(n_cols)
    ])


def visualize_sensor_array(coords, annotate=True, circle_size=200,
                           save_image=True, show=False):
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(10, 8))
    ax.scatter(coords[:, 0], coords[:, 1], s=circle_size,
               edgecolor="k", facecolor="orange")
    if annotate:
        for sensor_id, (x, y, _) in enumerate(coords, start=1):
            ax.text(x, y, str(sensor_id), ha="center", va="center", fontsize=8)
    ax.set_xlabel("Robot X (m): left is positive")
    ax.set_ylabel("Robot Y (m): down is positive")
    ax.invert_xaxis()
    ax.invert_yaxis()
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True)
    ax.set_title("PCB sensor IDs in robot base frame")
    fig.tight_layout()
    if save_image:
        COORDINATES_DIR.mkdir(parents=True, exist_ok=True)
        img_path = COORDINATES_DIR / "sensor_array_visualization.png"
        fig.savefig(img_path, dpi=150)
        print(f"Saved visualization image: {img_path}")
    if show:
        plt.show()
    plt.close(fig)


def save_to_csv(coords, filename=None):
    output = COORDINATES_DIR / "sensor_positions.csv" if filename is None else filename
    output.parent.mkdir(parents=True, exist_ok=True)
    with open(output, "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("x", "y", "z"))
        writer.writerows(coords)
    print(f"Saved {len(coords)} sensors: {output}")


def main(visualize=True, show=False):
    coords = generate_sensor_coordinates(
        (SENSOR_1_X_MM / 1000, SENSOR_1_Y_MM / 1000, SENSOR_Z_MM / 1000),
        SENSOR_PITCH_X_MM / 1000, SENSOR_PITCH_Y_MM / 1000,
        SENSOR_ROWS, SENSOR_COLS,
    )
    save_to_csv(coords)
    if visualize:
        visualize_sensor_array(coords, show=show)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-visualize", action="store_true", help="Skip generating image")
    parser.add_argument("--show", action="store_true", help="Display interactive plot window")
    args = parser.parse_args()
    main(visualize=not args.no_visualize, show=args.show)
