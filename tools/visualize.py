"""Plot the map and path artifacts written by basic_demo."""

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import re
import sys


MAP_KEYS = {"width", "height", "resolution", "origin_x", "origin_y"}
PATH_COLUMNS = ("x", "y", "yaw", "direction", "steering_angle", "accumulated_length")


@dataclass(frozen=True)
class MapData:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    cells: tuple[tuple[int, ...], ...]

    @property
    def shape(self) -> tuple[int, int]:
        return self.height, self.width

    @property
    def extent(self) -> tuple[float, float, float, float]:
        return (
            self.origin_x, self.origin_x + self.width * self.resolution,
            self.origin_y, self.origin_y + self.height * self.resolution,
        )


@dataclass(frozen=True)
class PathRecord:
    x: float
    y: float
    yaw: float
    direction: int
    steering_angle: float
    accumulated_length: float


def _read_key_values(fields, description):
    values = {}
    for field in fields:
        key, separator, value = field.partition("=")
        if not separator or not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", key):
            raise ValueError(f"invalid {description} entry {field!r}")
        if key in values:
            raise ValueError(f"duplicate {description} key {key!r}")
        values[key] = value
    return values


def _read_int(value, field):
    if not re.fullmatch(r"[+-]?[0-9]+", value.strip()):
        raise ValueError(f"{field} must be an integer")
    return int(value)


def _read_float(value, field):
    try:
        number = float(value)
    except ValueError:
        raise ValueError(f"{field} must be a finite number") from None
    if not math.isfinite(number):
        raise ValueError(f"{field} must be a finite number")
    return number


def load_map(filename: str | Path) -> MapData:
    with Path(filename).open(encoding="utf-8") as source:
        header = source.readline()
        if not header.startswith("# "):
            raise ValueError("map must start with a metadata line")
        metadata = _read_key_values(header[2:].rstrip("\n").split(","), "map metadata")
        if metadata.keys() != MAP_KEYS:
            raise ValueError("map metadata must contain width, height, resolution, origin_x and origin_y")
        width = _read_int(metadata["width"], "map width")
        height = _read_int(metadata["height"], "map height")
        resolution = _read_float(metadata["resolution"], "map resolution")
        origin_x = _read_float(metadata["origin_x"], "map origin_x")
        origin_y = _read_float(metadata["origin_y"], "map origin_y")
        if width <= 0 or height <= 0 or resolution <= 0:
            raise ValueError("map width, height and resolution must be positive")

        rows = []
        for line_number, line in enumerate(source, start=2):
            if len(rows) == height:
                raise ValueError(f"map contains more than {height} rows")
            fields = line.rstrip("\n").split(",")
            if len(fields) != width:
                raise ValueError(f"map line {line_number} must contain {width} cells")
            row = tuple(_read_int(field, f"cell on map line {line_number}") for field in fields)
            if any(cell not in (0, 1, 2) for cell in row):
                raise ValueError(f"map line {line_number} contains a cell outside 0, 1 or 2")
            rows.append(row)
        if len(rows) != height:
            raise ValueError(f"map must contain {height} rows, found {len(rows)}")

    return MapData(width, height, resolution, origin_x, origin_y, tuple(rows))


def load_path(filename: str | Path) -> list[PathRecord]:
    points = []
    try:
        with Path(filename).open(encoding="utf-8", newline="") as source:
            reader = csv.reader(source, strict=True)
            header = next(reader, [])
            if tuple(header) != PATH_COLUMNS:
                raise ValueError(f"path header must be {','.join(PATH_COLUMNS)}")

            previous_length = 0.0
            for fields in reader:
                if points and points[-1].direction == 0:
                    raise ValueError("path direction may be 0 only on the terminal record")
                if len(fields) != len(header):
                    raise ValueError(f"path line {reader.line_num} must contain {len(header)} fields")
                row = dict(zip(header, fields))
                try:
                    direction = _read_int(row["direction"], "direction")
                    if direction not in (-1, 0, 1):
                        raise ValueError("direction must be -1, 0 or 1")
                    length = _read_float(row["accumulated_length"], "accumulated_length")
                    if length < previous_length:
                        raise ValueError("accumulated_length must be nonnegative and nondecreasing")
                    point = PathRecord(
                        _read_float(row["x"], "x"),
                        _read_float(row["y"], "y"),
                        _read_float(row["yaw"], "yaw"),
                        direction,
                        _read_float(row["steering_angle"], "steering_angle"),
                        length,
                    )
                except ValueError as error:
                    raise ValueError(f"path line {reader.line_num}: {error}") from None
                points.append(point)
                previous_length = length
    except csv.Error as error:
        raise ValueError(f"invalid path CSV: {error}") from None

    if points and points[-1].direction != 0:
        raise ValueError("terminal path direction must be 0")
    return points


def load_summary(filename: str | Path) -> dict[str, str]:
    with Path(filename).open(encoding="utf-8") as source:
        return _read_key_values((line.rstrip("\n") for line in source), "summary")


def _footprint(summary):
    keys = ("vehicle_wheelbase", "vehicle_width", "vehicle_front_overhang", "vehicle_rear_overhang")
    for key in keys:
        if key not in summary:
            raise ValueError(f"summary is missing {key}")
    wheelbase, width, front_overhang, rear_overhang = (
        _read_float(summary[key], key) for key in keys
    )
    if wheelbase <= 0 or width <= 0:
        raise ValueError("vehicle_wheelbase and vehicle_width must be positive")
    if front_overhang < 0 or rear_overhang < 0:
        raise ValueError("vehicle_front_overhang and vehicle_rear_overhang must be nonnegative")
    margin = _read_float(summary.get("safety_margin", "0"), "safety_margin")
    if margin < 0:
        raise ValueError("safety_margin must be nonnegative")
    rear = rear_overhang + margin
    length = (wheelbase + front_overhang + margin) + rear
    width = 2 * (width / 2 + margin)
    if not math.isfinite(length) or not math.isfinite(width):
        raise ValueError("inflated vehicle dimensions must be finite")
    return rear, length, width


def _direction_runs(points):
    # The direction belongs to the segment leaving a point. The terminal 0 closes a run.
    start = 0
    for end in range(1, len(points)):
        direction = points[start].direction
        if points[end].direction != direction:
            if direction != 0:
                yield direction, points[start:end + 1]
            start = end


def _sample_poses(points, limit):
    if len(points) <= limit:
        return points
    return [points[index * (len(points) - 1) // (limit - 1)] for index in range(limit)]


def _plot(matplotlib, grid, points, footprint, requested_goal, output):
    if output is not None:
        matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.patches import Patch, Rectangle
    from matplotlib.transforms import Affine2D

    cell_colors = ("#f5f4ee", "#364049", "#b3beca")
    cell_labels = ("Free", "Occupied", "Unknown")
    direction_styles = {1: ("Forward", "#145eb8", "-"), -1: ("Reverse", "#b74d09", "--")}
    figure, axes = plt.subplots(figsize=(10, 7), layout="constrained")
    try:
        axes.imshow(
            grid.cells, origin="lower", extent=grid.extent, interpolation="nearest",
            cmap=ListedColormap(cell_colors), norm=BoundaryNorm((-0.5, 0.5, 1.5, 2.5), 3),
        )
        plotted_directions = set()
        for direction, run in _direction_runs(points):
            label, color, linestyle = direction_styles[direction]
            axes.plot(
                [point.x for point in run], [point.y for point in run],
                color=color, linestyle=linestyle, linewidth=2.2, zorder=3,
                label=label if direction not in plotted_directions else None,
            )
            plotted_directions.add(direction)

        if footprint is not None:
            rear_overhang, length, width = footprint
            for pose in _sample_poses(points, 8):
                transform = Affine2D().rotate(pose.yaw).translate(pose.x, pose.y)
                axes.add_patch(Rectangle(
                    (-rear_overhang, -width / 2), length, width,
                    transform=transform + axes.transData,
                    facecolor="none", edgecolor="#345061", alpha=0.65, zorder=2,
                ))

        headings = _sample_poses(points, 24)
        arrow_length = grid.resolution * max(0.6, 0.035 * min(grid.shape))
        axes.quiver(
            [pose.x for pose in headings], [pose.y for pose in headings],
            [arrow_length * math.cos(pose.yaw) for pose in headings],
            [arrow_length * math.sin(pose.yaw) for pose in headings],
            angles="xy", scale_units="xy", scale=1, width=0.003, color="#213442", zorder=4,
        )
        axes.plot(points[0].x, points[0].y, "o", label="Start", color="#15764e",
                  markeredgecolor="white", markersize=8, zorder=5)
        axes.plot(points[-1].x, points[-1].y, "o", label="Path endpoint", markerfacecolor="none",
                  markeredgecolor="#145eb8", markeredgewidth=2, markersize=13, zorder=5)
        if requested_goal is not None:
            gx, gy, yaw = requested_goal
            axes.plot(gx, gy, "*", label="Requested goal", color="#813a88",
                      markeredgecolor="white", markersize=10, zorder=6)
            axes.quiver(gx, gy, arrow_length * math.cos(yaw), arrow_length * math.sin(yaw),
                        angles="xy", scale_units="xy", scale=1, width=0.004, color="#813a88", zorder=5)

        handles, _ = axes.get_legend_handles_labels()
        handles.extend(Patch(facecolor=color, edgecolor="#606a74", label=label)
                       for label, color in zip(cell_labels, cell_colors))
        axes.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.02, 1))
        axes.set(xlabel="World x (m)", ylabel="World y (m)", aspect="equal")

        if output is None:
            plt.show()
        else:
            output.parent.mkdir(parents=True, exist_ok=True)
            figure.savefig(output, format="png", dpi=150)
    finally:
        plt.close(figure)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="map.csv from basic_demo")
    parser.add_argument("--path", type=Path, required=True, help="path.csv from basic_demo")
    parser.add_argument("--output", type=Path, help="save a PNG instead of showing the plot")
    parser.add_argument("--show-footprints", action="store_true",
                        help="draw vehicle footprints using summary.txt beside the path")
    try:
        args = parser.parse_args(argv)
    except SystemExit as error:
        return error.code

    try:
        grid = load_map(args.map)
        points = load_path(args.path)
        if len(points) < 2:
            raise ValueError("plotting requires at least two path points")
        left, right, bottom, top = grid.extent
        if not (math.isfinite(right) and math.isfinite(top) and left < right and bottom < top):
            raise ValueError("map extent must have finite, positive spans")
        summary_file = args.path.with_name("summary.txt")
        summary = load_summary(summary_file) if args.show_footprints or summary_file.exists() else {}
        footprint = _footprint(summary) if args.show_footprints else None
        goal_keys = ("goal_x", "goal_y", "goal_yaw")
        requested_goal = None
        if any(key in summary for key in goal_keys):
            if not all(key in summary for key in goal_keys):
                raise ValueError("summary goal requires goal_x, goal_y and goal_yaw")
            requested_goal = tuple(_read_float(summary[key], key) for key in goal_keys)

        try:
            import matplotlib
        except ModuleNotFoundError as error:
            if error.name != "matplotlib":
                raise
            print("visualize: Matplotlib could not be imported. Install it with:", file=sys.stderr)
            print("python3 -m pip install -r requirements-visualization.txt", file=sys.stderr)
            return 1

        _plot(matplotlib, grid, points, footprint, requested_goal, args.output)
    except Exception as error:
        print(f"visualize: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
