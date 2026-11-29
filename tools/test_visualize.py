import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from tools.visualize import load_map, load_path, load_summary, main


MAP_METADATA = "# width=3,height=2,resolution=0.5,origin_x=-1.25,origin_y=3\n"
MAP_ROWS = "0,1,2\n2,1,0\n"
PATH_HEADER = "x,y,yaw,direction,steering_angle,accumulated_length\n"
PATH_ROWS = "-1,3.25,0.25,1,0.1,0\n-0.5,3.5,0.5,-1,-0.1,0.5\n-0.75,3.5,0.5,0,0,0.75\n"
SUMMARY = (
    "status=SUCCESS\nmessage=note=a\\nsecond line\n"
    "vehicle_wheelbase=2.5\nvehicle_width=1.8\n"
    "vehicle_front_overhang=0.8\nvehicle_rear_overhang=0.7\n"
)
INSTALL_COMMAND = "python3 -m pip install -r requirements-visualization.txt"


class VisualizeTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)

    def write_fixture(self, name, content):
        filename = self.directory / name
        filename.write_text(content, encoding="utf-8")
        return filename

    def cli_args(self, path_rows=PATH_ROWS):
        map_file = self.write_fixture("map.csv", MAP_METADATA + MAP_ROWS)
        path_file = self.write_fixture("path.csv", PATH_HEADER + path_rows)
        return ["--map", str(map_file), "--path", str(path_file)]

    def test_load_map_preserves_metadata_and_row_order(self):
        grid = load_map(self.write_fixture("map.csv", MAP_METADATA + MAP_ROWS))
        self.assertEqual(grid.shape, (2, 3))
        self.assertEqual((grid.width, grid.height), (3, 2))
        self.assertEqual((grid.resolution, grid.origin_x, grid.origin_y), (0.5, -1.25, 3.0))
        self.assertEqual([list(row) for row in grid.cells], [[0, 1, 2], [2, 1, 0]])

    def test_load_map_rejects_invalid_metadata(self):
        for metadata in (
            "",
            MAP_METADATA.replace(",origin_y=3", ""),
            MAP_METADATA.replace(",origin_y=3", ",origin_x=3"),
            MAP_METADATA.replace("height=2", "height=2,height=2"),
            MAP_METADATA.replace("height=2", "height=2,extra=0"),
            MAP_METADATA.replace("width=3", "width=3.0"),
            MAP_METADATA.replace("width=3", "width=0"),
            MAP_METADATA.replace("height=2", "height=-2"),
            MAP_METADATA.replace("resolution=0.5", "resolution=0"),
            MAP_METADATA.replace("resolution=0.5", "resolution=inf"),
            MAP_METADATA.replace("origin_x=-1.25", "origin_x=nan"),
        ):
            with self.subTest(metadata=metadata):
                with self.assertRaises(ValueError):
                    load_map(self.write_fixture("map.csv", metadata + MAP_ROWS))

    def test_load_map_rejects_wrong_shape_and_cells(self):
        for rows in (
            "0,1,2\n2,1\n",
            "0,1,2\n",
            MAP_ROWS + "0,0,0\n",
            "0,1.0,2\n2,1,0\n",
            "0,0_1,2\n2,1,0\n",
            "0,3,2\n2,1,0\n",
        ):
            with self.subTest(rows=rows):
                with self.assertRaises(ValueError):
                    load_map(self.write_fixture("map.csv", MAP_METADATA + rows))

    def test_load_path_parses_all_columns_and_directions(self):
        points = load_path(self.write_fixture("path.csv", PATH_HEADER + PATH_ROWS))
        first = points[0]
        self.assertEqual((first.x, first.y, first.yaw), (-1.0, 3.25, 0.25))
        self.assertEqual((first.steering_angle, first.accumulated_length), (0.1, 0.0))
        self.assertEqual([point.direction for point in points], [1, -1, 0])
        self.assertEqual(points[-1].accumulated_length, 0.75)

    def test_load_path_accepts_header_only(self):
        self.assertEqual(load_path(self.write_fixture("path.csv", PATH_HEADER)), [])

    def test_load_path_rejects_wrong_columns(self):
        for header in (
            "x,y,yaw,direction,accumulated_length\n",
            PATH_HEADER.replace("steering_angle", "direction"),
            PATH_HEADER.rstrip("\n") + ",extra\n",
        ):
            with self.subTest(header=header):
                with self.assertRaises(ValueError):
                    load_path(self.write_fixture("path.csv", header + PATH_ROWS))

    def test_load_path_rejects_invalid_values_and_lengths(self):
        for rows in (
            PATH_ROWS.replace("-1,3.25", "nan,3.25"),
            PATH_ROWS.replace("0.25,1", "inf,1"),
            PATH_ROWS.replace("1,0.1", "1,inf"),
            PATH_ROWS.replace("1,0.1", "2,0.1"),
            PATH_ROWS.replace("1,0.1", "1.0,0.1"),
            PATH_ROWS.replace("0.1,0\n", "0.1,-0.1\n"),
            PATH_ROWS.replace("0.1,0\n", "0.1,1\n"),
            PATH_ROWS.replace("0,0,0.75", "0,0,inf"),
            PATH_ROWS.replace("0,0,0.75", "-1,0,0.75"),
            PATH_ROWS.replace("0,0,0.75", "0,0"),
            PATH_ROWS.replace("0,0,0.75", "0,0,0.75,0"),
        ):
            with self.subTest(rows=rows):
                with self.assertRaises(ValueError):
                    load_path(self.write_fixture("path.csv", PATH_HEADER + rows))

    def test_load_summary_preserves_strings_and_equals_in_values(self):
        summary = load_summary(self.write_fixture("summary.txt", SUMMARY + "empty=\n"))
        self.assertEqual(summary["status"], "SUCCESS")
        self.assertEqual(summary["message"], "note=a\\nsecond line")
        self.assertEqual(summary["vehicle_width"], "1.8")
        self.assertEqual(summary["empty"], "")

    def test_load_summary_rejects_malformed_and_duplicate_keys(self):
        for line in ("missing_delimiter\n", "=missing_key\n", "bad key=0\n", "status=FAIL\n"):
            with self.subTest(line=line):
                with self.assertRaises(ValueError):
                    load_summary(self.write_fixture("summary.txt", SUMMARY + line))

    def test_main_returns_zero_for_help_and_two_for_misuse(self):
        with patch.dict(sys.modules, {"matplotlib": None}):
            with contextlib.redirect_stdout(io.StringIO()) as stdout:
                self.assertEqual(main(["--help"]), 0)
            self.assertIn("--show-footprints", stdout.getvalue())
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main([]), 2)

    def test_main_validates_path_and_footprints_before_matplotlib(self):
        with patch.dict(sys.modules, {"matplotlib": None}):
            with contextlib.redirect_stderr(io.StringIO()) as stderr:
                self.assertNotEqual(main(self.cli_args(path_rows="")), 0)
            self.assertIn("at least two", stderr.getvalue())
            self.assertNotIn(INSTALL_COMMAND, stderr.getvalue())

            self.write_fixture("summary.txt", SUMMARY.replace("vehicle_width=1.8\n", ""))
            with contextlib.redirect_stderr(io.StringIO()) as stderr:
                self.assertNotEqual(main(self.cli_args() + ["--show-footprints"]), 0)
            self.assertIn("vehicle_width", stderr.getvalue())
            self.assertNotIn(INSTALL_COMMAND, stderr.getvalue())

    def test_main_reports_missing_matplotlib_with_install_command(self):
        self.write_fixture("summary.txt", SUMMARY)
        with patch.dict(sys.modules, {"matplotlib": None}):
            with contextlib.redirect_stderr(io.StringIO()) as stderr:
                self.assertNotEqual(main(self.cli_args() + ["--show-footprints"]), 0)
        self.assertIn(INSTALL_COMMAND, stderr.getvalue().splitlines())
        self.assertNotIn("Traceback", stderr.getvalue())
