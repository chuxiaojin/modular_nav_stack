import contextlib
import io
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import patch

from tools.visualize import _direction_runs, _footprint, _sample_poses, load_map, load_path, load_summary, main


MAP_METADATA = "# width=3,height=2,resolution=0.5,origin_x=-1.25,origin_y=3\n"
MAP_ROWS = "0,1,2\n2,1,0\n"
PATH_HEADER = "x,y,yaw,direction,steering_angle,accumulated_length\n"
PATH_ROWS = "-1,3.25,0.25,1,0.1,0\n-0.5,3.5,0.5,-1,-0.1,0.5\n-0.75,3.5,0.5,0,0,0.75\n"
SUMMARY = (
    "status=SUCCESS\nmessage=note=a\\nsecond line\n"
    "vehicle_wheelbase=2.5\nvehicle_width=1.8\n"
    "vehicle_front_overhang=0.8\nvehicle_rear_overhang=0.7\n"
    "safety_margin=0.2\ngoal_x=-0.6\ngoal_y=3.6\ngoal_yaw=0.3\n"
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

    def test_load_map_rejects_blank_rows(self):
        for rows in ("0,1,2\n\n2,1,0\n", "0,1,2\n \t\n2,1,0\n"):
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
            "y,x,yaw,direction,steering_angle,accumulated_length\n",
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

    def test_load_path_rejects_zero_direction_before_terminal(self):
        rows = "0,0,0,1,0,0\n1,0,0,0,0,1\n2,0,0,0,0,2\n"
        with self.assertRaises(ValueError):
            load_path(self.write_fixture("path.csv", PATH_HEADER + rows))

    def test_direction_runs_include_switches_and_terminal_edge(self):
        rows = (
            "0,1,0,1,0,0\n1,1,0,1,0,1\n2,1,0,-1,0,2\n"
            "1,2,0,-1,0,3\n0,2,0,1,0,4\n1,3,0,1,0,5\n2,3,0,0,0,6\n"
        )
        points = load_path(self.write_fixture("path.csv", PATH_HEADER + rows))
        runs = [(direction, [(point.x, point.y) for point in run])
                for direction, run in _direction_runs(points)]
        self.assertEqual(runs, [
            (1, [(0, 1), (1, 1), (2, 1)]),
            (-1, [(2, 1), (1, 2), (0, 2)]),
            (1, [(0, 2), (1, 3), (2, 3)]),
        ])

    def test_sample_poses_limits_headings_and_footprints_but_keeps_endpoints(self):
        rows = (
            "0,0,0,1,0,0\n1,0,0,1,0,1\n2,0,0,1,0,2\n3,0,0,1,0,3\n4,0,0,1,0,4\n"
            "5,0,0,1,0,5\n6,0,0,1,0,6\n7,0,0,1,0,7\n8,0,0,1,0,8\n9,0,0,1,0,9\n"
            "10,0,0,1,0,10\n11,0,0,1,0,11\n12,0,0,1,0,12\n13,0,0,1,0,13\n14,0,0,1,0,14\n"
            "15,0,0,1,0,15\n16,0,0,1,0,16\n17,0,0,1,0,17\n18,0,0,1,0,18\n19,0,0,1,0,19\n"
            "20,0,0,1,0,20\n21,0,0,1,0,21\n22,0,0,1,0,22\n23,0,0,1,0,23\n24,0,0,1,0,24\n"
            "25,0,0,0,0,25\n"
        )
        points = load_path(self.write_fixture("path.csv", PATH_HEADER + rows))
        for limit in (24, 8):
            with self.subTest(limit=limit):
                sample = _sample_poses(points, limit)
                self.assertEqual(len(sample), limit)
                self.assertEqual((sample[0].x, sample[-1].x), (0, 25))
                self.assertEqual(sorted({pose.x for pose in sample}), [pose.x for pose in sample])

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

    def test_footprint_includes_margin_on_each_edge(self):
        rear, length, width = _footprint(load_summary(self.write_fixture("summary.txt", SUMMARY)))
        for actual, expected in zip((-rear, length - rear, -width / 2, width / 2),
                                    (-0.9, 3.5, -1.1, 1.1)):
            self.assertAlmostEqual(actual, expected)

    def test_footprint_rejects_invalid_margin(self):
        for margin in ("-0.1", "nan", "inf", "1.7e308"):
            with self.subTest(margin=margin), self.assertRaises(ValueError):
                fixture = self.write_fixture("summary.txt", SUMMARY.replace("margin=0.2", f"margin={margin}"))
                _footprint(load_summary(fixture))

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "requires visualization dependencies")
    def test_plot_marks_requested_goal_endpoint_and_inflated_footprints(self):
        import matplotlib
        matplotlib.use("Agg")
        from matplotlib import pyplot

        args = self.cli_args() + ["--show-footprints"]
        self.write_fixture("summary.txt", SUMMARY)
        markers = {}
        footprints = []

        def read_rendered_artists():
            axes = pyplot.gca()
            for line in axes.lines:
                if len(line.get_xdata()) == 1:
                    markers[line.get_label()] = (line.get_xdata()[0], line.get_ydata()[0])
            for rectangle in axes.patches:
                footprints.append((*rectangle.get_xy(), rectangle.get_width(), rectangle.get_height()))

        with patch.object(pyplot, "show", read_rendered_artists):
            self.assertEqual(main(args), 0)
        self.assertEqual(markers, {"Start": (-1, 3.25), "Path endpoint": (-0.75, 3.5),
                                   "Requested goal": (-0.6, 3.6)})
        self.assertEqual(len(footprints), 3)
        for footprint in footprints:
            for actual, expected in zip(footprint, (-0.9, -1.1, 4.4, 2.2)):
                self.assertAlmostEqual(actual, expected)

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

    def test_main_reports_plot_import_errors_with_the_underlying_diagnostic(self):
        args = self.cli_args()
        for error in (
            ImportError("could not initialize pyplot"),
            ModuleNotFoundError("missing backend module", name="matplotlib.backends.backend_agg"),
        ):
            with self.subTest(error=error):
                with patch.dict(sys.modules, {"matplotlib": ModuleType("matplotlib")}):
                    with patch("tools.visualize._plot", side_effect=error):
                        with contextlib.redirect_stderr(io.StringIO()) as stderr:
                            self.assertNotEqual(main(args), 0)
                self.assertEqual(stderr.getvalue(), f"visualize: {error}\n")

    def test_main_reports_missing_transitive_dependency_during_matplotlib_import(self):
        real_import = __import__

        def import_with_missing_dependency(name, *args, **kwargs):
            if name == "matplotlib":
                raise ModuleNotFoundError("No module named 'numpy'", name="numpy")
            return real_import(name, *args, **kwargs)

        with patch("builtins.__import__", side_effect=import_with_missing_dependency):
            with contextlib.redirect_stderr(io.StringIO()) as stderr:
                self.assertNotEqual(main(self.cli_args()), 0)
        self.assertEqual(stderr.getvalue(), "visualize: No module named 'numpy'\n")
