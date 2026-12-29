import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.benchmark_astar import bfs_distance, check_path, main
from modules.astar import astar_search


class BenchmarkChecks(unittest.TestCase):
    def test_manual_detour(self):
        grid = [[0] * 5 for _ in range(5)]
        grid[0][2] = grid[1][2] = 1
        start, goal = (0, 0), (4, 0)
        self.assertEqual(bfs_distance(grid, start, goal), 8)
        path, _ = astar_search(grid, start, goal)
        self.assertTrue(check_path(grid, start, goal, path, 8))
        self.assertFalse(check_path(grid, start, goal, [start, goal], 8))

    def test_unreachable(self):
        grid = [[int(x == 2) for x in range(5)] for _ in range(5)]
        self.assertIsNone(bfs_distance(grid, (0, 0), (4, 0)))
        path, _ = astar_search(grid, (0, 0), (4, 0))
        self.assertTrue(check_path(grid, (0, 0), (4, 0), path, None))

    def test_main_writes_report_and_summary_csv(self):
        """cases 键已由 campus 改为 station/manual_detour/unreachable，CLI 不得再 KeyError。"""
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "benchmark"
            argv = ["benchmark_astar.py", "--repeats", "1", "--output", str(out)]
            with patch.object(sys, "argv", argv):
                main()
            report = json.loads((out / "report.json").read_text(encoding="utf-8"))
            self.assertEqual(set(report["cases"]), {"station", "manual_detour", "unreachable"})
            with (out / "summary.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual({r["case"] for r in rows}, set(report["cases"]))
            self.assertTrue(all(r["verified"] == "True" for r in rows))


if __name__ == "__main__":
    unittest.main()
