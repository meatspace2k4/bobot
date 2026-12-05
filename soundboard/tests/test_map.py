#!/usr/bin/env python3
"""Unit tests for the mapper's map file.
  PYTHONPATH=../third_party/depth-anything-3/src ../.venv-perc/bin/python -m unittest tests/test_map.py"""
import json, sys, tempfile, unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mapper"))
import mapper


class MapFile(unittest.TestCase):
    def grid(self):
        g = mapper.Grid()
        g.L = {(0, 0): -0.4, (1, 0): -3.5, (5, 2): 0.85, (5, 3): 3.5, (9, 9): 0.0}
        g.frames = 7
        return g

    def test_saved_map_loads_back_the_same(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "room.json"
            self.grid().save(path)
            g = mapper.Grid()
            g.load(path)
        self.assertEqual(g.L, {(0, 0): -0.4, (1, 0): -3.5, (5, 2): 0.85, (5, 3): 3.5})     # unknown cells are not kept
        self.assertEqual(g.frames, 7)
        self.assertEqual(sorted(g.cells()), [[0, 0, 0], [1, 0, 0], [5, 2, 1], [5, 3, 1]])
        self.assertEqual(g.rev, 1)      # the page draws the loaded map

    def test_file_is_what_the_simulators_read(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "room.json"
            self.grid().save(path)
            m = json.loads(path.read_text())
        self.assertEqual((m["res"], m["top"]), (mapper.RES, mapper.BODY_TOP))
        self.assertEqual(sorted(c[:2] for c in m["cells"] if c[2] > 0), [[5, 2], [5, 3]])

    def test_a_route_is_planned_on_a_loaded_map(self):
        g = mapper.Grid()
        g.L = {(i, j): -1.0 for i in range(0, 30) for j in range(-5, 6)}
        g.L[(15, 0)] = 3.5
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "room.json"
            g.save(path)
            h = mapper.Grid()
            h.load(path)
        out = h.heading(0.5, 0.0, 2.5, 0.0)
        self.assertTrue(out["reached"])
        self.assertTrue(all(abs(p["x"] - 1.5) > mapper.CLEARANCE * mapper.RES or abs(p["y"]) > mapper.CLEARANCE * mapper.RES for p in out["path"]))

    def test_other_cell_size_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "room.json"
            path.write_text(json.dumps({"res": 0.05, "top": 0.6, "frames": 1, "cells": []}))
            with self.assertRaises(SystemExit):
                mapper.Grid().load(path)


if __name__ == "__main__":
    unittest.main()
