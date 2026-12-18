#!/usr/bin/env python3
"""RTB026E ablation entry; reuse the validated RTB026 scene controller."""

import runpy
from pathlib import Path


_SOURCE = Path(__file__).with_name("RTB026_scene_ego.py")


def main():
    runpy.run_path(str(_SOURCE), run_name="__main__")


if __name__ == "__main__":
    main()
