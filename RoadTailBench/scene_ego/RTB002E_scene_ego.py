#!/usr/bin/env python3
"""RTB002E ablation entry; reuse the validated RTB002 scene controller."""

import runpy
from pathlib import Path


_SOURCE = Path(__file__).with_name("RTB002_scene_ego.py")


def main():
    runpy.run_path(str(_SOURCE), run_name="__main__")


if __name__ == "__main__":
    main()
