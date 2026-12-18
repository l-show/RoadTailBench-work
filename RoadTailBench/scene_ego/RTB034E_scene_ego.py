#!/usr/bin/env python3
"""RTB034E ablation entry; reuse the validated RTB034 scene controller."""

import runpy
from pathlib import Path


_SOURCE = Path(__file__).with_name("RTB034_scene_ego.py")


def main():
    runpy.run_path(str(_SOURCE), run_name="__main__")


if __name__ == "__main__":
    main()
