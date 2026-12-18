#!/usr/bin/env python3
"""Check isolated native imports/assets without starting CARLA or GPU inference."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rtb_native.cli import entrypoint

if __name__ == '__main__':
    entrypoint(['check'] + sys.argv[1:])
