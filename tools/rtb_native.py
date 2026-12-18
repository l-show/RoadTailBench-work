#!/usr/bin/env python3
"""Direct entry to the same native CLI exposed by root rtb.py."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rtb_native.cli import entrypoint

if __name__ == '__main__':
    entrypoint()
