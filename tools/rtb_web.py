#!/usr/bin/env python3
"""Run the local RoadTailBench web console; starts with the queue paused."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rtb_web.server import main

if __name__=='__main__':main()
