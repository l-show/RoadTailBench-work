#!/usr/bin/env python3
"""Internal isolated report worker; JSON input comes from the local console."""
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rtb_web.results import build_report

if __name__=='__main__':
    data=json.load(sys.stdin)
    build_report(data['folders'],Path(data['target']),data['model'],data['scene'])
