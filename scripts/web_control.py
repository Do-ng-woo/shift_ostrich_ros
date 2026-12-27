#!/usr/bin/env python3
"""Run the local ShiftOstrich hardware and walking control panel."""

import sys
from pathlib import Path

folder = Path(__file__).resolve().parent
root = folder.parent if (folder.parent / "core").is_dir() else folder
sys.path.insert(0, str(root))
from core.web_controller import main

if __name__ == "__main__":
  main()
