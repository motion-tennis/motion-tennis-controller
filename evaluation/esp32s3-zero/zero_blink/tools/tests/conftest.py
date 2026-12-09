# SPDX-License-Identifier: MIT
"""Makes the tools importable and keeps matplotlib off any display."""

import os
import sys
from pathlib import Path

os.environ.setdefault("MPLBACKEND", "Agg")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
