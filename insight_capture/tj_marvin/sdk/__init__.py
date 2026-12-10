"""Vendor MARVIN kinematics SDK (``fx_kine.py`` + ``libKine.so``, Linux x86_64),
copied verbatim from TJ_teleoperation_pico src/tj_marvin/sdk. The module loads
its shared library from its own directory: keep the two files side by side."""

from pathlib import Path

SDK_DIR = Path(__file__).resolve().parent
