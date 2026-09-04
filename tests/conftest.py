"""Make the /sim reference modules importable from host tests."""

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_SIM = os.path.join(os.path.dirname(_HERE), "sim")
if _SIM not in sys.path:
    sys.path.insert(0, _SIM)
