"""EastDynamics from Python.

Two ways in:

* ``Project`` drives the command line (EastDynamicsCli.exe) - every simulation of the app: laps (15-DOF with the
  path-following driver or the NMPC, and the multibody car on the same plan), parameter sweeps, car characteristics,
  multibody manoeuvres (K&C rig, kerbs, rough road, steering tests), and MoTeC log comparison and fitting.
* ``MultibodyCar`` (``eastdynamics.chrono``) calls the multibody engine (EastDynamicsChrono.dll) directly through
  ctypes, for fast loops over many manoeuvres without starting a process each time.

Results come back as plain dicts; channels as pandas DataFrames when pandas is installed (else dicts of lists).
"""
from .project import Project, Result, find_cli, read_channels
from .chrono import MultibodyCar, find_chrono_library

__all__ = ["Project", "Result", "MultibodyCar", "find_cli", "find_chrono_library", "read_channels"]
__version__ = "4.0.0"
