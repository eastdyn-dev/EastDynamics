"""Lap time and roll stiffness against the front roll spring rate (15-DOF laps)."""
import sys
from eastdynamics import Project

CAR = sys.argv[1] if len(sys.argv) > 1 else "mycar.eastlap"   # your car file: EastDynamics has no built-in car

p = Project(CAR)
laps = p.sweep("Vehicle.FrontSprings.RollRate", [20, 30, 40, 60], metric="lap_time")
roll = p.sweep("Vehicle.FrontSprings.RollRate", [20, 30, 40, 60], metric="RollStiffness")
print(laps)
print(roll)
