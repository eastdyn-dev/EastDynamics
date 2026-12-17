"""Correlate a MoTeC log: laps, the comparison on the logged line, and a grip / aero / power fit.

    python motec_correlation.py session.ld car.eastlap
"""
import sys
from eastdynamics import Project

log = sys.argv[1]
p = Project(sys.argv[2] if len(sys.argv) > 2 else "mycar.eastlap")   # the car the log was driven with
info = p.log_info(log)
print("channels:", len(info["channels"]), "mapping:", {k: v for k, v in info["mapping"].items() if v})
for lap in info["laps"]:
    print(f"  lap {lap['lap']}: {lap['time']:.3f} s{'' if lap['complete'] else ' (partial)'}")
cmp = p.log_compare(log)
print(f"\nlap {cmp['lap']}: logged {cmp['log_lap_time']:.3f} s, simulated on the logged line {cmp['sim_lap_time']:.3f} s")
for row in cmp["rows"]:
    print(f"  {row['channel']:14s} RMS {row['rms']:8.3f} {row['unit']:6s} bias {row['bias']:8.3f}  r {row['r']:.3f}")
fit = p.log_fit(log, aero=True, power=True, save="fitted.eastlap")
print("\nfit:", *fit["notes"], sep="\n  ")
