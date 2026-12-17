"""Yaw-rate response time and gain against speed, multibody car (ctypes), with the 15-DOF comparison at 50 km/h."""
import sys
from eastdynamics import Project

CAR = sys.argv[1] if len(sys.argv) > 1 else "mycar.eastlap"   # your car file: EastDynamics has no built-in car

p = Project(CAR)
car = p.multibody_car()
for v in (30, 50, 70, 90):
    r = car.step_steer(speed_kmh=v, rack_mm=4, duration=3)
    print(f"{v} km/h: yaw rate {r['yaw_rate_ss']:.2f} deg/s, ay {r['ay_ss']:.3f} g, response {1000 * r['yaw_rate_response_time']:.0f} ms, overshoot {r['yaw_rate_overshoot_pct']:.1f} %")
cmp = p.compare_step(50, 6)
for row in cmp["rows"]:
    if row["channel"] in ("yaw_rate", "ay", "roll", "steering_torque", "Fz_FL", "Fz_RL"):
        print(f"  {row['channel']:16s} 15-DOF {row['dof15']:9.3f}  multibody {row['multibody']:9.3f} {row['unit']}")
