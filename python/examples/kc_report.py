"""K&C report of the multibody car: rigid joints against a compliant build (5 kN/mm pickups, ball joints, toe links)."""
import sys
from eastdynamics import Project

CAR = sys.argv[1] if len(sys.argv) > 1 else "mycar.eastlap"   # your car file: EastDynamics has no built-in car

for label, k in (("rigid", 0), ("compliant", 5000)):
    p = Project(CAR)
    for f in ("PickupRadial", "BallJoint", "ToeLink"):
        p.set(f"Vehicle.Compliance.{f}", k)
    kc = p.multibody("kc", points=21)
    print(f"\n{label}:")
    for key in ("camber_gain_FL", "bump_steer_FL", "roll_camber_FL", "roll_steer_FL", "camber_compliance_lat_FL", "toe_compliance_lat_FL",
                "lateral_compliance_FL", "toe_compliance_long_FL", "roll_stiffness_front", "roll_stiffness_rear", "anti_dive_pct", "anti_lift_pct", "steering_ratio"):
        print(f"  {key:28s} {kc[key]:10.4f}")
    if kc.channels is not None and hasattr(kc.channels, "to_csv"):
        kc.channels.to_csv(f"kc_{label}.csv", index=False)
