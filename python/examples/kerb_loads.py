"""Peak suspension member loads over a 30 mm sawtooth kerb at 40-70 km/h (multibody car, direct ctypes)."""
import sys
from eastdynamics import Project

CAR = sys.argv[1] if len(sys.argv) > 1 else "mycar.eastlap"   # your car file: EastDynamics has no built-in car

car = Project(CAR).multibody_car()
print(car.build_info)
for v in (40, 50, 60, 70):
    r = car.kerb(speed_kmh=v, height_mm=30, side="left")
    print(f"{v} km/h: Fz FL max {r['Fz_max_FL']:.0f} N, wheel lift {1000 * r['wheel_lift_time_FL']:.0f} ms, "
          f"rod {r['peak_load_rod_FL']:.0f} N, lower front leg {r['peak_load_lwb_front_FL']:.0f} N, toe link {r['peak_load_toe_link_FL']:.0f} N")
