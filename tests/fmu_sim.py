# Simulates an FMU with constant inputs and prints the final outputs as name=value lines.
import sys
from fmpy import simulate_fmu, read_model_description
from fmpy.validation import validate_fmu
fmu, sw, thr, v0, stop = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
problems = validate_fmu(fmu)
print("validation_problems=%d" % len(problems))
for p in problems: print("problem:", p)
md = read_model_description(fmu)
outs = [v.name for v in md.modelVariables if v.causality == 'output']
r = simulate_fmu(fmu, fmi_type='CoSimulation', start_values={'steering_wheel': sw, 'throttle': thr, 'initial_speed': v0}, stop_time=stop, output_interval=0.01, output=outs)
last = r[-1]
for n in outs: print("%s=%r" % (n, float(last[n])))
print("rows=%d" % len(r))
