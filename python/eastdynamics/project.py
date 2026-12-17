"""EastDynamics projects through the command line (EastDynamicsCli.exe)."""
from __future__ import annotations

import csv
import json
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence


def find_cli() -> List[str]:
    """The command that starts EastDynamicsCli.exe: EASTDYNAMICS_CLI, the install folder, or next to this package."""
    exe = os.environ.get("EASTDYNAMICS_CLI")
    candidates = [exe] if exe else []
    here = os.path.dirname(os.path.abspath(__file__))
    candidates += [
        os.path.join(here, "..", "..", "build", "EastDynamicsCli.exe"),
        os.path.join(here, "..", "..", "EastDynamicsCli.exe"),
        os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "EastDynamics", "EastDynamicsCli.exe"),
        os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "EastDynamics", "EastDynamicsCli.exe"),
    ]
    for c in candidates:
        if c and os.path.isfile(c):
            c = os.path.abspath(c)
            if sys.platform.startswith("win"):
                return [c]
            mono = shutil.which("mono")
            if not mono:
                raise RuntimeError("EastDynamicsCli.exe found but 'mono' is not installed (needed outside Windows)")
            return [mono, c]
    raise RuntimeError("EastDynamicsCli.exe not found: set EASTDYNAMICS_CLI to its path")


def read_channels(path: str):
    """Reads a channel CSV ('name [unit]' header) into a pandas DataFrame (units in .attrs['units']) or a dict."""
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    if not rows:
        return {}
    names, units = [], {}
    for h in rows[0]:
        b = h.rfind("[")
        n = h[:b].strip() if b > 0 else h.strip()
        names.append(n)
        units[n] = h[b + 1:].rstrip("] ") if b > 0 else ""
    body = rows[1:]
    # EastDynamics output files have a second row of units
    def _num(v):
        try:
            float(v)
            return True
        except ValueError:
            return v.strip() == ""
    if body and not any(_num(v) for v in body[0] if v.strip()):
        for n, u in zip(names, body[0]):
            if u and not units.get(n):
                units[n] = u
        body = body[1:]
    cols = {n: [] for n in names}
    for r in body:
        for n, v in zip(names, r):
            try:
                cols[n].append(float(v))
            except ValueError:
                cols[n].append(float("nan"))
    try:
        import pandas as pd
        df = pd.DataFrame(cols)
        df.attrs["units"] = units
        return df
    except ImportError:
        cols["_units"] = units
        return cols


@dataclass
class Result:
    """A command's JSON summary and (when written) its channels."""
    summary: Dict[str, Any]
    channels: Any = None
    extra: Dict[str, Any] = field(default_factory=dict)

    def __getitem__(self, k):
        return self.summary[k]

    def get(self, k, default=None):
        return self.summary.get(k, default)

    def __repr__(self):
        keys = ", ".join(list(self.summary.keys())[:8])
        return f"Result({keys}{', ...' if len(self.summary) > 8 else ''})"


class Project:
    """An EastDynamics project (.eastlap: the car file; EastDynamics has no built-in car, so every run needs one) with field overrides.

    >>> p = Project("mycar.eastlap")
    >>> p.set("Vehicle.Tyres.GripScale", 0.68)
    >>> lap = p.lap()                      # 15-DOF lap
    >>> lap["lap_time"], lap.channels["speed_kmh"].max()
    >>> kc = p.multibody("kc", points=21)   # K&C rig of the multibody car
    """

    def __init__(self, path: Optional[str] = None, cli: Optional[Sequence[str]] = None):
        self.path = os.path.abspath(path) if path else None
        self.overrides: Dict[str, str] = {}
        self.cli = list(cli) if cli else find_cli()

    # ---------------------------------------------------------------- overrides
    def set(self, field_path: str, value) -> "Project":
        """Overrides a project field for every following run, e.g. set("Vehicle.Front.Points[uwb_o].L.Z", 290)."""
        if isinstance(value, bool):
            value = "true" if value else "false"
        elif isinstance(value, (list, tuple)):
            value = ",".join(str(v) for v in value)
        self.overrides[field_path] = str(value)
        return self

    def clear(self) -> "Project":
        self.overrides.clear()
        return self

    def copy(self) -> "Project":
        q = Project.__new__(Project)
        q.path, q.cli, q.overrides = self.path, list(self.cli), dict(self.overrides)
        return q

    # ---------------------------------------------------------------- plumbing
    def _run(self, args: List[str], extra_sets: Optional[Dict[str, Any]] = None, csv_opts: Iterable[str] = ("csv",)):
        cmd = list(self.cli) + args
        if self.path:
            cmd += ["--project", self.path]
        sets = dict(self.overrides)
        for k, v in (extra_sets or {}).items():
            sets[k] = str(v)
        for k, v in sets.items():
            cmd += ["--set", f"{k}={v}"]
        tmp = tempfile.mkdtemp(prefix="ed_")
        files = {}
        for c in csv_opts:
            files[c] = os.path.join(tmp, c + ".csv")
            cmd += ["--" + c, files[c]]
        out = os.path.join(tmp, "out.json")
        cmd += ["--out", out]
        p = subprocess.run(cmd, capture_output=True, text=True)
        if p.returncode != 0:
            raise RuntimeError((p.stderr or p.stdout).strip() or f"EastDynamicsCli failed ({p.returncode})")
        with open(out) as f:
            summary = json.load(f)
        chans = {c: read_channels(fp) for c, fp in files.items() if os.path.isfile(fp)}
        shutil.rmtree(tmp, ignore_errors=True)
        return summary, chans

    # ---------------------------------------------------------------- commands
    def info(self) -> Dict[str, Any]:
        return self._run(["info"], csv_opts=())[0]

    def characteristics(self) -> Dict[str, Any]:
        """Ride / roll / steady-state characteristics (the Car page): frequencies, ride rates, roll stiffness, LLTD..."""
        return self._run(["characteristics"], csv_opts=())[0]

    def lap(self, nmpc: bool = False, multibody: bool = False, **sets) -> Result:
        """A lap of the project's track. nmpc: drive the 15-DOF lap with the NMPC; multibody: also drive the plan with the
        multibody car (summary['multibody'], channels in .extra['multibody'])."""
        args = ["lap"] + (["--nmpc"] if nmpc else []) + (["--multibody"] if multibody else [])
        s, ch = self._run(args, sets, csv_opts=("csv", "mb-csv") if multibody else ("csv",))
        return Result(s, ch.get("csv"), {"multibody": ch.get("mb-csv")} if multibody else {})

    def sweep(self, field_path: str, values: Sequence, metric: str = "lap_time", nmpc: bool = False):
        """One run per value of a field; metric: lap_time, qss_lap_time, energy_kwh or a characteristics field
        (RollStiffness, FrontRideHz, Lltd, ...). Returns a list of (value, metric) and, with pandas, a DataFrame."""
        args = ["sweep", "--param", field_path, "--values", ",".join(str(v) for v in values), "--metric", metric] + (["--nmpc"] if nmpc else [])
        s, _ = self._run(args, csv_opts=())
        rows = [(r["value"], r[metric]) for r in s["rows"]]
        try:
            import pandas as pd
            return pd.DataFrame(rows, columns=[field_path, metric])
        except ImportError:
            return rows

    def multibody(self, kind: str, spec: Optional[Dict[str, Any]] = None, **params) -> Result:
        """A multibody (Project Chrono) manoeuvre: settle, kc, step_steer, sine_steer, freq_sweep, constant_radius,
        straight, kerb, road. Parameters as keyword arguments (speed_kmh=60, rack_mm=6, ...) or a full spec dict."""
        if spec is not None:
            args = ["mb", kind, "--spec", json.dumps(dict(spec, type=kind))]
        else:
            args = ["mb", kind] + [f"{k}={json.dumps(v) if isinstance(v, (dict, list, bool)) else v}" for k, v in params.items()]
        s, ch = self._run(args)
        return Result(s, ch.get("csv"))

    def compare_step(self, speed_kmh: float = 50, rack_mm: float = 6, duration: float = 3.5) -> Result:
        """Step steer in the 15-DOF and multibody engines: steady-state channel means side by side."""
        s, ch = self._run(["compare-step", "--speed", str(speed_kmh), "--rack", str(rack_mm), "--duration", str(duration)], csv_opts=("csv", "csv15"))
        return Result(s, ch.get("csv"), {"dof15": ch.get("csv15")})

    # ---------------------------------------------------------------- run setup, linear model, FMU, parameter files
    def run(self, kind: str = "step", speed_kmh: float = 60, sw_deg: float = 40, torque_nm: float = 4, duration: float = 4,
            script: Optional[str] = None, channels: Optional[Sequence[str]] = None, **sets) -> Result:
        """An open-loop 15-DOF event with the project's run setup: step (steering wheel step), coast (no steering), torque_step
        (hand torque, steering by torque) or release (hands off from a steady turn). script: run-script text (PARAM, OUTPUT, STATE,
        DERIV, EVENT, WRITE) for this run."""
        args = ["run", kind, "--speed", str(speed_kmh), "--sw", str(sw_deg), "--torque", str(torque_nm), "--duration", str(duration)]
        tmp = None
        if script:
            fd, tmp = tempfile.mkstemp(suffix=".txt", prefix="ed_script_")
            with os.fdopen(fd, "w") as f:
                f.write(script)
            args += ["--script", tmp]
        if channels:
            args += ["--channels", ",".join(channels)]
        try:
            s, ch = self._run(args, sets)
        finally:
            if tmp:
                os.remove(tmp)
        return Result(s, ch.get("csv"))

    def linearise(self, speed_kmh: float = 60, ay_g: float = 0, matrices_dir: Optional[str] = None) -> Dict[str, Any]:
        """Trims the car at the speed and lateral acceleration and linearises it: modes (frequency, damping, motion), steady gains,
        state / input / output names; with matrices_dir, A, B, C, D as a MATLAB script and CSV files there."""
        args = ["linearise", "--speed", str(speed_kmh), "--ay", str(ay_g)] + (["--matrices", os.path.abspath(matrices_dir)] if matrices_dir else [])
        return self._run(args, csv_opts=())[0]

    def outputs(self) -> List[Dict[str, Any]]:
        """Every output channel of the 15-DOF model: name, unit, category, description."""
        return self._run(["outputs"], csv_opts=())[0]

    def export_fmu(self, path: str, speed_kmh: float = 60) -> Dict[str, Any]:
        """Writes the vehicle as an FMI 2.0 co-simulation FMU (load it with FMPy, Simulink, Dymola, OpenModelica...)."""
        return self._run(["fmu", "--file", os.path.abspath(path), "--speed", str(speed_kmh)], csv_opts=())[0]

    def export_params(self, path: str) -> Dict[str, Any]:
        """Writes every vehicle and simulation setting as a parameter file (keyword = value with units)."""
        return self._run(["params", "export", "--file", os.path.abspath(path)], csv_opts=())[0]

    def check_params(self, path: str) -> Dict[str, Any]:
        """Reads a parameter file onto the project (not saved) and reports the values set and any problems."""
        return self._run(["params", "check", os.path.abspath(path)], csv_opts=())[0]

    # ---------------------------------------------------------------- logged data
    def log_info(self, log_path: str, mapping: Optional[Dict[str, str]] = None) -> Dict[str, Any]:
        """Channels, the detected channel mapping and the laps of a MoTeC .ld / CSV log."""
        sets = {f"map.{k}": v for k, v in (mapping or {}).items()}
        return self._run(["log-info", os.path.abspath(log_path)], sets, csv_opts=())[0]

    def log_compare(self, log_path: str, lap: Optional[int] = None, multibody: bool = False, mapping: Optional[Dict[str, str]] = None) -> Result:
        """The log against a 15-DOF lap on the logged line: RMS error, bias, correlation per channel, time slip."""
        args = ["log-compare", os.path.abspath(log_path)] + (["--lap", str(lap)] if lap is not None else []) + (["--multibody"] if multibody else [])
        sets = {f"map.{k}": v for k, v in (mapping or {}).items()}
        s, ch = self._run(args, sets, csv_opts=("csv", "log-csv"))
        return Result(s, ch.get("csv"), {"log": ch.get("log-csv")})

    def log_fit(self, log_path: str, lap: Optional[int] = None, aero: bool = False, power: bool = False, save: Optional[str] = None,
                passes: int = 5, mapping: Optional[Dict[str, str]] = None) -> Dict[str, Any]:
        """Fits the grip scale (and optionally ClA / CdA and power scales) to the logged speed trace with 15-DOF laps on the logged
        path; each pass re-matches the driver's line to the logged path for the car of that pass (up to `passes`).
        save writes the fitted project."""
        args = ["log-fit", os.path.abspath(log_path), "--passes", str(int(passes))] + (["--lap", str(lap)] if lap is not None else []) + (["--aero"] if aero else []) \
            + (["--power"] if power else []) + (["--save", os.path.abspath(save)] if save else [])
        sets = {f"map.{k}": v for k, v in (mapping or {}).items()}
        return self._run(args, sets, csv_opts=())[0]

    def export_multibody(self, folder: str) -> str:
        """Writes model.blob and geometry.json for MultibodyCar (direct ctypes runs). Returns the folder."""
        self._run(["export-chrono", os.path.abspath(folder)], csv_opts=())
        return os.path.abspath(folder)

    def multibody_car(self, folder: Optional[str] = None, library: Optional[str] = None):
        """A MultibodyCar for this project (exports the model first)."""
        from .chrono import MultibodyCar
        folder = folder or tempfile.mkdtemp(prefix="ed_mb_")
        self.export_multibody(folder)
        return MultibodyCar.from_folder(folder, library)
