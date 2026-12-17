"""Direct access to the multibody engine (EastDynamicsChrono.dll / libEastDynamicsChrono.so) through ctypes."""
from __future__ import annotations

import ctypes
import json
import os
import struct
import sys
import tempfile
from typing import Any, Callable, Dict, Optional

from .project import Result, read_channels

ABI = 2
_PROGRESS = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_double, ctypes.c_void_p)


def find_chrono_library(path: Optional[str] = None) -> str:
    names = ["EastDynamicsChrono.dll"] if sys.platform.startswith("win") else ["libEastDynamicsChrono.so", "libEastDynamicsChrono.dylib"]
    here = os.path.dirname(os.path.abspath(__file__))
    dirs = [path] if path and os.path.isdir(path) else []
    if path and os.path.isfile(path):
        return path
    dirs += [os.environ.get("EASTDYNAMICS_DIR", ""), os.path.join(here, "..", "..", "build"), os.path.join(here, "..", ".."),
             os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "EastDynamics"), os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "EastDynamics")]
    for d in dirs:
        for n in names:
            p = os.path.join(d, n)
            if d and os.path.isfile(p):
                return os.path.abspath(p)
    raise RuntimeError("EastDynamicsChrono library not found: set EASTDYNAMICS_DIR to the EastDynamics folder")


class MultibodyCar:
    """The multibody car of a project, built from model.blob + geometry.json (Project.export_multibody).

    >>> car = Project("mycar.eastlap").multibody_car()
    >>> for v in (40, 60, 80):
    ...     r = car.run({"type": "step_steer", "speed_kmh": v, "rack_mm": 5})
    ...     print(v, r["yaw_rate_ss"], r["yaw_rate_response_time"])
    """

    def __init__(self, blob: bytes, geometry_json: str, library: Optional[str] = None):
        self.lib = ctypes.CDLL(find_chrono_library(library))
        L = self.lib
        L.edc_abi_version.restype = ctypes.c_int
        L.edc_build_info.restype = ctypes.c_char_p
        L.edc_car_create.restype = ctypes.c_void_p
        L.edc_car_create.argtypes = [ctypes.POINTER(ctypes.c_double), ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
        L.edc_car_free.argtypes = [ctypes.c_void_p]
        L.edc_car_describe.restype = ctypes.c_int
        L.edc_car_describe.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        L.edc_run.restype = ctypes.c_int
        L.edc_run.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int, ctypes.POINTER(ctypes.c_int),
                              ctypes.c_char_p, ctypes.c_int, _PROGRESS, ctypes.c_void_p]
        if L.edc_abi_version() != ABI:
            raise RuntimeError(f"EastDynamicsChrono interface {L.edc_abi_version()}, this package needs {ABI}")
        n = len(blob) // 8
        arr = (ctypes.c_double * n).from_buffer_copy(blob)
        err = ctypes.create_string_buffer(4096)
        self._car = L.edc_car_create(arr, n, geometry_json.encode(), err, len(err))
        if not self._car:
            raise RuntimeError("multibody car: " + err.value.decode(errors="replace"))
        self.geometry = json.loads(geometry_json)

    @classmethod
    def from_folder(cls, folder: str, library: Optional[str] = None) -> "MultibodyCar":
        with open(os.path.join(folder, "model.blob"), "rb") as f:
            blob = f.read()
        with open(os.path.join(folder, "geometry.json")) as f:
            geom = f.read()
        return cls(blob, geom, library)

    @property
    def build_info(self) -> str:
        return self.lib.edc_build_info().decode()

    def describe(self) -> Dict[str, Any]:
        """Bodies, joints, masses and degrees of freedom of the multibody model."""
        buf = ctypes.create_string_buffer(1 << 20)
        self.lib.edc_car_describe(self._car, buf, len(buf))
        return json.loads(buf.value.decode())

    def run(self, spec: Dict[str, Any], channels: bool = True, progress: Optional[Callable[[float], bool]] = None) -> Result:
        """Runs a manoeuvre spec ({"type": ..., ...}, see native/chrono/README.md). progress(f) -> False cancels."""
        csv_path = os.path.join(tempfile.gettempdir(), f"edc_{os.getpid()}_{id(self)}.csv") if channels else None
        buf = ctypes.create_string_buffer(1 << 20)
        need = ctypes.c_int(0)
        err = ctypes.create_string_buffer(4096)
        cb = _PROGRESS(lambda f, u: 0 if progress is None or progress(f) is not False else 1)
        rc = self.lib.edc_run(self._car, json.dumps(spec).encode(), csv_path.encode() if csv_path else None, buf, len(buf), ctypes.byref(need), err, len(err), cb, None)
        if rc == 1:
            raise RuntimeError("multibody run: " + err.value.decode(errors="replace"))
        if need.value > len(buf):
            buf = ctypes.create_string_buffer(need.value + 16)
            rc = self.lib.edc_run(self._car, json.dumps(spec).encode(), csv_path.encode() if csv_path else None, buf, len(buf), ctypes.byref(need), err, len(err), cb, None)
        summary = json.loads(buf.value.decode())
        ch = None
        if csv_path and os.path.isfile(csv_path):
            ch = read_channels(csv_path)
            os.remove(csv_path)
        r = Result(summary, ch)
        r.extra["cancelled"] = rc == 2
        return r

    # convenience wrappers ------------------------------------------------------
    def kc(self, tests=None, points=21, **kw) -> Result:
        spec = {"type": "kc", "points": points, **kw}
        if tests:
            spec["tests"] = list(tests)
        return self.run(spec)

    def step_steer(self, speed_kmh=50, rack_mm=5, duration=4, **kw) -> Result:
        return self.run({"type": "step_steer", "speed_kmh": speed_kmh, "rack_mm": rack_mm, "duration": duration, **kw})

    def kerb(self, speed_kmh=50, height_mm=30, side="left", profile="sawtooth", length=2.0, width=0.6, **kw) -> Result:
        return self.run({"type": "kerb", "speed_kmh": speed_kmh, "side": side, "kerb": {"height_mm": height_mm, "profile": profile, "length": length, "width": width}, **kw})

    def road(self, speed_kmh=60, distance=200, road_class="B", seed=1, **kw) -> Result:
        return self.run({"type": "road", "speed_kmh": speed_kmh, "distance": distance, "road": {"class": road_class, "seed": seed}, **kw})

    def close(self):
        if getattr(self, "_car", None):
            self.lib.edc_car_free(self._car)
            self._car = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()
