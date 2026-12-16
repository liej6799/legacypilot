#!/usr/bin/env python3
"""
Generate exact stock openpilot Rednose C++/Eigen EKF code for:
  1) CarKalman (selfdrive/locationd/models/car_kf.py -> paramsd)
  2) LiveKalman (selfdrive/locationd/models/live_kf.py -> locationd)
into android_native/cpp/generated/rednose/.
Build-time codegen ONLY (Ubuntu PC) -> pure C++/Eigen compiled directly into Android NDK!
"""

import importlib.util
import sys
import types
from pathlib import Path

ROOT = Path("/root/legacypilot")
OUT_DIR = ROOT / "android_native" / "cpp" / "generated" / "rednose"
OUT_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "rednose_repo"))

# Minimal stubs for openpilot imports
sys.modules["openpilot"] = types.ModuleType("openpilot")
sys.modules["openpilot.selfdrive"] = types.ModuleType("openpilot.selfdrive")
sys.modules["openpilot.selfdrive.controls"] = types.ModuleType("openpilot.selfdrive.controls")
sys.modules["openpilot.selfdrive.controls.lib"] = types.ModuleType("openpilot.selfdrive.controls.lib")
vm_m = types.ModuleType("openpilot.selfdrive.controls.lib.vehicle_model")
vm_m.ACCELERATION_DUE_TO_GRAVITY = 9.8
sys.modules["openpilot.selfdrive.controls.lib.vehicle_model"] = vm_m

sys.modules["openpilot.system"] = types.ModuleType("openpilot.system")
sl_m = types.ModuleType("openpilot.system.swaglog")
sl_m.cloudlog = types.SimpleNamespace(info=print, warning=print, error=print)
sys.modules["openpilot.system.swaglog"] = sl_m

sys.modules["openpilot.selfdrive.locationd"] = types.ModuleType("openpilot.selfdrive.locationd")
sys.modules["openpilot.selfdrive.locationd.models"] = types.ModuleType("openpilot.selfdrive.locationd.models")

spec_c = importlib.util.spec_from_file_location(
    "openpilot.selfdrive.locationd.models.constants",
    ROOT / "selfdrive/locationd/models/constants.py",
)
c_mod = importlib.util.module_from_spec(spec_c)
sys.modules["openpilot.selfdrive.locationd.models.constants"] = c_mod
spec_c.loader.exec_module(c_mod)

# Provide sympy + gen_code in car_kf (which checks __name__ == '__main__')
import sympy as sp
from rednose.helpers.ekf_sym import gen_code

# 1) Generate CarKalman C++ code (paramsd)
spec_car = importlib.util.spec_from_file_location("car_kf_gen", ROOT / "selfdrive/locationd/models/car_kf.py")
car_mod = importlib.util.module_from_spec(spec_car)
car_mod.sp = sp
car_mod.gen_code = gen_code
# Temporarily stub ekf_sym_pyx so module import succeeds when __name__ != '__main__'
sys.modules["rednose.helpers.ekf_sym_pyx"] = types.SimpleNamespace(EKF_sym_pyx=object)
spec_car.loader.exec_module(car_mod)
print("Generating CarKalman (car_kf) C++ EKF...")
car_mod.CarKalman.generate_code(str(OUT_DIR))
print("  -> Done CarKalman!")

# 2) Generate LiveKalman C++ code (locationd)
spec_live = importlib.util.spec_from_file_location("live_kf_gen", ROOT / "selfdrive/locationd/models/live_kf.py")
live_mod = importlib.util.module_from_spec(spec_live)
spec_live.loader.exec_module(live_mod)
print("Generating LiveKalman (live_kf) C++ EKF...")
live_mod.LiveKalman.generate_code(str(OUT_DIR))
print("  -> Done LiveKalman!")
