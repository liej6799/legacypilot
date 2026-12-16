#!/usr/bin/env python3
"""
Generate exact stock openpilot ACADOS C solver source files for LateralMpc (N=32)
and LongitudinalMpc (N=12) into android_native/cpp/generated/{lat_mpc,long_mpc}.
Build-time codegen ONLY (Ubuntu PC) -> pure C compiled directly into Android NDK!
"""

import importlib.util
import os
import sys
import types
from pathlib import Path

ROOT = Path("/root/legacypilot")
ACADOS_DIR = ROOT / "third_party" / "acados"
OUT_LAT = ROOT / "android_native" / "cpp" / "generated" / "lat_mpc"
OUT_LONG = ROOT / "android_native" / "cpp" / "generated" / "long_mpc"

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ACADOS_DIR))
os.environ["ACADOS_SOURCE_DIR"] = str(ACADOS_DIR)
os.environ["ACADOS_INSTALL_DIR"] = str(ACADOS_DIR)

# Stub minimal openpilot/cereal modules so stock lat_mpc.py & long_mpc.py load untouched
sys.modules["openpilot"] = types.ModuleType("openpilot")
sys.modules["openpilot.third_party"] = types.ModuleType("openpilot.third_party")
sys.modules["openpilot.third_party.acados"] = types.ModuleType("openpilot.third_party.acados")

import acados_template
import acados_template.utils as autils
import acados_template.acados_ocp_solver as aocp_mod

# Point acados_template at repo's prebuilt x86_64 tera renderer & acados_template dir
autils.get_tera_exec_path = lambda: str(ACADOS_DIR / "x86_64" / "t_renderer")
autils.get_python_interface_path = lambda: str(ACADOS_DIR / "acados_template")
aocp_mod.get_tera_exec_path = autils.get_tera_exec_path
aocp_mod.get_python_interface_path = autils.get_python_interface_path
sys.modules["openpilot.third_party.acados.acados_template"] = acados_template

mc_mod = types.ModuleType("openpilot.selfdrive.hybrid_modeld.constants")
def index_function(idx, max_val=192, max_idx=32):
  return max_val * ((idx / max_idx) ** 2)
class _MC:
  T_IDXS = [index_function(i, max_val=10.0, max_idx=32) for i in range(33)]
mc_mod.ModelConstants = _MC
mc_mod.index_function = index_function
sys.modules["openpilot.selfdrive"] = types.ModuleType("openpilot.selfdrive")
sys.modules["openpilot.selfdrive.hybrid_modeld"] = types.ModuleType("openpilot.selfdrive.hybrid_modeld")
sys.modules["openpilot.selfdrive.hybrid_modeld.constants"] = mc_mod

cereal_mod = types.ModuleType("cereal")
cereal_mod.log = types.SimpleNamespace(
    LongitudinalPersonality=types.SimpleNamespace(aggressive=0, standard=1, relaxed=2)
)
sys.modules["cereal"] = cereal_mod

nf_mod = types.ModuleType("openpilot.common.numpy_fast")
nf_mod.clip = lambda x, lo, hi: max(lo, min(hi, x))
sys.modules["openpilot.common"] = types.ModuleType("openpilot.common")
sys.modules["openpilot.common.numpy_fast"] = nf_mod

sys.modules["openpilot.system"] = types.ModuleType("openpilot.system")
sl_mod = types.ModuleType("openpilot.system.swaglog")
sl_mod.cloudlog = types.SimpleNamespace(warning=print, info=print)
sys.modules["openpilot.system.swaglog"] = sl_mod

ci_mod = types.ModuleType("openpilot.selfdrive.car.interfaces")
ci_mod.ACCEL_MIN = -3.5
sys.modules["openpilot.selfdrive.car"] = types.ModuleType("openpilot.selfdrive.car")
sys.modules["openpilot.selfdrive.car.interfaces"] = ci_mod

rd_mod = types.ModuleType("openpilot.selfdrive.controls.radard")
rd_mod._LEAD_ACCEL_TAU = 1.5
sys.modules["openpilot.selfdrive.controls"] = types.ModuleType("openpilot.selfdrive.controls")
sys.modules["openpilot.selfdrive.controls.radard"] = rd_mod

# Prevent lat_mpc / long_mpc from importing compiled cython modules at top-level
class _DummyCython:
  pass
for sub in ("lateral_mpc_lib", "longitudinal_mpc_lib"):
  base = f"openpilot.selfdrive.controls.lib.{sub}"
  sys.modules["openpilot.selfdrive.controls.lib"] = types.ModuleType("openpilot.selfdrive.controls.lib")
  sys.modules[base] = types.ModuleType(base)
  sys.modules[f"{base}.c_generated_code"] = types.ModuleType(f"{base}.c_generated_code")
  m_pyx = types.ModuleType(f"{base}.c_generated_code.acados_ocp_solver_pyx")
  m_pyx.AcadosOcpSolverCython = _DummyCython
  sys.modules[f"{base}.c_generated_code.acados_ocp_solver_pyx"] = m_pyx

def load_stock(name, rel):
  spec = importlib.util.spec_from_file_location(name, ROOT / rel)
  mod = importlib.util.module_from_spec(spec)
  # Inject AcadosModel, AcadosOcp, AcadosOcpSolver as if __main__
  mod.AcadosModel = acados_template.AcadosModel
  mod.AcadosOcp = acados_template.AcadosOcp
  mod.AcadosOcpSolver = acados_template.AcadosOcpSolver
  spec.loader.exec_module(mod)
  return mod

lat_mod = load_stock("stock_lat_mpc_gen", "selfdrive/controls/lib/lateral_mpc_lib/lat_mpc.py")
long_mod = load_stock("stock_long_mpc_gen", "selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py")

OUT_LAT.mkdir(parents=True, exist_ok=True)
OUT_LONG.mkdir(parents=True, exist_ok=True)

# 1) Generate LateralMpc (N=32)
lat_ocp = lat_mod.gen_lat_ocp()
lat_ocp.code_export_directory = str(OUT_LAT)
lat_ocp.acados_include_path = str(ACADOS_DIR / "include")
lat_ocp.acados_lib_path = str(ACADOS_DIR / "x86_64" / "lib")
acados_template.AcadosOcpSolver.generate(lat_ocp, json_file=str(OUT_LAT / "acados_ocp_lat.json"))
print("Generated LateralMpc C solver ->", OUT_LAT)

# 2) Generate LongitudinalMpc (N=12)
long_ocp = long_mod.gen_long_ocp()
long_ocp.code_export_directory = str(OUT_LONG)
long_ocp.acados_include_path = str(ACADOS_DIR / "include")
long_ocp.acados_lib_path = str(ACADOS_DIR / "x86_64" / "lib")
acados_template.AcadosOcpSolver.generate(long_ocp, json_file=str(OUT_LONG / "acados_ocp_long.json"))
print("Generated LongitudinalMpc C solver ->", OUT_LONG)
