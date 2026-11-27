#!/usr/bin/env python3
"""
Wrapper per s1_run.py specifico per la geometria e lo scenario del run hardware reale:
1. RIM_X_C_MM = 210.0 (mockup side_x 0.213 / 2 + standoff 0.1035 = 0.210 m)
2. FRANKA_START_POSE = "ready_q6pi_j1p90" (J1 a +90 deg, q6 a pi)
3. START_JOINTS = "[1.570787,-0.786572,0.000002,-2.378914,-0.000006,3.141609,0.785398]"
4. PLANNER_YAML = config/grasp_planner_hardware_j1p90_B_open040.yaml
5. planner_param_dict permette sovrascrittura (last wins) invece di sollevare eccezione su chiavi del braccio.
Non modifica alcun file tracciato.
"""
import sys
import os
from pathlib import Path

WS_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WS_DIR))
import tools.s1_run as s1_run

# Override 1: costante geometrica per il gate sul goal (210.0 mm - depth 12.5 mm = 197.5 mm)
s1_run.RIM_X_C_MM = 210.0

# Override 2: giunti di start nominali
s1_run.START_JOINTS = "[1.570787,-0.786572,0.000002,-2.378914,-0.000006,3.141609,0.785398]"

# Override 3: file di config del planner (se presente)
cfg_path = WS_DIR / "config/grasp_planner_hardware_j1p90_B_open040.yaml"
if cfg_path.is_file():
    s1_run.PLANNER_YAML = cfg_path

# Override 4: permette che --planner-param sovrascriva le chiavi caricate da --arm (last-wins)
def patched_planner_param_dict(pairs):
    out = {}
    for key, val in pairs:
        out[key] = val
    return out
s1_run.planner_param_dict = patched_planner_param_dict

# Override 5: posa di spawn di Franka
orig_run_experiment = s1_run.run_experiment

def patched_run_experiment(a, paths, on_bag_saved):
    orig_Proc = s1_run.Proc
    class PatchedProc(orig_Proc):
        def __init__(self, name, cmd, logfile, env):
            if env is not None:
                env["FRANKA_START_POSE"] = "ready_q6pi_j1p90"
            super().__init__(name, cmd, logfile, env)
    s1_run.Proc = PatchedProc
    try:
        return orig_run_experiment(a, paths, on_bag_saved)
    finally:
        s1_run.Proc = orig_Proc

s1_run.run_experiment = patched_run_experiment

if __name__ == "__main__":
    sys.exit(s1_run.main())
