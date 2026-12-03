#!/usr/bin/env python3
"""Test offline di hw.py: fattibilita' di 'plan', IK, protocollo UDP, parsing di echo_robot_state. Nessun robot."""

import copy
import math
import os
import shutil
import sys
import tempfile
import unittest
from unittest import mock

import yaml

HW_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HW_DIR)
import hw  # noqa: E402
import numpy as np  # noqa: E402
import reach_check  # noqa: E402

CONFIG = os.path.join(HW_DIR, "hw_config.yaml")
CMD = os.path.join(HW_DIR, "examples", "grasp_command_nominale.yaml")
WEIGHTS = os.path.join(HW_DIR, "examples", "weights_sintetico_test.yaml")


def planner_goal(cmd, k=2):
    """goal_pose come il planner (centro nominale, asse verticale): il file di esempio ha un goal sintetico non coerente."""
    th = math.radians(cmd["theta_star_deg"])
    n = np.array([math.cos(th), math.sin(th), 0.0])
    r0 = {0: (0.0, -1.0, 0.0), 2: (0.0, 1.0, 0.0)}[k]
    r = np.array([math.cos(th) * r0[0] - math.sin(th) * r0[1], math.sin(th) * r0[0] + math.cos(th) * r0[1], 0.0])
    z, y = -n, -r
    q = reach_check.R_to_quat_wxyz(np.column_stack([np.cross(y, z), y, z]))
    p = np.array([0.0, 0.72, 0.70]) + 0.1975 * n + 0.068 * r
    return k, {"position_m": [float(v) for v in p], "quaternion_wxyz": [float(v) for v in q]}


def failed(checks):
    return sorted(name for name, ok, _d, blocking in checks if blocking and not ok)


class PlanTest(unittest.TestCase):
    def setUp(self):
        self.cfg = hw.load_config(CONFIG)
        with open(CMD) as f:
            self.cmd = yaml.safe_load(f)
        self.cmd["k"], self.cmd["goal_pose"] = planner_goal(self.cmd)
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def plan(self, cfg=None, cmd=None, theta0=None, weights=WEIGHTS):
        return hw.plan_feasibility(cfg or self.cfg, cmd or self.cmd, weights, theta0)

    def test_nominale_ok(self):
        ok, checks, info = self.plan()
        self.assertTrue(ok, failed(checks))
        # contact_delay_s = 0 (come l'executor del simulatore): T_c = tau
        self.assertAlmostEqual(info["T_c"], 21.466, places=9)
        self.assertAlmostEqual(info["theta_trig"], -83.9 + 2.0 * 21.466, places=9)  # -40.968
        self.assertAlmostEqual(info["theta0"], -10.0, places=6)
        self.assertAlmostEqual(info["theta_end"], -109.9, places=9)  # T_close_max 6 + T_follow 5 + T_ramp 2 = 13 s
        # condizione A: |omega|*(ramp_s/2 + omega_window_s + margin_arm_s) = 2*(1 + 5 + 2) = 16 deg
        self.assertAlmostEqual(info["condition_a"], 16.0, places=9)
        lo, hi = info["theta0_interval"]
        self.assertAlmostEqual(lo, -40.968 + 16.0, places=6)
        self.assertAlmostEqual(hi, -5.0, places=9)
        # timeout = (theta_trig - theta0)/omega + ramp_s/2 + margine (come real_replay --mode task)
        self.assertAlmostEqual(info["trigger_timeout_s"], 30.968 / 2.0 + 1.0 + 5.0, places=6)
        r = info["robot1_reach"]
        self.assertIsNotNone(r)  # verifica cinematica (reach_check.py), NON "portata verificata": senza carico/collisioni
        self.assertTrue(r["goal_ik_ok"] and r["all_ik_ok"] and r["branch_ok"])
        self.assertGreater(r["min_margin_full_deg"], 5.0)
        names = [c[0] for c in checks]
        self.assertTrue(any(n.startswith("verifica cinematica (senza carico/collisioni)") for n in names))
        self.assertFalse(any("portata verificata" in n.lower() for n in names))

    def test_goal_irraggiungibile_blocca_il_plan(self):
        self.cmd["goal_pose"]["position_m"] = [0.0, 1.6, 0.7]
        ok, checks, info = self.plan()
        self.assertFalse(ok)
        self.assertTrue(any(n.startswith("verifica cinematica") for n in failed(checks)), failed(checks))
        self.assertIn(hw.COMMAND_SCENE_NAME, failed(checks))
        self.assertFalse(info["robot1_reach"]["goal_ik_ok"])

    def test_start_senza_quaternione_e_accettato(self):
        del self.cmd["start_pose"]["quaternion_wxyz"]  # opzionale
        ok, checks, _ = self.plan()
        self.assertTrue(ok, failed(checks))

    def test_theta0_troppo_vicino_al_trigger(self):
        ok, checks, _ = self.plan(theta0=-35.0)  # B chiede theta0 >= -30.968, A >= -24.968
        self.assertFalse(ok)
        self.assertEqual(failed(checks), ["A: s*(theta_trig - theta0) >= |omega|*(ramp_s/2 + omega_window_s + margin_arm_s)", "B: s*(theta_trig - theta0) >= |omega|*T_arm_min"])

    def test_condizione_a_omega_non_ancora_valida(self):
        # theta0 = -28: s*(theta_trig - theta0) = 12.968 deg: B soddisfatto (>= 10), condizione A no (< 16)
        ok, checks, _ = self.plan(theta0=-28.0)
        self.assertFalse(ok)
        self.assertEqual(failed(checks), ["A: s*(theta_trig - theta0) >= |omega|*(ramp_s/2 + omega_window_s + margin_arm_s)"])
        ok, checks, _ = self.plan(theta0=-24.0)
        self.assertTrue(ok, failed(checks))

    def test_theta0_fuori_finestra(self):
        ok, checks, _ = self.plan(theta0=2.0)
        self.assertFalse(ok)
        self.assertEqual(failed(checks), ["C: theta0 dentro la finestra con margine"])
        ok, checks, _ = self.plan(theta0=-3.0)  # dentro la finestra ma nel margine di 5 deg
        self.assertIn("C: theta0 dentro la finestra con margine", failed(checks))

    def test_omega_zero(self):
        cmd = dict(self.cmd, omega_deg_s=0.0)
        ok, checks, info = self.plan(cmd=cmd)
        self.assertFalse(ok)
        self.assertIn("omega != 0", failed(checks))
        self.assertNotIn("theta_trig", info)

    def test_omega_positiva_theta_end_fuori_finestra(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["scene"]["omega_deg_s"] = 2.0
        with open(CMD) as f:  # goal del file di esempio, raggiungibile: self.cmd ha il goal del planner, che a theta* -10 non lo e'
            cmd = dict(yaml.safe_load(f), omega_deg_s=2.0, theta_star_deg=-10.0)
        # theta_trig = -10 - 2*21.466 = -52.932; s=+1: theta0 <= -68.932 (condizione A)
        # coerenza comando <-> scena neutralizzata solo qui (ha i suoi test in CommandSceneTest): deve fallire SOLO D
        with mock.patch.object(hw, "check_command_scene", return_value=(True, "neutralizzato nel test", True)):
            ok, checks, info = self.plan(cfg=cfg, cmd=cmd, theta0=-100.0)
        self.assertFalse(ok)
        self.assertAlmostEqual(info["theta_end"], -10.0 + 2.0 * 13.0, places=9)
        self.assertEqual(failed(checks), ["D: theta_end = theta* + omega*(T_close_max+T_follow+T_ramp) dentro la finestra con margine"])

    def test_schema_v2(self):
        cmd = dict(self.cmd, goal_pose=None)
        ok, checks, _ = self.plan(cmd=cmd)
        self.assertFalse(ok)
        self.assertEqual(failed(checks), ["start_pose e goal_pose presenti, finiti, quaternioni unitari"])
        cmd = dict(self.cmd, format="grasp_command_v1", frame_id="map")
        ok, checks, _ = self.plan(cmd=cmd)
        self.assertEqual(failed(checks), ["format grasp_command_v2", "frame_id world"])

    def test_sha256_diverso(self):
        other = os.path.join(self.tmp, "w.yaml")
        with open(WEIGHTS) as f, open(other, "w") as g:
            g.write(f.read() + "# modificato\n")
        ok, checks, _ = self.plan(weights=other)
        self.assertFalse(ok)
        self.assertEqual(failed(checks), ["sha256(weights) == weights_sha256"])

    def test_tau_diverso_e_omega_incoerente(self):
        cmd = dict(self.cmd, contact_time_s=21.4661, omega_deg_s=-2.2)
        ok, checks, _ = self.plan(cmd=cmd)
        self.assertFalse(ok)
        self.assertIn("contact_time_s == tau dei pesi", failed(checks))
        self.assertIn("omega comando coerente con scene.omega_deg_s", failed(checks))

    def test_omega_fuori_dominio_solo_avviso(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["scene"]["omega_deg_s"] = -2.5
        cmd = dict(self.cmd, omega_deg_s=-2.5)
        ok, checks, _ = self.plan(cfg=cfg, cmd=cmd)
        warn = [n for n, good, _d, blocking in checks if not blocking and not good]
        self.assertEqual(len(warn), 1)
        self.assertNotIn(warn[0], failed(checks))


class IkTest(unittest.TestCase):
    def setUp(self):
        self.cfg = hw.load_config(CONFIG)

    def test_fk_posa_validata(self):
        qv = [x * hw.DEG for x in self.cfg["robot2"]["validated_q_deg"]]
        p = hw.fk_flange(qv)[:3, 3]
        self.assertLess(math.dist(p, (0.0, -0.255, 0.8035)), 1e-3)

    def test_ik_riproduce_posa_validata(self):
        r = hw.compute_ik(self.cfg, 0.0)
        self.assertTrue(r["ok"])
        qv = [x * hw.DEG for x in self.cfg["robot2"]["validated_q_deg"]]
        self.assertLess(max(abs(a - b) for a, b in zip(r["q"], qv)) / hw.DEG, 0.01)
        self.assertLess(r["pos_err"], 1e-4)

    def test_ik_psi0_config_solo_q7(self):
        r = hw.compute_ik(self.cfg)
        self.assertTrue(r["ok"])
        g = hw.sat_geom(self.cfg, r["q"])
        self.assertAlmostEqual(g["theta_flange"], -10.0, places=4)
        self.assertAlmostEqual(g["theta_q7"], -10.0, places=3)
        self.assertAlmostEqual(r["q"][6] / hw.DEG, -125.0, places=3)

    def test_ik_rifiuta_vicino_al_limite(self):
        # psi0 = +30 -> q7 = -165 deg, limite -166 deg: margine 1 deg < ik_limit_margin_deg (10)
        r = hw.compute_ik(self.cfg, 30.0)
        self.assertFalse(r["ok"])


class CommandSceneTest(unittest.TestCase):
    """Comandi veri del planner (indipendenti dalla formula verificata) contro le config."""

    def cmd(self, rel):
        with open(os.path.join(HW_DIR, "examples", rel)) as f:
            return yaml.safe_load(f)

    def cfg(self, name):
        return hw.load_config(os.path.join(HW_DIR, name))

    def test_comandi_di_campagna_coerenti(self):
        for scen, weight, thetas in (("snom", 2, (10, 20, 30, 40, 50)), ("somega", 3, (10, 15, 20, 25, 30)), ("sc", 2, (10, 20, 30, 40, 50))):
            for t in thetas:
                ok, det, blocking = hw.check_command_scene(self.cfg("hw_config_%s_nomock_th0m%d.yaml" % (scen, t)),
                                                           self.cmd("campagna_scenari/grasp_cmd_%s_w%d_th0m%d.yaml" % (scen, weight, t)))
                self.assertTrue(ok and blocking, "%s %d: %s" % (scen, t, det))

    def test_sinc(self):
        cfg, cmd = self.cfg("hw_config_sinc_nomock_th0m10.yaml"), self.cmd("sinc/grasp_cmd_sinc_w2_th0m10.yaml")
        ok, det, blocking = hw.check_command_scene(cfg, cmd)
        self.assertTrue(ok and blocking, det)
        flipped = copy.deepcopy(cmd)
        w, x, y, z = cmd["goal_pose"]["quaternion_wxyz"]
        flipped["goal_pose"]["quaternion_wxyz"] = [-z, y, -x, w]  # q * (0,0,0,1): pi attorno a z_tcp
        self.assertTrue(hw.check_command_scene(cfg, flipped)[0], "wrist_flip opposto accettato")

    def test_comando_snom_su_scena_sinc_rifiutato(self):
        cfg, cmd = self.cfg("hw_config_sinc_nomock_th0m10.yaml"), self.cmd("campagna_scenari/grasp_cmd_snom_w2_th0m10.yaml")
        dp, da = hw.command_scene_error(cfg, cmd)
        self.assertAlmostEqual(dp * 1e3, 35.5, delta=0.1)
        self.assertAlmostEqual(da, 10.0, delta=0.01)
        self.assertEqual(hw.check_command_scene(cfg, cmd)[::2], (False, True))

    def test_centro_sbagliato_rifiutato(self):
        self.assertFalse(hw.check_command_scene(self.cfg("hw_config_snom_nomock_th0m10.yaml"),
                                                self.cmd("campagna_scenari/grasp_cmd_sc_w2_th0m10.yaml"))[0])

    def test_regola_di_blocco(self):
        cfg = self.cfg("hw_config_snom_nomock_th0m10.yaml")
        self.assertTrue(hw.command_scene_blocking(cfg))
        del cfg["scene"]["center_m"]
        self.assertFalse(hw.command_scene_blocking(cfg))
        cfg["plan"]["command_scene_check"] = {}
        self.assertTrue(hw.command_scene_blocking(cfg))
        del cfg["plan"]["command_scene_check"]
        cfg["scene"]["axis_tilt_deg"] = [-10.0, 0.0]
        self.assertTrue(hw.command_scene_blocking(cfg))


class PhaseSourceTest(unittest.TestCase):
    def test_default_flange_e_q7(self):
        cfg = hw.load_config(CONFIG)
        q = hw.compute_ik(cfg)["q"]
        g = hw.sat_geom(cfg, q)
        self.assertEqual(g["theta"], g["theta_flange"])
        cfg = hw.load_config(os.path.join(HW_DIR, "hw_config_sinc_nomock_th0m10.yaml"))
        g = hw.sat_geom(cfg, hw.compute_ik(cfg)["q"])
        self.assertEqual(g["theta"], g["theta_q7"])
        self.assertAlmostEqual(g["theta"], -10.411, places=3)

    def test_valore_sconosciuto(self):
        with open(CONFIG) as f:
            c = yaml.safe_load(f)
        c["scene"]["phase_source"] = "axis"
        d = tempfile.mkdtemp()
        p = os.path.join(d, "c.yaml")
        with open(p, "w") as f:
            yaml.safe_dump(c, f)
        with self.assertRaises(hw.HwError):
            hw.load_config(p)
        shutil.rmtree(d)


import apply_mount  # noqa: E402
import glob  # noqa: E402
import subprocess  # noqa: E402

# pesi veri della campagna (sha256 50326451...): opzionali, i test che li usano vengono saltati se assenti
REAL_WEIGHTS = os.environ.get("HW_REAL_WEIGHTS",
                              os.path.join(HW_DIR, "..", "..", "runs", "20261124T165020_prodmp", "weights.yaml"))


def hw_configs():
    return sorted(glob.glob(os.path.join(HW_DIR, "hw_config*.yaml")))


def read(path):
    with open(path, newline="") as f:
        return f.read()


class ApplyMountTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_zero_lascia_i_file_invariati(self):
        files = hw_configs()
        self.assertGreaterEqual(len(files), 37)
        for f in files:
            t = read(f)
            self.assertEqual(apply_mount.transform(t, f, 0.0, 0.0), t, f)

    def test_zero_byte_identico_a_85b47dc(self):
        r = subprocess.run(["git", "-C", HW_DIR, "ls-tree", "--name-only", "85b47dc", "--", "."], capture_output=True, text=True)
        if r.returncode != 0 or not r.stdout.strip():
            self.skipTest("git o commit 85b47dc non disponibili")
        names = [n for n in r.stdout.split() if os.path.basename(n).startswith("hw_config") and n.endswith(".yaml")]
        self.assertEqual(len(names), 37)
        for n in names:
            old = subprocess.run(["git", "-C", HW_DIR, "show", "85b47dc:real_replay/hw/" + os.path.basename(n)],
                                 capture_output=True, text=True, check=True).stdout
            mounted = apply_mount.transform(old, n, 45.0, 0.019)
            self.assertEqual(apply_mount.transform(mounted, n, 0.0, 0.0), old, n)  # anche dopo un montaggio: ritorno esatto
            self.assertEqual(apply_mount.transform(old, n, 0.0, 0.0), old, n)

    def test_idempotente(self):
        for f in hw_configs():
            once = apply_mount.transform(read(f), f, 45.0, 0.019)
            self.assertEqual(apply_mount.transform(once, f, 45.0, 0.019), once, f)
            self.assertEqual(apply_mount.transform(apply_mount.transform(once, f, -45.0, 0.0), f, 45.0, 0.019), once, f)

    def test_valori_scritti(self):
        f = os.path.join(HW_DIR, "hw_config_snom_mockup_th0m10.yaml")
        c = yaml.safe_load(apply_mount.transform(read(f), f, 45.0, 0.019, mass_kg=0.55, com_z_m=0.13))
        self.assertEqual(c["scene"]["flange_to_center_m"], 0.1225)
        self.assertEqual(c["scene"]["collar_phase_offset_deg"], 0.0)
        self.assertEqual(c["scene"]["q7_phase"], {"offset_deg": -90.0, "sign": -1})
        self.assertEqual(c["robot2"]["q7_window_deg"], [-90.0, 90.0])
        self.assertEqual(c["mockup"]["mass_kg"], 0.55)
        self.assertEqual(c["mockup"]["com_m"], [0.0, 0.0, 0.13])
        self.assertEqual(c["robot2"]["tol"]["center_m"], 0.005)  # l'altra chiave center_m non e' toccata

    def test_rifiuti(self):
        t = read(CONFIG)
        with self.assertRaises(apply_mount.MountError):  # sign != -1
            apply_mount.transform(t.replace("sign: -1}", "sign: 1}"), "x", 45.0, 0.0)
        with self.assertRaises(apply_mount.MountError):  # chiave mancante
            apply_mount.transform(t.replace("  collar_phase_offset_deg:", "  #collar_phase_offset_deg:"), "x", 0.0, 0.0)
        with self.assertRaises(apply_mount.MountError):  # chiave duplicata
            apply_mount.transform(t.replace("  omega_deg_s:", "  flange_to_center_m: 0.1\n  omega_deg_s:"), "x", 0.0, 0.0)

    def test_cli_check_dry_run_e_scrittura(self):
        p = os.path.join(self.tmp, "hw_config_x.yaml")
        shutil.copy(CONFIG, p)
        base = ["--no-tracked", "--files", p]
        self.assertEqual(apply_mount.main(["--delta-deg", "0", "--spacer-m", "0", "--check"] + base), 0)
        self.assertEqual(apply_mount.main(["--delta-deg", "45", "--spacer-m", "0.019", "--check"] + base), 1)
        self.assertEqual(apply_mount.main(["--delta-deg", "45", "--spacer-m", "0.019", "--dry-run"] + base), 0)
        self.assertEqual(read(p), read(CONFIG))  # dry-run: niente scritto
        self.assertEqual(apply_mount.main(["--delta-deg", "45", "--spacer-m", "0.019"] + base), 0)
        self.assertEqual(apply_mount.main(["--delta-deg", "45", "--spacer-m", "0.019", "--check"] + base), 0)
        self.assertEqual(apply_mount.main(["--delta-deg", "0", "--spacer-m", "0"] + base), 0)
        self.assertEqual(read(p), read(CONFIG))
        # massa senza elenco esplicito: rifiutata (mockup e nomock hanno masse diverse)
        self.assertEqual(apply_mount.main(["--delta-deg", "0", "--spacer-m", "0", "--mass-kg", "0.5", "--files", p, "--check"]), 2)


class MountPlanTest(unittest.TestCase):
    """Config montate (apply_mount) caricate da un file temporaneo, con _dir = hw/ per i percorsi relativi."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def mounted(self, name, delta, spacer, shift_window=True):
        src = os.path.join(HW_DIR, name)
        t = apply_mount.transform(read(src), src, delta, spacer)
        if not shift_window:  # caso m45_nowin: finestra in q7 lasciata a quella di 85b47dc
            t = "".join(ln if not ln.lstrip().startswith("q7_window_deg:") else
                        ln.replace(ln.split(":", 1)[1].split("#")[0].strip(), "[-135.0, 45.0]") for ln in t.splitlines(True))
        p = os.path.join(self.tmp, name)
        with open(p, "w") as f:
            f.write(t)
        cfg = hw.load_config(p)
        cfg["_dir"] = HW_DIR
        return cfg

    def nominal_plan(self, cfg, theta_star=None):
        with open(CMD) as f:
            cmd = yaml.safe_load(f)
        if theta_star is not None:
            cmd["theta_star_deg"] = theta_star
        cmd["k"], cmd["goal_pose"] = planner_goal(cmd)
        return hw.plan_feasibility(cfg, cmd, WEIGHTS)

    def test_q7_0_snom_montato(self):
        cfg = self.mounted("hw_config_snom_nomock_th0m10.yaml", 45.0, 0.019)
        off, sg = cfg["scene"]["q7_phase"]["offset_deg"], cfg["scene"]["q7_phase"]["sign"]
        for th0 in (-10.0, -20.0, -30.0, -40.0, -50.0):
            r = hw.compute_ik(cfg, th0)
            self.assertTrue(r["ok"], th0)
            self.assertAlmostEqual(r["q"][6] / hw.DEG, (th0 - off) / sg, places=3)  # dalla formula della config
            self.assertAlmostEqual(r["q"][6] / hw.DEG, -90.0 - th0, places=3)
            g = hw.sat_geom(cfg, r["q"])
            self.assertAlmostEqual(g["theta"], th0, places=4)
            self.assertLess(np.linalg.norm(g["center"] - np.array(cfg["scene"]["center_m"])), 1e-6)
            # la flangia sale di 0.019 m lungo l'asse rispetto alla scena senza supporto
            r0 = hw.compute_ik(hw.load_config(os.path.join(HW_DIR, "hw_config_snom_nomock_th0m10.yaml")), th0)
            dz = hw.sat_geom(cfg, r["q"])["flange1"] - hw.sat_geom(hw.load_config(os.path.join(HW_DIR, "hw_config_snom_nomock_th0m10.yaml")), r0["q"])["flange1"]
            self.assertLess(np.linalg.norm(dz - np.array([0.0, 0.0, 0.019])), 1e-6)

    def test_finestra_spostata_accettata(self):
        ok, checks, info = self.nominal_plan(self.mounted("hw_config.yaml", 45.0, 0.019), theta_star=-122.0)
        self.assertTrue(ok, failed(checks))
        names = {n: good for n, good, _d, _b in checks}
        for n in (hw.Q7_WINDOW_NAME, hw.PHASE_INV_NAME, hw.SAT_END_NAME, hw.SAT_OVERSHOOT_NAME):
            self.assertTrue(names[n], n)
        self.assertAlmostEqual(info["satellite_travel"]["q7_end"], 85.0, places=6)
        self.assertAlmostEqual(info["satellite_travel"]["overshoot"], 90.0 + 2.0 + math.degrees(0.05), places=6)

    def test_m45_nowin_rifiutata(self):
        # theta* -122 come i comandi di campagna: theta_end del follow -148, il satellite (finestra non spostata) si ferma a -130
        ok, checks, info = self.nominal_plan(self.mounted("hw_config.yaml", 45.0, 0.019, shift_window=False), theta_star=-122.0)
        self.assertFalse(ok)
        self.assertAlmostEqual(info["theta_end"], -148.0, places=6)
        self.assertEqual(failed(checks), sorted([hw.Q7_WINDOW_NAME, hw.SAT_END_NAME]))
        self.assertAlmostEqual(info["satellite_travel"]["theta_end"], -130.0, places=6)

    def test_offset_spostato_solo_su_una_costante_rifiutato(self):
        cfg = self.mounted("hw_config.yaml", 45.0, 0.019)
        cfg["scene"]["collar_phase_offset_deg"] = -45.0
        self.assertFalse(hw.check_phase_invariant(cfg)[0])
        ok, checks, _ = self.nominal_plan(cfg)
        self.assertIn(hw.PHASE_INV_NAME, failed(checks))

    def test_delta_meno45_rifiutato_a_theta0_m10_m20(self):
        for name, ok_expected in (("hw_config_snom_nomock_th0m10.yaml", False), ("hw_config_snom_nomock_th0m20.yaml", False),
                                  ("hw_config_snom_nomock_th0m30.yaml", True)):
            cfg = self.mounted(name, -45.0, 0.019)
            r = hw.compute_ik(cfg)
            self.assertEqual(r["ok"], ok_expected, name)
            if not ok_expected:
                self.assertEqual(int(np.argmin(r["margins_deg"])), 6, name)  # J7 al limite
                self.assertLess(r["margins_deg"][6], cfg["robot2"]["ik_limit_margin_deg"])
                with self.assertRaises(hw.HwError):
                    self.nominal_plan(cfg)

    @unittest.skipUnless(os.path.exists(REAL_WEIGHTS), "pesi veri assenti (HW_REAL_WEIGHTS)")
    def test_campagna_montata_pesi_veri(self):
        for scen, w, t in (("snom", 2, 10), ("somega", 3, 30), ("sc", 2, 50), ("sinc", 2, 10)):
            cfg = self.mounted("hw_config_%s_nomock_th0m%d.yaml" % (scen, t), 45.0, 0.019)
            rel = ("sinc/grasp_cmd_sinc_w2_th0m10.yaml" if scen == "sinc" else
                   "campagna_scenari/grasp_cmd_%s_w%d_th0m%d.yaml" % (scen, w, t))
            with open(os.path.join(HW_DIR, "examples", rel)) as f:
                cmd = yaml.safe_load(f)
            ok, checks, _ = hw.plan_feasibility(cfg, cmd, REAL_WEIGHTS)
            self.assertTrue(ok, "%s %d: %s" % (scen, t, failed(checks)))


class ProtocolTest(unittest.TestCase):
    def test_roundtrip_state(self):
        import struct
        buf = struct.pack(hw.STATE_FMT, hw.STATE_MAGIC, hw.PROTOCOL_VERSION, 120, 7, 2, 123, -1.0, float("nan"), -1.01, 0.5, -0.03,
                          0.0, 0.72, 0.7, 0.0, 0.0, 1.0, 0x30, hw.FLAG_OMEGA_VALID)
        self.assertEqual(buf[:4], b"SATS")
        p = hw.decode_state(buf)
        self.assertEqual((p["seq"], p["state"], p["faults"], p["flags"]), (7, 2, 0x30, 1))
        self.assertTrue(p["omega_valid"])
        old = struct.pack(hw.STATE_FMT, hw.STATE_MAGIC, 2, 120, 7, 2, 123, *([0.0] * 11), 0, 0)
        self.assertIsNone(hw.decode_state(old))  # versione 2 rifiutata (v3: STOP_RAMP)
        self.assertTrue(math.isnan(p["omega_meas"]))
        self.assertIsNone(hw.decode_state(buf[:-1]))
        self.assertIsNone(hw.decode_state(b"X" + buf[1:]))
        self.assertEqual(hw.encode_command(hw.CMD_START, 3)[:4], b"SATC")
        self.assertEqual(len(hw.encode_command(hw.CMD_STOP, 4)), 24)

    def test_conferma_carico(self):
        self.assertTrue(hw.mass_confirmation_ok(" 0.401\n", 0.4))
        self.assertFalse(hw.mass_confirmation_ok("0.402", 0.4))
        self.assertFalse(hw.mass_confirmation_ok("s", 0.4))

    def test_wrap(self):
        self.assertAlmostEqual(hw.wrap_branch(181.0), -179.0)
        self.assertAlmostEqual(hw.wrap_branch(90.0), -270.0)
        self.assertAlmostEqual(hw.wrap_pi_deg(-180.0), 180.0)

    def test_parse_echo_robot_state(self):
        line = ('{"O_T_EE": [1,0,0,0,0,-1,0,0,0,0,-1,0,0.3,0,0.5,1], "F_T_EE": [1,0,0,0,0,1,0,0,0,0,1,0,0,0,0.1034,1], '
                '"m_ee": 0.73, "m_load": 0, "q": [0,-0.78,0,-2.35,0,1.57,0.78], "current_errors": [], '
                '"last_motion_errors": ["joint_position_limits_violation"], "robot_mode": "Idle", "time": 1234}')
        s = hw.parse_robot_state("connecting...\n" + line + "\n" + line + "\nDone.\n")
        self.assertEqual(s["robot_mode"], "Idle")
        OF = hw.flange_from_state(s)
        self.assertAlmostEqual(OF[2, 3], 0.5 + 0.1034, places=9)  # z EE = -z flangia: la flangia e' 0.1034 sopra


if __name__ == "__main__":
    unittest.main(verbosity=2)
