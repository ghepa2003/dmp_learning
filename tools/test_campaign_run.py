"""Test di tools/campaign_run.py senza robot: percorsi, manifest, log copiati, scelta di --sat.

    python3 -m pytest -q tools/test_campaign_run.py
"""
import datetime as dt, json, os, sys, time
from pathlib import Path
from types import SimpleNamespace
import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import campaign_run as cr


@pytest.mark.parametrize("scen,mode,th,cfg,gc", [
    ("snom", "mockup", -10, "hw_config_snom_mockup_th0m10.yaml", "grasp_cmd_snom_w2_th0m10.yaml"),
    ("somega", "nomock", -25, "hw_config_somega_nomock_th0m25.yaml", "grasp_cmd_somega_w3_th0m25.yaml"),
    ("sc", "mockup", -50, "hw_config_sc_mockup_th0m50.yaml", "grasp_cmd_sc_w2_th0m50.yaml"),
])
def test_derive_paths_exist(scen, mode, th, cfg, gc):
    p = cr.derive_paths(REPO, scen, mode, th)
    assert p["cfg"] == REPO / "real_replay/hw" / cfg and p["cfg"].is_file()
    assert p["grasp_command"] == REPO / "real_replay/hw/examples/campagna_scenari" / gc and p["grasp_command"].is_file()
    assert p["tag"] == "%s_%s_th0m%d" % (scen, mode, abs(th))


def test_all_campaign_files_exist():
    ths = {"snom": [10, 20, 30, 40, 50], "sc": [10, 20, 30, 40, 50], "somega": [10, 15, 20, 25, 30]}
    for s, l in ths.items():
        for m in cr.MODES:
            for t in l:
                p = cr.derive_paths(REPO, s, m, -t)
                assert p["cfg"].is_file() and p["grasp_command"].is_file()


def test_missing_and_positive_theta(tmp_path):
    w = tmp_path / "w.yaml"; w.write_text("x")
    with pytest.raises(cr.RunError, match="file mancanti"):
        cr.check_inputs(cr.derive_paths(REPO, "snom", "mockup", -35), w)
    with pytest.raises(cr.RunError, match="pesi"):
        cr.check_inputs(cr.derive_paths(REPO, "snom", "mockup", -10), tmp_path / "nope.yaml")
    with pytest.raises(cr.RunError):
        cr.theta_tag(30)


def test_run_dir_name():
    assert cr.run_dir_name(dt.datetime(2026, 12, 1, 9, 5, 7), "snom_mockup_th0m10") == "20261201_090507_snom_mockup_th0m10"


def test_cfg_dirs_real_config():
    cfg = REPO / "real_replay/hw/hw_config_snom_mockup_th0m10.yaml"
    d = cr.cfg_dirs(cfg)
    assert d["paths.log_dir"] == REPO / "real_replay/build/logs"
    assert d["paths.build_dir"] == REPO / "real_replay/build_hold"
    assert d["hw.log_dir"] is None


def test_cfg_value_parser():
    t = "paths:\n  log_dir: \"../a # b\"   # c\n  sub:\n    log_dir: no\nhw:\n  log_dir: /abs/x  # comm\nother:\n  log_dir: null\n"
    assert cr.cfg_value(t, "paths", "log_dir") == "../a # b"
    assert cr.cfg_value(t, "hw", "log_dir") == "/abs/x"
    assert cr.cfg_value(t, "other", "log_dir") is None
    assert cr.cfg_value(t, "missing", "log_dir") is None


def test_steps_normal_and_dry():
    p = cr.derive_paths(REPO, "snom", "mockup", -10)
    d = cr.cfg_dirs(p["cfg"])
    s = cr.build_steps(REPO, p, "/w.yaml", d, False)
    assert [n for n, _ in s] == ["a_plan", "b_reset_r2", "c_reset_r1", "d_status", "e_pose_read", "f_run"]
    m = dict(s)
    assert m["b_reset_r2"][-3:] == ["reset", "--robot", "2"] and m["c_reset_r1"][-3:] == ["reset", "--robot", "1"]
    assert m["e_pose_read"] == [str(REPO / "real_replay/build_hold/pose_read"), "--hw-config", str(p["cfg"]), "--samples", "20",
                                "--period-ms", "100", "--theta-from-robot2", "--phase-source", "flange",
                                "--grasp-command", str(p["grasp_command"])]
    assert m["f_run"][-5:] == ["run", "--grasp-command", str(p["grasp_command"]), "--weights", "/w.yaml"]
    assert m["a_plan"][2:4] == ["--config", str(p["cfg"])]
    sd = cr.build_steps(REPO, p, "/w.yaml", d, True)
    assert [n for n, _ in sd] == ["a_plan", "f_run"] and sd[-1][1][-1] == "--dry-run"
    a = cr.analyze_cmd(REPO, "20261201_101010_123", Path("/r"))
    assert a[1:] == [str(REPO / "tools/analyze_run.py"), "20261201_101010_123", "--log-dir",
                     str(REPO / "real_replay/build/logs"), "--out-md", "/r/analyze.md"]


def test_manifest(tmp_path):
    p = cr.derive_paths(REPO, "snom", "mockup", -10)
    w = tmp_path / "w.yaml"; w.write_text("pesi")
    build = tmp_path / "build"; build.mkdir(); (build / "pose_read").write_bytes(b"bin")
    d = {"paths.build_dir": build, "paths.log_dir": tmp_path / "logs", "hw.log_dir": None}
    args = SimpleNamespace(scenario="snom", mode="mockup", theta0=-10, dry_run=True, weights=str(w))
    now = dt.datetime(2026, 12, 1, 10, 0, 0)
    man = cr.build_manifest(REPO, args, p, d, tmp_path / "run", now, ["x", "--dry-run"])
    f = man["files"]
    assert f["cfg"]["sha256"] == cr.sha256_file(p["cfg"]) and f["weights"]["sha256"] == cr.sha256_file(w)
    assert f["hw_py"]["present"] and f["grasp_command"]["present"]
    assert f["bin_pose_read"]["present"] and not f["bin_satellite_node"]["present"] and f["bin_real_replay"]["sha256"] is None
    assert len(man["git"]["head"]) == 40 and isinstance(man["git"]["dirty_tracked"], bool)
    assert man["argv"] == ["x", "--dry-run"] and man["hostname"] and man["log_dirs"]["hw.log_dir"] is None
    (tmp_path / "run").mkdir()
    cr.write_manifest(tmp_path / "run", man)
    assert json.loads((tmp_path / "run/run_manifest.json").read_text())["files"]["cfg"]["path"] == str(p["cfg"])


def test_new_logs_copy_and_ids(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"; a.mkdir(); b.mkdir()
    old = a / "old.csv"; old.write_text("o"); os.utime(old, (1000, 1000))
    t0 = time.time() - 1
    (a / "20261201_101010_123_task_dryrun_events.csv").write_text("e")
    (a / "20261201_101010_123_task_dryrun.csv").write_text("t")
    (b / "sat.csv").write_text("s")
    found = cr.find_new_files({"paths.log_dir": a, "hw.log_dir": b}, t0)
    assert sorted(p.name for _, p in found) == ["20261201_101010_123_task_dryrun.csv",
                                                 "20261201_101010_123_task_dryrun_events.csv", "sat.csv"]
    assert len(cr.find_new_files({"paths.log_dir": a, "hw.log_dir": a}, t0)) == 2   # stessa cartella una sola volta
    run = tmp_path / "run"; run.mkdir()
    ent = cr.copy_logs(found, run)
    assert all((run / e["dst"]).is_file() and e["sha256"] == cr.sha256_file(run / e["dst"]) for e in ent)
    assert cr.run_ids(found) == ["20261201_101010_123"]


def test_main_missing_file_exits(tmp_path, capsys):
    rc = cr.main(["--scenario", "snom", "--mode", "mockup", "--theta0", "-35", "--session-dir", str(tmp_path),
                  "--weights", str(tmp_path / "w.yaml")])
    assert rc == 2 and not any(tmp_path.iterdir())
    assert "file mancanti" in capsys.readouterr().err


def test_main_stop_on_plan_failure(tmp_path, monkeypatch):
    """Flusso completo senza robot: plan sostituito da un comando che esce con 1 -> stop, manifest e note scritti."""
    w = tmp_path / "w.yaml"; w.write_text("x")
    monkeypatch.setattr(cr, "build_steps", lambda *a, **k: [("a_plan", ["false"]), ("f_run", ["true"])])
    answers = iter(["", "esito ko", "nessuna", "no", ""])
    monkeypatch.setattr("builtins.input", lambda *_: next(answers))
    rc = cr.main(["--scenario", "snom", "--mode", "mockup", "--theta0", "-10", "--session-dir", str(tmp_path / "s"),
                  "--weights", str(w), "--dry-run"])
    assert rc == 0
    (run,) = list((tmp_path / "s").iterdir())
    assert run.name.endswith("_snom_mockup_th0m10")
    man = json.loads((run / "run_manifest.json").read_text())
    assert [s["step"] for s in man["steps"]] == ["a_plan"] and man["steps"][0]["exit_code"] == 1
    assert man["outcome"].startswith("stop: hw.py plan exit 1")
    assert (run / "a_plan.txt").is_file() and "esito: esito ko" in (run / "note.txt").read_text()


def test_sat_csvs_and_analyze_cmd():
    a = Path("/logs")
    found = [("paths.log_dir", a / "x_satellite_node_dryrun.csv"), ("paths.log_dir", a / "x_satellite_node_dryrun.csv.meta.txt"),
             ("paths.log_dir", a / "y_task_dryrun_events.csv"), ("paths.log_dir", a / "z_pose_read.csv")]
    assert cr.sat_csvs(found) == ["/logs/x_satellite_node_dryrun.csv"]
    assert cr.sat_csvs(found + [("hw.log_dir", Path("/h/w_satellite_node_robot.csv"))]) == \
        ["/h/w_satellite_node_robot.csv", "/logs/x_satellite_node_dryrun.csv"]
    assert cr.sat_csvs([("paths.log_dir", a / "x_satellite_node_other.csv")]) == []
    base = cr.analyze_cmd(REPO, "id1", Path("/r"))
    assert "--sat" not in base
    assert cr.analyze_cmd(REPO, "id1", Path("/r"), "/logs/s.csv")[len(base):] == ["--sat", "/logs/s.csv"]


def _run_main_with_fake_steps(tmp_path, monkeypatch, n_sat):
    """main() con passi finti: e_pose_read scrive il CSV di pose_read, f_run scrive task e n_sat CSV del satellite."""
    logs = tmp_path / "logs"; logs.mkdir()
    old = logs / "20261130_090000_000_satellite_node_dryrun.csv"; old.write_text("old")
    os.utime(old, (1000, 1000))                                  # precedente alla run: non va copiato
    w = tmp_path / "w.yaml"; w.write_text("x")
    monkeypatch.setattr(cr, "cfg_dirs", lambda cfg: {"paths.build_dir": tmp_path / "build", "paths.log_dir": logs, "hw.log_dir": None})
    sats = " ".join("%s/20261201_10000%d_000_satellite_node_dryrun.csv %s/20261201_10000%d_000_satellite_node_dryrun.csv.meta.txt"
                    % (logs, i, logs, i) for i in range(n_sat))
    monkeypatch.setattr(cr, "build_steps", lambda *a, **k: [
        ("a_plan", ["true"]),
        ("e_pose_read", ["sh", "-c", "touch %s/20261201_100000_pose_read.csv" % logs]),
        ("f_run", ["sh", "-c", "touch %s/20261201_100001_500_task_dryrun_events.csv %s" % (logs, sats)]),
    ])
    calls = []
    real_analyze = cr.analyze_cmd
    def fake_analyze(*a):
        calls.append(real_analyze(*a))
        return ["true"]
    monkeypatch.setattr(cr, "analyze_cmd", fake_analyze)
    answers = iter(["", "", "", "", "ok", "", "no", ""])         # a, e, f, g + 4 note
    monkeypatch.setattr("builtins.input", lambda *_: next(answers))
    rc = cr.main(["--scenario", "snom", "--mode", "mockup", "--theta0", "-10", "--session-dir", str(tmp_path / "s"),
                  "--weights", str(w), "--dry-run"])
    assert rc == 0
    (run,) = list((tmp_path / "s").iterdir())
    return run, json.loads((run / "run_manifest.json").read_text()), calls, logs


def test_main_copies_pose_read_and_passes_single_sat(tmp_path, monkeypatch, capsys):
    run, man, calls, logs = _run_main_with_fake_steps(tmp_path, monkeypatch, n_sat=1)
    copied = sorted(Path(e["dst"]).name for e in man["logs_copied"])
    assert "20261201_100000_pose_read.csv" in copied                # scritto al passo e, prima di f_run
    assert "20261130_090000_000_satellite_node_dryrun.csv" not in copied   # precedente alla run
    assert all(e["dst"].startswith("logs/paths.log_dir/") for e in man["logs_copied"])
    assert (run / "logs/paths.log_dir/20261201_100000_pose_read.csv").is_file()
    sat = str(logs / "20261201_100000_000_satellite_node_dryrun.csv")
    assert man["analyze_sat_csv"] == sat and man["analyze_run_id"] == "20261201_100001_500"
    assert calls and calls[0][-2:] == ["--sat", sat]
    assert [s["step"] for s in man["steps"]] == ["a_plan", "e_pose_read", "f_run", "g_analyze"]
    assert man["outcome"] == "completata"


@pytest.mark.parametrize("n_sat", [0, 2])
def test_main_no_sat_unless_exactly_one(tmp_path, monkeypatch, capsys, n_sat):
    run, man, calls, _ = _run_main_with_fake_steps(tmp_path, monkeypatch, n_sat=n_sat)
    assert man["analyze_sat_csv"] is None and calls and "--sat" not in calls[0]
    assert "%d CSV del satellite tra i log nuovi" % n_sat in capsys.readouterr().out
