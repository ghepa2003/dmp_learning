#!/usr/bin/env python3
"""
tools/campaign_run.py - esegue i passi di UNA run hardware della campagna scenari, nell'ordine del protocollo,
con log e manifest automatici. Solo libreria standard.

    python3 tools/campaign_run.py --scenario snom --mode mockup --theta0 -30 \
        --session-dir sessioni/20261201 --weights /root/thesis_ws/runs/<fit>/weights.yaml [--dry-run]

Lo script NON decide nulla al posto dell'operatore: prima di ogni passo chiede "Invio per continuare, q per uscire",
e i comandi che muovono i robot (reset, run) chiedono a loro volta le proprie conferme interattive (terminale ereditato).

File derivati (se uno manca: errore e uscita, nessuna cartella creata):
  cfg     = real_replay/hw/hw_config_<scen>_<mode>_th0m<NN>.yaml                       (NN = |theta0|)
  comando = real_replay/hw/examples/campagna_scenari/grasp_cmd_<scen>_w<2|3>_th0m<NN>.yaml  (w3 per somega, w2 per gli altri)

Passi (cartella della run = <session-dir>/<AAAAmmdd_HHMMSS>_<scen>_<mode>_th0m<NN>/):
  a_plan        hw.py plan (deve uscire con 0, altrimenti la run si ferma)
  b_reset_r2    hw.py reset --robot 2
  c_reset_r1    hw.py reset --robot 1
  d_status      hw.py status
  e_pose_read   pose_read --hw-config <cfg> --samples 20 --period-ms 100 --theta-from-robot2 --phase-source <scene.phase_source,
                default flange: q7 per sinc> --grasp-command <gc>
  f_run         hw.py run --grasp-command <gc> --weights <pesi>
  g_analyze     tools/analyze_run.py <id nuovo> --log-dir real_replay/build/logs --out-md <cartella>/analyze.md [--sat <csv>]
                (--sat solo se tra i log nuovi c'e' esattamente un *_satellite_node_<robot|dryrun>.csv; analyze_run lo
                ammette con una sola run: e' il CSV del satellite da usare al posto della ricerca automatica, che prende
                l'ultimo *_satellite_node_<tipo>.csv partito nei 60 s prima del task)
Con --dry-run: b, c, d, e saltati; a f si passa --dry-run.

Ogni passo: sottoprocesso con terminale ereditato; output catturato con `script -q -f -e -c "<comando>" <cartella>/<passo>.txt`
se `script` e' disponibile (-e: script restituisce l'exit code del comando). In run_manifest.json: comando, ora di
inizio/fine, exit code. Dopo f: i file creati dopo l'inizio della run (creazione della cartella della run) in paths.log_dir
e hw.log_dir (dalla cfg; hw.log_dir se presente) sono copiati in <cartella>/logs/<chiave>/ con il loro sha256 nel manifest:
cosi' ci sono anche i CSV di pose_read del passo e (pose_read scrive in paths.log_dir, letto dal suo hw_config.cpp come
log_dir). A fine run: note in note.txt.
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
HW_DIR_REL = Path("real_replay") / "hw"
GC_DIR_REL = HW_DIR_REL / "examples" / "campagna_scenari"
HW_PY_REL = HW_DIR_REL / "hw.py"
ANALYZE_REL = Path("tools") / "analyze_run.py"
ANALYZE_LOG_DIR_REL = Path("real_replay") / "build" / "logs"   # come da protocollo (= paths.log_dir delle config di campagna)
BINARIES = ("satellite_node", "real_replay", "pose_read")
SCENARIOS = ("snom", "somega", "sc", "sinc",
             "cz050", "cyp080", "w330", "cym100", "snomctl", "snomd394", "snomd374", "snomd354")   # prove limite
CFG_SCENARIO = {"snomctl": "snom"}                                                  # config S-nom, comando nuovo
GC_SCENARIO = {"snomd394": "snomctl", "snomd374": "snomctl", "snomd354": "snomctl"}  # config con D ridotto
MODES = ("mockup", "nomock")
MANIFEST = "run_manifest.json"
PROMPT = "Invio per continuare, q per uscire: "


class RunError(Exception):
    """Errore di preparazione (file mancanti, argomenti incoerenti): uscita prima di creare la cartella."""


# ---------------------------------------------------------------------------------------------------------------------
# Percorsi derivati

def theta_tag(theta0: int) -> str:
    """'th0m<NN>' con NN = |theta0|. I nomi dei file codificano theta0 negativo (m = meno): theta0 > 0 e' rifiutato."""
    if theta0 > 0:
        raise RunError("--theta0 %d: i file della campagna sono solo per theta0 <= 0 (th0m<NN>)" % theta0)
    return "th0m%d" % abs(theta0)


def weight_tag(scenario: str) -> str:
    return {"somega": "w3", "w330": "w33"}.get(scenario, "w2")


def derive_paths(repo: Path, scenario: str, mode: str, theta0: int) -> dict:
    """Percorsi (assoluti) di cfg e GraspCommand. Non controlla l'esistenza (vedi check_inputs)."""
    if scenario not in SCENARIOS:
        raise RunError("scenario sconosciuto: %s" % scenario)
    if mode not in MODES:
        raise RunError("modo sconosciuto: %s" % mode)
    tt = theta_tag(theta0)
    return {
        "tag": "%s_%s_%s" % (scenario, mode, tt),
        "cfg": repo / HW_DIR_REL / ("hw_config_%s_%s_%s.yaml" % (CFG_SCENARIO.get(scenario, scenario), mode, tt)),
        "grasp_command": repo / GC_DIR_REL / ("grasp_cmd_%s_%s_%s.yaml" % (GC_SCENARIO.get(scenario, scenario), weight_tag(scenario), tt)),
    }


def check_inputs(paths: dict, weights: Path) -> None:
    missing = [("%s: %s" % (k, p)) for k, p in (("cfg", paths["cfg"]), ("comando", paths["grasp_command"]),
                                                 ("pesi", weights)) if not Path(p).is_file()]
    if missing:
        raise RunError("file mancanti:\n  " + "\n  ".join(missing))


def run_dir_name(now: dt.datetime, tag: str) -> str:
    return "%s_%s" % (now.strftime("%Y%m%d_%H%M%S"), tag)


# ---------------------------------------------------------------------------------------------------------------------
# Lettura minima della cfg (solo chiavi scalari di secondo livello: niente PyYAML, solo libreria standard)

def _yaml_scalar(raw: str):
    raw = raw.strip()
    if raw[:1] in ("'", '"'):
        q = raw[0]
        end = raw.find(q, 1)
        return raw[1:end] if end > 0 else raw[1:]
    raw = raw.split(" #", 1)[0].split("\t#", 1)[0].strip()
    if raw in ("", "~", "null", "Null", "NULL"):
        return None
    return raw


def cfg_value(text: str, section: str, key: str):
    """Valore di <section>.<key> (scalare) in un YAML a blocchi; None se assente. Sezione = riga non indentata 'section:'."""
    in_sec = False
    sec_re = re.compile(r"^%s:\s*(#.*)?$" % re.escape(section))
    key_re = re.compile(r"^\s+%s:\s*(.*)$" % re.escape(key))
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if not line[0].isspace():
            in_sec = bool(sec_re.match(line))
            continue
        if in_sec:
            m = key_re.match(line)
            # solo chiavi al primo livello di indentazione della sezione
            if m and (len(line) - len(line.lstrip())) <= 2:
                return _yaml_scalar(m.group(1))
    return None


def cfg_dirs(cfg_path: Path) -> dict:
    """paths.build_dir, paths.log_dir, hw.log_dir risolti rispetto alla cartella della cfg (come hw.py). None se assenti."""
    text = Path(cfg_path).read_text()
    base = Path(cfg_path).resolve().parent
    out = {}
    for name, (sec, key) in {"paths.build_dir": ("paths", "build_dir"), "paths.log_dir": ("paths", "log_dir"),
                             "hw.log_dir": ("hw", "log_dir")}.items():
        v = cfg_value(text, sec, key)
        out[name] = None if v is None else Path(os.path.normpath(v if os.path.isabs(v) else base / v))
    return out


# ---------------------------------------------------------------------------------------------------------------------
# Manifest

def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def file_entry(path) -> dict:
    p = Path(path)
    if p.is_file():
        return {"path": str(p), "present": True, "sha256": sha256_file(p)}
    return {"path": str(p), "present": False, "sha256": None}


def git_info(repo: Path) -> dict:
    def git(*a):
        r = subprocess.run(["git", "-C", str(repo), *a], capture_output=True, text=True)
        return r.returncode, r.stdout
    rc, head = git("rev-parse", "HEAD")
    if rc != 0:
        return {"head": None, "branch": None, "dirty_tracked": None, "dirty_files": None}
    _, branch = git("rev-parse", "--abbrev-ref", "HEAD")
    _, st = git("status", "--porcelain", "--untracked-files=no")   # solo file tracciati
    files = [ln[3:] for ln in st.splitlines() if ln.strip()]
    return {"head": head.strip(), "branch": branch.strip(), "dirty_tracked": bool(files), "dirty_files": files}


def build_manifest(repo: Path, args, paths: dict, dirs: dict, run_dir: Path, now: dt.datetime, argv) -> dict:
    build = dirs.get("paths.build_dir")
    files = {
        "cfg": file_entry(paths["cfg"]),
        "grasp_command": file_entry(paths["grasp_command"]),
        "weights": file_entry(args.weights),
        "hw_py": file_entry(repo / HW_PY_REL),
    }
    for b in BINARIES:
        files["bin_" + b] = file_entry(build / b) if build else {"path": None, "present": False, "sha256": None}
    return {
        "schema": "campaign_run/1",
        "created": now.isoformat(timespec="seconds"),
        "run_dir": str(run_dir),
        "scenario": args.scenario,
        "mode": args.mode,
        "theta0_deg": args.theta0,
        "dry_run": bool(args.dry_run),
        "argv": list(argv),
        "hostname": socket.gethostname(),
        "git": git_info(repo),
        "files": files,
        "log_dirs": {k: (str(v) if v else None) for k, v in dirs.items() if k.endswith("log_dir")},
        "steps": [],
        "logs_copied": [],
        "analyze_run_id": None,
        "outcome": None,
    }


def write_manifest(run_dir: Path, man: dict) -> None:
    """Scrittura atomica (tmp + rename): il manifest resta leggibile anche se la run si interrompe."""
    tmp = run_dir / (MANIFEST + ".tmp")
    tmp.write_text(json.dumps(man, indent=2, ensure_ascii=False) + "\n")
    os.replace(tmp, run_dir / MANIFEST)


# ---------------------------------------------------------------------------------------------------------------------
# Passi

def hw_cmd(repo: Path, cfg: Path, *sub) -> list:
    return [sys.executable, str(repo / HW_PY_REL), "--config", str(cfg), *sub]


def build_steps(repo: Path, paths: dict, weights, dirs: dict, dry_run: bool) -> list:
    """Passi a-f come (nome, argv). g dipende dall'id della run nuova ed e' costruito dopo f (analyze_cmd)."""
    cfg, gc = paths["cfg"], paths["grasp_command"]
    build = dirs.get("paths.build_dir") or (repo / "real_replay" / "build")
    steps = [("a_plan", hw_cmd(repo, cfg, "plan", "--grasp-command", str(gc), "--weights", str(weights)))]
    if not dry_run:
        # scene.phase_source della cfg (opzionale, default flange): la fase di pose_read e' quella pubblicata da satellite_node
        phase = (cfg_value(Path(cfg).read_text(), "scene", "phase_source") if Path(cfg).is_file() else None) or "flange"
        steps += [
            ("b_reset_r2", hw_cmd(repo, cfg, "reset", "--robot", "2")),
            ("c_reset_r1", hw_cmd(repo, cfg, "reset", "--robot", "1")),
            ("d_status", hw_cmd(repo, cfg, "status")),
            ("e_pose_read", [str(build / "pose_read"), "--hw-config", str(cfg), "--samples", "20", "--period-ms", "100",
                             "--theta-from-robot2", "--phase-source", phase, "--grasp-command", str(gc)]),
        ]
    run = hw_cmd(repo, cfg, "run", "--grasp-command", str(gc), "--weights", str(weights))
    if dry_run:
        run.append("--dry-run")
    steps.append(("f_run", run))
    return steps


def analyze_cmd(repo: Path, run_id: str, run_dir: Path, sat_csv=None) -> list:
    cmd = [sys.executable, str(repo / ANALYZE_REL), run_id, "--log-dir", str(repo / ANALYZE_LOG_DIR_REL),
           "--out-md", str(run_dir / "analyze.md")]
    if sat_csv:
        cmd += ["--sat", str(sat_csv)]  # analyze_run: ammesso solo con una run (qui sempre una)
    return cmd


def wrap_with_script(argv: list, capture: Path):
    """Comando effettivo: con `script` (pty, terminale interattivo conservato) se disponibile, altrimenti argv diretto."""
    if shutil.which("script"):
        return ["script", "-q", "-f", "-e", "-c", shlex.join(argv), str(capture)], str(capture)
    return list(argv), None


def run_step(name: str, argv: list, run_dir: Path, cwd: Path) -> dict:
    """Esegue un passo con terminale ereditato. Ctrl-C arriva al figlio (stesso gruppo di processi): qui si continua ad
    aspettarne l'uscita, cosi' il manifest registra comunque fine ed exit code."""
    real, capture = wrap_with_script(argv, run_dir / ("%s.txt" % name))
    rec = {"step": name, "cmd": shlex.join(argv), "exec": shlex.join(real), "capture": capture,
           "start": dt.datetime.now().isoformat(timespec="milliseconds"), "t_start_unix": time.time(),
           "end": None, "exit_code": None}
    print("\n>>> [%s] %s\n" % (name, rec["cmd"]), flush=True)
    try:
        p = subprocess.Popen(real, cwd=str(cwd))
    except OSError as e:
        rec["end"] = dt.datetime.now().isoformat(timespec="milliseconds")
        rec["error"] = str(e)
        print("!!! [%s] impossibile avviare: %s" % (name, e), flush=True)
        return rec
    while True:
        try:
            rc = p.wait()
            break
        except KeyboardInterrupt:
            print("\n(campaign_run: Ctrl-C inoltrato al comando, attendo che termini)", flush=True)
    rec["end"] = dt.datetime.now().isoformat(timespec="milliseconds")
    rec["exit_code"] = rc
    print("\n<<< [%s] exit code %s" % (name, rc), flush=True)
    return rec


# ---------------------------------------------------------------------------------------------------------------------
# Log dopo il run

def find_new_files(dirs: dict, t0: float) -> list:
    """(chiave, percorso) dei file regolari con mtime >= t0 nelle cartelle di log (non ricorsivo, cartelle duplicate una volta)."""
    out, seen = [], set()
    for key in ("paths.log_dir", "hw.log_dir"):
        d = dirs.get(key)
        if not d or not Path(d).is_dir() or Path(d).resolve() in seen:
            continue
        seen.add(Path(d).resolve())
        for e in sorted(os.scandir(d), key=lambda e: e.name):
            if e.is_file(follow_symlinks=False) and e.stat().st_mtime >= t0:
                out.append((key, Path(e.path)))
    return out


def copy_logs(found: list, run_dir: Path) -> list:
    entries = []
    for key, src in found:
        dst_dir = run_dir / "logs" / key
        dst_dir.mkdir(parents=True, exist_ok=True)
        dst = dst_dir / src.name
        shutil.copy2(src, dst)
        entries.append({"source_key": key, "src": str(src), "dst": str(dst.relative_to(run_dir)), "sha256": sha256_file(dst)})
    return entries


TASK_EVENTS_RE = re.compile(r"^(.*)_task_(robot|dryrun)_events\.csv$")


SAT_CSV_RE = re.compile(r"_satellite_node_(robot|dryrun)\.csv$")


def sat_csvs(found: list) -> list:
    """CSV del satellite_node tra i log nuovi (non i .meta.txt), percorsi originali nella cartella di log."""
    return sorted(str(p) for _, p in found if SAT_CSV_RE.search(p.name))


def run_ids(found: list) -> list:
    """Id delle run task nuove (prefisso del nome prima di _task_<robot|dryrun>_events.csv), per analyze_run.py."""
    return sorted({m.group(1) for _, p in found for m in [TASK_EVENTS_RE.match(p.name)] if m})


# ---------------------------------------------------------------------------------------------------------------------
# Interazione

def ask_continue(step: str) -> bool:
    while True:
        try:
            a = input("\n[%s] %s" % (step, PROMPT)).strip().lower()
        except EOFError:
            return False
        if a == "":
            return True
        if a == "q":
            return False
        print("risposta non valida: Invio oppure q")


def ask(prompt: str) -> str:
    try:
        return input(prompt).strip()
    except EOFError:
        return ""


def collect_notes(run_dir: Path, man: dict) -> None:
    print("\nNote della run (Invio = vuoto).")
    esito = ask("Esito: ")
    anomalie = ask("Anomalie: ")
    video = ask("Video registrato (si/no): ")
    altro = ask("Altro: ")
    txt = ("run: %s\nesito_script: %s\n\nesito: %s\nanomalie: %s\nvideo: %s\naltro: %s\n"
           % (run_dir.name, man.get("outcome"), esito, anomalie, video, altro))
    (run_dir / "note.txt").write_text(txt)


# ---------------------------------------------------------------------------------------------------------------------

def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", required=True, choices=SCENARIOS)
    ap.add_argument("--mode", required=True, choices=MODES)
    ap.add_argument("--theta0", required=True, type=int, help="fase di partenza in gradi, es. -30 (-> th0m30)")
    ap.add_argument("--session-dir", required=True, help="cartella della sessione: la run va in una sua sottocartella")
    ap.add_argument("--weights", required=True, help="YAML dei pesi ProDMP")
    ap.add_argument("--dry-run", action="store_true", help="salta reset/status/pose_read e passa --dry-run a hw.py run")
    a = ap.parse_args(argv)
    a.weights = str(Path(a.weights).resolve())
    return a


def main(argv=None) -> int:
    argv_full = list(sys.argv if argv is None else ["tools/campaign_run.py", *argv])
    args = parse_args(argv_full[1:])
    try:
        paths = derive_paths(REPO, args.scenario, args.mode, args.theta0)
        check_inputs(paths, Path(args.weights))
    except RunError as e:
        print("campaign_run: ERRORE: %s" % e, file=sys.stderr)
        return 2
    dirs = cfg_dirs(paths["cfg"])

    t_run_start = time.time()  # riferimento per i log da copiare (anche quelli di pose_read, passo e)
    now = dt.datetime.fromtimestamp(t_run_start)
    run_dir = Path(args.session_dir).resolve() / run_dir_name(now, paths["tag"])
    run_dir.mkdir(parents=True, exist_ok=False)
    man = build_manifest(REPO, args, paths, dirs, run_dir, now, argv_full)
    man["run_start_unix"] = t_run_start
    write_manifest(run_dir, man)

    print("campaign_run: run %s%s" % (run_dir, "  [DRY-RUN]" if args.dry_run else ""))
    print("  cfg     %s\n  comando %s\n  pesi    %s" % (paths["cfg"], paths["grasp_command"], args.weights))
    g = man["git"]
    print("  git     %s  dirty(tracciati)=%s" % (g["head"], g["dirty_tracked"]))
    for b in BINARIES:
        if not man["files"]["bin_" + b]["present"]:
            print("  ATTENZIONE: binario %s assente (%s)" % (b, man["files"]["bin_" + b]["path"]))
    if dirs.get("hw.log_dir") is None:
        print("  nota: hw.log_dir assente nella cfg, si usa solo paths.log_dir")

    try:
        outcome = "completata"
        for name, cmd in build_steps(REPO, paths, args.weights, dirs, args.dry_run):
            if not ask_continue(name):
                outcome = "interrotta dall'operatore prima di %s" % name
                break
            rec = run_step(name, cmd, run_dir, REPO)
            man["steps"].append(rec)
            write_manifest(run_dir, man)
            if name == "a_plan" and rec["exit_code"] != 0:
                outcome = "stop: hw.py plan exit %s" % rec["exit_code"]
                print("campaign_run: hw.py plan non e' uscito con 0: la run si ferma qui.")
                break
            if rec["exit_code"] != 0:
                print("campaign_run: ATTENZIONE: %s uscito con %s (decide l'operatore se proseguire)" % (name, rec["exit_code"]))
            if name == "f_run":
                found = find_new_files(dirs, t_run_start)
                man["logs_copied"] = copy_logs(found, run_dir)
                write_manifest(run_dir, man)
                print("campaign_run: %d file di log copiati in %s" % (len(found), run_dir / "logs"))
                ids = run_ids(found)
                if len(ids) == 1:
                    run_id = ids[0]
                else:
                    print("campaign_run: id della run nuova non univoco dai log (%s)." % (ids or "nessuno"))
                    run_id = ask("Id per analyze_run.py (Invio = salta l'analisi): ")
                man["analyze_run_id"] = run_id or None
                write_manifest(run_dir, man)
                if not run_id:
                    outcome = "completata senza analisi (id run assente)"
                    break
                sats = sat_csvs(found)
                sat = sats[0] if len(sats) == 1 else None
                man["analyze_sat_csv"] = sat
                write_manifest(run_dir, man)
                if sat:
                    print("campaign_run: analyze_run --sat %s" % sat)
                else:
                    print("campaign_run: %d CSV del satellite tra i log nuovi (%s): --sat NON passato, analyze_run cerca da solo"
                          % (len(sats), ", ".join(os.path.basename(s) for s in sats) or "nessuno"))
                if not ask_continue("g_analyze"):
                    outcome = "interrotta dall'operatore prima di g_analyze"
                    break
                rec = run_step("g_analyze", analyze_cmd(REPO, run_id, run_dir, sat), run_dir, REPO)
                man["steps"].append(rec)
    except KeyboardInterrupt:
        outcome = "interrotta (Ctrl-C) fuori da un passo"
        print()
    man["outcome"] = outcome
    man["finished"] = dt.datetime.now().isoformat(timespec="seconds")
    write_manifest(run_dir, man)
    print("\ncampaign_run: esito %s" % outcome)
    try:
        collect_notes(run_dir, man)
    except KeyboardInterrupt:
        print("\n(note non salvate)")
    print("campaign_run: manifest %s" % (run_dir / MANIFEST))
    return 0


if __name__ == "__main__":
    sys.exit(main())
