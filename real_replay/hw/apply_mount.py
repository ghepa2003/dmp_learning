#!/usr/bin/env python3
"""apply_mount.py - applica ai hw_config i valori del supporto montato tra flangia e satellite del robot 2.

  apply_mount.py --delta-deg D --spacer-m S [--mass-kg M] [--com-z-m Z] [--files F ...] [--no-tracked] [--dry-run | --check]

Valori scritti (partendo dalle COSTANTI DI BASE qui sotto, MAI dal valore corrente del file: idempotente):
  scene.flange_to_center_m     = 0.1035 + S
  scene.collar_phase_offset_deg = -45   + D
  scene.q7_phase.offset_deg     = -135  + D          (scene.q7_phase.sign deve essere -1, altrimenti errore)
  robot2.q7_window_deg          = [-135 + D, 45 + D]
  mockup.mass_kg = M, z di mockup.com_m = Z          (solo se dati; x, y di com_m restano quelli del file)

D = theta_vero - theta_modello [deg] (D > 0: il satellite e' in ritardo con omega < 0). S = spessore del supporto lungo
z della flangia [m] (il centro si allontana dalla flangia). D = 0 e S = 0 riproducono i file di 85b47dc byte per byte.

Costanti di base: valori di TUTTI i 37 hw_config*.yaml di 85b47dc (identici in ogni file).

Regola della finestra in q7 (dal codice): theta_q7 = q7_phase.offset + sign * q7 (satellite_phase.hpp phaseFromQ7,
hw.py sat_geom), quindi l'immagine di psi_window_deg [lo, hi] e' q7 = (theta - offset) / sign. Aggiungere D all'offset
sposta la finestra in q7 di -sign * D: con sign = -1, di +D. hw.py plan verifica la coerenza (controllo (a)).

Il tool modifica SOLO il valore sulle righe delle chiavi (regex per riga, commenti e allineamento del resto preservati),
nessuna riscrittura del YAML; dopo la modifica rilegge il testo con PyYAML e verifica i valori.

File: di default tutti i real_replay/hw/hw_config*.yaml TRACCIATI da git, piu' quelli dati con --files (al lab esistono
config locali non tracciati). --no-tracked: solo --files. --mass-kg/--com-z-m richiedono --no-tracked: mockup e nomock
hanno masse diverse (0.4 kg / 0.0 kg in 85b47dc) e una massa unica su tutti i file sarebbe sbagliata.

Exit: 0 ok (con --check: tutti i file gia' nello stato richiesto); 1 --check con file da cambiare; 2 errore.
"""

import argparse
import difflib
import math
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))

# Costanti di base (85b47dc).
BASE_FLANGE_TO_CENTER_M = 0.1035
BASE_COLLAR_PHASE_OFFSET_DEG = -45.0
BASE_Q7_OFFSET_DEG = -135.0
BASE_Q7_WINDOW_DEG = (-135.0, 45.0)
REQUIRED_Q7_SIGN = -1


class MountError(Exception):
    pass


def fmt(x):
    """Numero come nei config di 85b47dc: sempre con il punto decimale (0.1035, -45.0, 0.0), niente -0.0, niente
    residui di virgola mobile (0.1035 + 0.019 = 0.1225)."""
    x = round(float(x), 9)
    if x == 0.0:
        x = 0.0
    s = repr(x)
    if "e" in s or "E" in s:
        raise MountError("valore %r non rappresentabile senza notazione esponenziale" % x)
    return s


def targets(delta_deg, spacer_m):
    sign = REQUIRED_Q7_SIGN
    shift = -sign * delta_deg  # spostamento della finestra in q7
    return {
        "flange_to_center_m": BASE_FLANGE_TO_CENTER_M + spacer_m,
        "collar_phase_offset_deg": BASE_COLLAR_PHASE_OFFSET_DEG + delta_deg,
        "q7_offset_deg": BASE_Q7_OFFSET_DEG + delta_deg,
        "q7_window_deg": (BASE_Q7_WINDOW_DEG[0] + shift, BASE_Q7_WINDOW_DEG[1] + shift),
    }


SECTION_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):")
NUM = r"[-+]?[0-9.eE+-]+"
RULES = [
    # (sezione, nome, regex: gruppo 1 = prefisso, gruppo 2 = valore da sostituire, gruppo 3 = resto)
    ("scene", "flange_to_center_m", re.compile(r"^(\s+flange_to_center_m:\s*)(%s)(.*)$" % NUM, re.S)),
    ("scene", "collar_phase_offset_deg", re.compile(r"^(\s+collar_phase_offset_deg:\s*)(%s)(.*)$" % NUM, re.S)),
    ("scene", "q7_offset_deg", re.compile(r"^(\s+q7_phase:\s*\{\s*offset_deg:\s*)(%s)(\s*,\s*sign:.*)$" % NUM, re.S)),
    ("robot2", "q7_window_deg", re.compile(r"^(\s+q7_window_deg:\s*)(\[[^\]]*\])(.*)$", re.S)),
    ("mockup", "mass_kg", re.compile(r"^(\s+mass_kg:\s*)(%s)(.*)$" % NUM, re.S)),
    ("mockup", "com_m", re.compile(r"^(\s+com_m:\s*)(\[[^\]]*\])(.*)$", re.S)),
]


def transform(text, path, delta_deg, spacer_m, mass_kg=None, com_z_m=None):
    """Testo nuovo. Errore se una chiave richiesta manca, compare piu' volte o non e' nella sezione attesa."""
    t = targets(delta_deg, spacer_m)
    wanted = {"flange_to_center_m", "collar_phase_offset_deg", "q7_offset_deg", "q7_window_deg"}
    if mass_kg is not None:
        wanted.add("mass_kg")
    if com_z_m is not None:
        wanted.add("com_m")
    lines = text.splitlines(keepends=True)
    seen = {k: 0 for k in wanted}
    section = None
    out = []
    for ln in lines:
        m = SECTION_RE.match(ln)
        if m:
            section = m.group(1)
        new = ln
        for sec, name, rx in RULES:
            if name not in wanted or section != sec:
                continue
            mm = rx.match(ln)
            if not mm:
                continue
            seen[name] += 1
            if name == "q7_window_deg":
                val = "[%s, %s]" % (fmt(t[name][0]), fmt(t[name][1]))
            elif name == "com_m":
                cur = yaml.safe_load(mm.group(2))
                if not (isinstance(cur, list) and len(cur) == 3):
                    raise MountError("%s: mockup.com_m non e' una lista di 3 numeri" % path)
                val = "[%s, %s, %s]" % (fmt(cur[0]), fmt(cur[1]), fmt(com_z_m))
            elif name == "mass_kg":
                val = fmt(mass_kg)
            else:
                val = fmt(t[name])
            new = mm.group(1) + val + mm.group(3)
        out.append(new)
    for k, n in seen.items():
        if n != 1:
            raise MountError("%s: chiave '%s' trovata %d volte nella sezione attesa (serve esattamente 1)" % (path, k, n))
    result = "".join(out)
    verify(result, path, t, mass_kg, com_z_m)
    return result


def verify(text, path, t, mass_kg, com_z_m):
    """Rilettura YAML: valori scritti == valori voluti, sign == -1."""
    c = yaml.safe_load(text)
    sc, r2, mk = c["scene"], c["robot2"], c["mockup"]
    if int(sc["q7_phase"]["sign"]) != REQUIRED_Q7_SIGN:
        raise MountError("%s: scene.q7_phase.sign = %s, il tool supporta solo -1 (regola della finestra -sign*D)"
                         % (path, sc["q7_phase"]["sign"]))
    got = [float(sc["flange_to_center_m"]), float(sc["collar_phase_offset_deg"]), float(sc["q7_phase"]["offset_deg"]),
           float(r2["q7_window_deg"][0]), float(r2["q7_window_deg"][1])]
    exp = [t["flange_to_center_m"], t["collar_phase_offset_deg"], t["q7_offset_deg"], t["q7_window_deg"][0], t["q7_window_deg"][1]]
    if mass_kg is not None:
        got.append(float(mk["mass_kg"]))
        exp.append(mass_kg)
    if com_z_m is not None:
        got.append(float(mk["com_m"][2]))
        exp.append(com_z_m)
    for g, e in zip(got, exp):
        if not math.isclose(g, e, rel_tol=0.0, abs_tol=1e-9):
            raise MountError("%s: verifica dopo la modifica fallita (letto %r, atteso %r)" % (path, g, e))


def tracked_configs():
    top = subprocess.run(["git", "-C", HERE, "rev-parse", "--show-toplevel"], capture_output=True, text=True)
    if top.returncode != 0:
        raise MountError("git non disponibile o %s non e' in un repository: usa --no-tracked --files ..." % HERE)
    r = subprocess.run(["git", "-C", HERE, "ls-files", "--", "hw_config*.yaml"], capture_output=True, text=True, check=True)
    return [os.path.join(HERE, p) for p in r.stdout.split()]


def build_parser():
    ap = argparse.ArgumentParser(prog="apply_mount.py", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 description=__doc__.split("\n")[0], epilog=__doc__)
    ap.add_argument("--delta-deg", type=float, required=True, help="theta_vero - theta_modello [deg]")
    ap.add_argument("--spacer-m", type=float, required=True, help="spessore del supporto lungo z flangia [m]")
    ap.add_argument("--mass-kg", type=float, default=None, help="mockup.mass_kg (massa TOTALE del carico, richiede --no-tracked)")
    ap.add_argument("--com-z-m", type=float, default=None, help="z di mockup.com_m, frame flangia (richiede --no-tracked)")
    ap.add_argument("--files", nargs="+", default=[], help="config da trattare in aggiunta ai tracciati (o soli, con --no-tracked)")
    ap.add_argument("--no-tracked", action="store_true", help="non includere i hw_config*.yaml tracciati")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--dry-run", action="store_true", help="stampa il diff, non scrive")
    g.add_argument("--check", action="store_true", help="exit 1 se un file non e' gia' nello stato richiesto")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    try:
        for name, v in (("--delta-deg", a.delta_deg), ("--spacer-m", a.spacer_m), ("--mass-kg", a.mass_kg), ("--com-z-m", a.com_z_m)):
            if v is not None and not math.isfinite(v):
                raise MountError("%s non finito" % name)
        if not (-180.0 < a.delta_deg < 180.0):
            raise MountError("--delta-deg fuori da (-180, 180)")
        if not (0.0 <= a.spacer_m <= 0.2):
            raise MountError("--spacer-m fuori da [0, 0.2] m")
        if a.mass_kg is not None and not (0.0 <= a.mass_kg <= 3.0):
            raise MountError("--mass-kg fuori da [0, 3] kg (stesso limite di hw_config.cpp)")
        if (a.mass_kg is not None or a.com_z_m is not None) and not a.no_tracked:
            raise MountError("--mass-kg/--com-z-m richiedono --no-tracked e un elenco esplicito --files "
                             "(mockup e nomock hanno masse diverse)")
        files = ([] if a.no_tracked else tracked_configs()) + [os.path.abspath(f) for f in a.files]
        files = list(dict.fromkeys(files))
        if not files:
            raise MountError("nessun file")
        t = targets(a.delta_deg, a.spacer_m)
        print("apply_mount: D %s deg, S %s m -> flange_to_center_m %s, collar_phase_offset_deg %s, q7_phase.offset_deg %s, "
              "q7_window_deg [%s, %s]%s%s" % (fmt(a.delta_deg), fmt(a.spacer_m), fmt(t["flange_to_center_m"]),
                                              fmt(t["collar_phase_offset_deg"]), fmt(t["q7_offset_deg"]),
                                              fmt(t["q7_window_deg"][0]), fmt(t["q7_window_deg"][1]),
                                              "" if a.mass_kg is None else ", mass_kg %s" % fmt(a.mass_kg),
                                              "" if a.com_z_m is None else ", com_m z %s" % fmt(a.com_z_m)))
        new_texts = {}
        for f in files:
            with open(f, newline="") as fh:
                old = fh.read()
            new_texts[f] = (old, transform(old, f, a.delta_deg, a.spacer_m, a.mass_kg, a.com_z_m))
        changed = [f for f, (o, n) in new_texts.items() if o != n]
        for f, (o, n) in new_texts.items():
            if o != n and (a.dry_run or a.check):
                sys.stdout.writelines(difflib.unified_diff(o.splitlines(keepends=True), n.splitlines(keepends=True), f, f))
        if a.check:
            print("check: %d file, %d da cambiare" % (len(files), len(changed)))
            return 1 if changed else 0
        if a.dry_run:
            print("dry-run: %d file, %d cambierebbero (nessuna scrittura)" % (len(files), len(changed)))
            return 0
        for f in changed:  # scrittura solo dopo che TUTTI i file sono stati trasformati e verificati
            with open(f, "w", newline="") as fh:
                fh.write(new_texts[f][1])
        print("scritti %d file su %d (%d gia' nello stato richiesto)" % (len(changed), len(files), len(files) - len(changed)))
        return 0
    except (MountError, OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as e:
        print("errore: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
