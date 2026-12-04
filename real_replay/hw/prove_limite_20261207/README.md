# Prove limite di lunedì 7/12

Preparazione offline del 4/12/2026, base `origin/hw-hold` (d57889e). Nessun robot è stato contattato.
Tutti i percorsi sono relativi alla radice del repository (`/root/thesis_ws` al lab).

## Comandi di presa

Scadenza: `stamp_unix_s` + 604800 s (7 giorni), ora italiana secondo l'orologio del PC di sviluppo.

| comando (`grasp_cmd_<nome>.yaml`) | k | theta* | theta_trig | costo | scade |
|---|---|---|---|---|---|
| snomctl_w2_th0m30 | 2 | -122 | -79.068 | 30.0087 | 11/12 12:15:04 |
| cz050_w2_th0m30 / m10 / m50 | 2 | -122 | -79.068 | 67.3869 | 11/12 12:15:10 / 12:15:16 / 12:15:22 |
| cyp080_w2_th0m30 / m10 / m50 | 2 | -120 | -77.068 | 92.1995 | 11/12 12:15:28 / 12:15:34 / 12:15:40 |
| w330_w33_th0m15 / m10 / m20 | 2 | -122 | -51.162 | 30.0087 | 11/12 12:15:46 / 12:15:52 / 12:15:58 |
| cym100_w2_th0m20 / m10 / m30 | 0 | -90 | -47.068 | 128.1695 | 11/12 12:16:04 / 12:16:10 / 12:16:16 |

## Run

| scenario | theta0 | config (`hw_config_<nome>.yaml`) | comando |
|---|---|---|---|
| snomctl (controllo) | -30 | snom_mockup_th0m30 (tracciata) | snomctl_w2_th0m30 |
| cz050 | -30, -10, -50 | cz050_mockup_th0mNN | cz050_w2_th0mNN |
| cyp080 | -30, -10, -50 | cyp080_mockup_th0mNN | cyp080_w2_th0mNN |
| w330 | -15, -10, -20 | w330_mockup_th0mNN | w330_w33_th0mNN |
| cym100 | -20, -10, -30 | cym100_mockup_th0mNN | cym100_w2_th0mNN |
| snomd394, snomd374, snomd354 | -30 | snomdXXX_mockup_th0m30 | snomctl_w2_th0m30 |

Attenzione:

- `cym100` theta0 -30: l'intervallo ammesso è [-31.07, -5]; il margine è di 1.07 gradi.
- `w330`: `|omega| = 3.3` produce il solo avviso E (dominio {2, 3}).
- Blocco C: la fase pubblicata è più bassa di 3, 5 e 7 gradi rispetto alla calibrazione D = 42.4. Se la calibrazione è corretta,
  il satellite reale al contatto è in ritardo di 3, 5 e 7 gradi (delta +3, +5, +7). Dal calcolo offline sulla traiettoria
  comandata la clearance minima prevista è 24.5, 17.3 e 10.3 mm (solo mano e dita).
- I commenti di testa dei tre config del blocco C citano ancora D = 42.4: contano i valori.

## Esecuzione con campaign_run.py

`tools/campaign_run.py` conosce gli scenari delle prove limite.

    python3 tools/campaign_run.py --scenario cz050 --mode mockup --theta0 -30 \
        --session-dir sessioni/20261207 --weights /root/thesis_ws/runs/20261124T165020_prodmp/weights.yaml

Il manifest della run è identico per struttura a quello della campagna.

## Alternativa manuale

    CFG=real_replay/hw/hw_config_cz050_mockup_th0m30.yaml
    GC=real_replay/hw/examples/campagna_scenari/grasp_cmd_cz050_w2_th0m30.yaml
    W=/root/thesis_ws/runs/20261124T165020_prodmp/weights.yaml
    OUT=sessioni/20261207/$(date +%Y%m%d_%H%M%S)_cz050_mockup_th0m30; mkdir -p $OUT; touch $OUT/.inizio
    sha256sum $CFG $GC $W real_replay/hw/hw.py real_replay/build_hold/{satellite_node,real_replay,pose_read} > $OUT/manifest.sha256
    git rev-parse HEAD > $OUT/git.txt; git status --porcelain --untracked-files=no >> $OUT/git.txt
    step() { n=$1; shift; script -q -f -e -c "$*" $OUT/$n.txt; echo "$n exit $?" >> $OUT/exit.txt; }

    step a_plan      python3 real_replay/hw/hw.py --config $CFG plan --grasp-command $GC --weights $W    # fermarsi se exit != 0
    step b_reset_r2  python3 real_replay/hw/hw.py --config $CFG reset --robot 2
    step c_reset_r1  python3 real_replay/hw/hw.py --config $CFG reset --robot 1
    step d_status    python3 real_replay/hw/hw.py --config $CFG status
    step e_pose_read real_replay/build_hold/pose_read --hw-config $CFG --samples 20 --period-ms 100 --theta-from-robot2 --phase-source flange --grasp-command $GC
    step f_run       python3 real_replay/hw/hw.py --config $CFG run --grasp-command $GC --weights $W
    mkdir -p $OUT/logs; find real_replay/build/logs -maxdepth 1 -type f -newer $OUT/.inizio -exec cp -p {} $OUT/logs/ \;
    (cd $OUT && sha256sum logs/* >> manifest.sha256)
    ls $OUT/logs                       # prendere ID (prefisso di *_task_robot_events.csv) e il CSV del satellite
    step g_analyze   python3 tools/analyze_run.py ID --log-dir real_replay/build/logs --out-md $OUT/analyze.md --sat real_replay/build/logs/FILE_satellite_node_robot.csv

La sequenza manuale non è stata eseguita.

## Misura di precisione

Config `hw_config_prec_mockup_th0m{150,122,100,75}.yaml`, comando `snomctl_w2_th0m30`. Solo reset del robot 2, nessuna run.

    CFG=real_replay/hw/hw_config_prec_mockup_th0m122.yaml
    GC=real_replay/hw/examples/campagna_scenari/grasp_cmd_snomctl_w2_th0m30.yaml
    python3 real_replay/hw/hw.py --config $CFG reset --robot 2
    python3 real_replay/hw/hw.py --config $CFG status
    real_replay/build_hold/pose_read --hw-config $CFG --samples 20 --period-ms 100 --theta-from-robot2 --phase-source flange --grasp-command $GC

`--phase-source flange` va indicato: il default di `pose_read` è q7.

Il config psi0 = -150 usa il seme IK q7 = 0 (gli altri -135). Con il seme -135 `hw.py ik` lo rifiuta: il seme corrisponde a
theta = +42.4 gradi, dista più di 180 gradi dall'obiettivo e la soluzione gira dalla parte sbagliata.

Robot 2, `hw.py ik` (offline), 4/4 ESITO OK. J1..J6 = [-90, -32.822, 0, -88.165, 0, 55.343] gradi in tutti i casi.
Margine minimo 56.3 gradi (J6), richiesto 10.

| psi0 | J7 [gradi] | margine J7 [gradi] |
|---|---|---|
| -150 | 57.4 | 108.6 |
| -122 | 29.4 | 136.6 |
| -100 | 7.4 | 158.6 |
| -75 | -17.6 | 148.4 |

Robot 1, posa nominale di presa (solo cinematica, IK continuata a partire da theta*). Margine di almeno 10 gradi per theta in
**[-171, -72]**.

| theta | margine minimo [gradi] | giunto | posizione TCP [m] |
|---|---|---|---|
| -150 | 25.0 | J2 | -0.1370, 0.5624, 0.7000 |
| -122 | 40.3 | J6 | -0.0470, 0.5165, 0.7000 |
| -100 | 18.4 | J6 | 0.0327, 0.5137, 0.7000 |
| -75 | 16.1 | J1 | 0.1168, 0.5468, 0.7000 |

A theta = -75 il robot 1 è in una configurazione lontana da quella di theta* (q1 = 149.9, q3 = -59.2 gradi).
Dettaglio in `precisione_theta.csv`. Collisioni e carico non sono considerati.

## Posa di partenza del robot 2 (gradi, da `hw.py ik`)

| caso | J1..J6 | margine minimo |
|---|---|---|
| S-nom, w330 | -90, -32.822, 0, -88.165, 0, 55.343 | 56.3 |
| cz050 | -90, -24.208, 0, -70.634, 0, 46.426 | 47.4 |
| cyp080 | -90, -43.013, 0, -93.218, 0, 50.205 | 51.2 |
| cym100 | -90, -17.768, 0, -76.385, 0, 58.618 | 59.6 |

J7 = -92.6 - theta0 (theta0 -10: -82.6; -15: -77.6; -20: -72.6; -30: -62.6; -50: -42.6).
Nel blocco C: J7 = -65.6 (D 39.4), -67.6 (D 37.4), -69.6 (D 35.4).

## Provenienza dei comandi

- Generatore: `tools/make_hw_grasp_command.py` (tracciato, d57889e). `run_candidate_sc.py` e `_scan_scenari_20261201` **non** sono stati usati.
- Planner: compilato dai sorgenti `src/` di d57889e, container `franka:latest` senza rete.
- Parametri: `config/grasp_planner_hardware_j1p90_B_open040_j1ns1.yaml` (snomctl, w330 con `--omega-deg-s -3.3`) e
  `config/grasp_planner_hardware_{cz050,cyp080,cym100}_j1ns1.yaml` (nuovi, cambiano solo le due righe del centro).
- Pesi: `runs/20261124_172838_fit_demo_20261124T165020` (`weights.yaml` sha256 50326451..., `weights_demo_params.yaml` b273470d...).
- URDF: `fer_flat_effort.urdf`. Mesh della mano: pacchetto `franka_description` copiato dal container `franka` del PC di sviluppo.
- Controllo: i comandi nominale, cz050, cyp080, cym100 e w330 (theta0 -10) coincidono, a meno di commenti e timestamp, con quelli
  della mappa del 4/12 generati con `run_candidate_sc.py`.
- Il comando S-nom nuovo coincide con quello tracciato a meno di timestamp, `selection_elapsed_s` e `provisional_delay_s`.

## Verifiche

- `campaign_run.py --dry-run` (patch applicata): 16/16 completate, `a_plan`, `f_run`, `g_analyze` exit 0; `hw.py plan` FATTIBILE,
  `real_replay` e `satellite_node` exit 0 (12 del blocco B, controllo S-nom, 3 del blocco C).
- `tools/test_campaign_run.py`: 17/17.
- `tools/test_campaign_run.py`, `tools/test_make_hw_grasp_command.py`, `test_hw_plan.py`, `test_reach_check.py`: 72 passati,
  1 saltato, 7 falliti in `test_hw_plan.py`. Gli stessi 7 falliscono su d57889e senza modifiche.
- `hw.py ik` sui 4 config di precisione: 4/4 OK.
- I binari dei dry-run sono stati compilati in `/tmp/lim`, con libfranka non-rt compilata da una copia dei sorgenti.
  Non sono i binari del lab.

## Trasferimento al lab

I file sono nel branch `hw-limiti` (non pubblicato con push). Sul PC di sviluppo:

    git -C ~/thesis_ws_limiti bundle create ~/hw-limiti.bundle d57889e..hw-limiti

Al lab, in un checkout che contiene d57889e:

    cd /root/thesis_ws && git fetch /percorso/hw-limiti.bundle hw-limiti && git checkout FETCH_HEAD
    sha256sum -c real_replay/hw/prove_limite_20261207/MANIFEST.sha256
