# tools

The scripts used to tune Cartographer and Nav2 for this robot, kept as they were
used (2026-12-15 to 12-29). They measured settings in Gazebo, on recorded bags and on
the Pi, and produced the values now in `src/cartographer/config/` and `src/nav2/config/`.
Results: `test/README.md`, `src/nav2/README.md`.

**They are a record, not a polished package.** Read "Before you run anything" first.

```
tools/
├── carto_bench/   Cartographer: bag replay, Docker sweep, Gazebo bags, live Pi runs, final report
├── nav_bench/     Nav2: Gazebo + Nav2 runs, AMCL, startup hangs, narrow corners, real-robot tools
│   └── mppi/      MPPI tuning of tb3_nav2 (the final values) and the real-drive tools
└── src/lessons/   arena map and geometry the scripts import (from an earlier project)
```

## Before you run anything

- **Folder names matter.** Scripts find each other by relative path
  (`nav_bench/mppi/lab.py` imports `../drive.py`, `../../carto_bench/gazebo/make_bag.py`
  and `../../src/lessons/19-open-rmf/arena_map.py`). Run them from inside `tools/`.
- **Some paths are absolute.** `mppi/lab.py` uses `/home/pa28/workspaces/ros_ws/src/nav2`
  and `~/maps/arena_real_1.yaml`; `startup/*.sh` and `final/hang_test.py` use
  `/home/pa28/...` too. Change them for another user or folder. `arena_real_1.yaml` is
  in `sim/map/`.
- **ROS domains.** Every tool uses a private domain (80–95) and most set
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`; several refuse to start if other nodes are
  on their domain. The real robot was on domain 70: tools marked **moves the robot**
  are the only ones that talk to it.
- **Pi access.** Tools that run on the Pi use `ssh`; for `mppi/` copy
  `mppi/pi.env.example` to `pi.env`, put in the Pi's IP and `source` it.
- **What is not here:** bags, results, videos, PDFs and generated configs
  (`nav_bench/configs/` comes from `configs.py`). They stay on the laptop in
  `~/workspaces/waffle_mpx/{carto_bench,nav_bench}`.
- **Known break:** runs of the *original* Nav2 values (`lab.py` variant `base`, or
  `rear=False`) copy files from `.backup-20261228-mppi/`, removed on 2026-12-29
  (summarized in `src/nav2/README.md`). `lab.py test` stops there for the same reason.
  `drive.py test` passes.
- Requirements: ROS 2 Lyrical with Nav2, `ros_gz_sim`, `ros_gz_bridge`,
  `nav2_minimal_tb3_sim`, Python `numpy`, `scipy`, `matplotlib`, `pyyaml`, `ffmpeg`;
  Docker for `carto_bench/sweep.py`.

## How they were used

**Cartographer** (`carto_bench/`)

1. `gazebo/make_bag.py` drives the arena in Gazebo with the real robot's LiDAR and wheel
   errors and records a bag with ground truth; `gazebo/add_imu.py` adds an IMU.
2. `run.py` replays a bag through Cartographer at 1× and scores CPU, latency, ATE, RPE
   and the map; `sweep.py` runs every setting of `experiments.json` (Lua files in
   `configs/`) in the Docker image of `docker/`, three at a time.
3. The best settings were run live on the Pi with `live.py` (Gazebo on the laptop,
   Cartographer on the Pi) and logged with `pi_log.py`.
4. `final/` checks and draws the final choice (`final/turtlebot3_2d.lua`, which became
   `src/cartographer/config/cartographer.lua`).

**Nav2** (`nav_bench/`)

1. `bench.py` runs lists of experiments: `stack.py` (Nav2 and Cartographer or AMCL, on
   the Pi or the laptop) against `drive.py` (Gazebo world, goals, scoring); `configs.py`
   builds each experiment's parameters from `experiments.json`.
2. Side studies: `amcl/` (AMCL settings on recorded drives), `startup/` (lifecycle
   manager start hangs, gave the 5 s delay), `retry/` (late service answers),
   `corner/` (why the robot got stuck in narrow bays with RPP).
3. `real/` put the tested settings on the real robot and drove it (`lap.py`).
4. `mppi/` tuned the present `tb3_nav2` (MPPI + rotation shim) in Gazebo with Pi load
   checks, recorded and analysed the real drives, and made the report and videos.

## carto_bench

Run in `carto_bench/` with ROS sourced.

| Script | What it does | Usage |
|---|---|---|
| `gazebo/make_bag.py` | Drives the real arena map in Gazebo and records a bag with the real robot's errors, for `run.py` | `make_bag.py OUT_BAG [--laps N] [--seed N] [--speed M/S] [--turn RAD/S] [--pause SEC]` |
| `gazebo/add_imu.py` | Copies a `make_bag.py` bag and adds the `/imu` a robot would publish (yaw rate and gravity only) | `add_imu.py IN_BAG OUT_BAG` |
| `gazebo/watch.sh` | One live drive on the laptop: Gazebo window, Cartographer's map in RViz, scores from `live.py` | `watch.sh CONFIG.lua NAME [make_bag.py options]` |
| `run.py` | Replays a bag through Cartographer at 1×; writes CPU, memory, latency, ATE, RPE and the map | `run.py CONFIG.lua BAG OUT.json [--duration SEC] [--grid-period SEC] [--map-resolution M]` |
| `sweep.py` | Runs `experiments.json` in Docker, three at a time, and rebuilds `results/results.csv`; resumable | `sweep.py [ID ...] [--repeat N] [--bag NAME] [--duration SEC]` / `sweep.py --ledger` |
| `live.py` | Cartographer on the Pi while Gazebo on the laptop drives, scored against ground truth | Pi: `live.py pi CONFIG.lua OUT.json`; laptop: `CARTO_LIVE=1 python3 gazebo/make_bag.py BAG` |
| `pi_log.py` | On the Pi: logs CPU, temperature and memory every second whenever Cartographer runs; read-only | `pi_log.py [folder]` (default `~/carto_logs`) |
| `filter_bag.py` | Copies a bag with only SLAM inputs and ground truth, without the recorded map→odom TF | see the script |
| `nodeadlock.cc` | Turns off abseil's lock-order tracking that made Cartographer abort; same purpose as `src/cartographer/src/absl_deadlock_off.cpp` | built as a preload library |
| `docker/Dockerfile` | Cartographer image for `sweep.py` (same build options as on the Pi); put the patched sources in `docker/src/` | `docker build` |
| `experiments.json`, `configs/*.lua` | Every Cartographer setting tried | read by `sweep.py` |
| `final/check.py` | Proves `final/turtlebot3_2d.lua` resolves to the tested values | `python3 final/check.py` |
| `final/pair.py` | Final setting against the previous best on the same 13 drives, two replays each | `python3 final/pair.py` |
| `final/stats.py` | Statistics, distribution plot and ranking over the 13 simulated drives | `python3 final/stats.py FINAL_CONFIG` |
| `final/report_table.py` | Every setting ever tried with its verdict, as Markdown | `python3 final/report_table.py > final/settings.md` |
| `final/maps.py`, `final/before_after.py`, `final/graph.py` | Report pictures: maps per setting, original vs final, CPU vs accuracy | `python3 final/<script>.py` |

## nav_bench

Run in `nav_bench/` with ROS sourced unless the table says otherwise.

| Script | What it does | Usage |
|---|---|---|
| `bench.py` | Runs lists of tests (Gazebo + Nav2 on the laptop, or Nav2 on the Pi), collects and judges results; resumable | `bench.py p ID ... [--seeds 21,22,23] [--courses forward,box] [--jobs 2]`, `bench.py ledger` |
| `stack.py` | Robot side of a run: Cartographer or AMCL plus Nav2 for one experiment, measures their cost | `stack.py ID RUN [--bag DIR] [--wall-clock] [--lua FILE]` (called by `bench.py`) |
| `drive.py` | World side of a run: simulates the arena, sends goals, scores against the true pose | `drive.py RUN [--seed N] [--course forward|reverse|box|boxes] [--fake]`, `drive.py test` |
| `stack.launch.py` | Cartographer and the Nav2 servers named in `configs/ID.json` (lets a server be left out) | used by `stack.py` |
| `configs.py` | Builds `configs/ID.yaml` and `ID.json` from `experiments.json` | `configs.py [ID ...]` |
| `fake_world.py` | Stand-in for Gazebo (perfect motion) to test the tools only, never to judge a setting | see the script |
| `locks.py` | Removes Fast DDS shared-memory ports left by killed nodes | `python3 locks.py` |
| `trees/*.xml` | Behavior trees compared in the experiments | read by `configs.py` |

### nav_bench/amcl

| Script | What it does | Usage |
|---|---|---|
| `replay.py` | Replays recorded drives for many AMCL settings at once, compares Nav2's pose with the true one | `replay.py SETTINGS.json OUT.jsonl RUN ...` (domains 92–95) |
| `real.py` | The real robot's recording for several AMCL settings (true pose unknown: best scan fit stands in) | `real.py OUT.jsonl` |
| `judge.py` | Every setting against the base ones, paired by drive | `judge.py FILE.jsonl [BASE ...]` |
| `run.sh` | Runs `amcl/STAGE.json` on runs, split over two domains | `run.sh STAGE RUN ...` |
| `stage1.json`, `stage2.json`, `runs.json` | Settings and drives of the two stages | |

### nav_bench/startup (gave the 5 s lifecycle-manager delay)

| Script | What it does | Usage |
|---|---|---|
| `startup.py` | Starts Nav2 N times and notes whether it became active | `startup.py ID DELAY BUFFER N DOMAIN CORES OUT` |
| `run.sh` | 5 conditions in turn on 4 lanes, 96 starts each (about 25 min) | `run.sh OUT [SLOTS]` |
| `lane.sh` | One lane inside a private network namespace | `lane.sh RANGE ID DELAY N DOMAIN CORES OUT` |
| `pi.sh` | The same on the Pi (LOCALHOST only) | `pi.sh OUT ROUNDS` |
| `judge.py` | Hangs per condition and the Fisher test against the first | `judge.py OUT` |

### nav_bench/retry, final

| Script | What it does | Usage |
|---|---|---|
| `retry/slow.py` | A service that answers after 0.2 s (10× the tree's wait), to test retries | `python3 retry/slow.py` |
| `final/report.py` | Tables and figures of the Nav2 report straight from result files | `python3 final/report.py [BASE FINAL]` |
| `final/blocked.py` | Whether a wrong AMCL heading closes the way to the next goal (a calculation) | `python3 final/blocked.py > final/blocked.txt` |
| `final/hang_test.py` | Many goals at the robot's own place with the fake world; counts goals that hang | `hang_test.py stack|drive ID RUN N` |
| `final/share.py` | Puts the report and the real-robot guide into PDFs | `python3 final/share.py` |

### nav_bench/corner (robot stuck in narrow bays, RPP era)

| Script | What it does | Usage |
|---|---|---|
| `lab.py` | The real robot's Nav2 with a stand-in robot on `arena_real_1`, no Gazebo | `lab.py TEST VARIANT DOMAIN [SEED]`, TEST: route, route36, slit, slitbox, wallside, bays, newgoal, retry, replay |
| `watch.py` | **Listens to the real robot** (domain 70) and saves what it saw at every collision stop or goal | `python3 watch.py` |
| `rpp.py`, `corner.py`, `corner2.py` | Offline NavFn + RPP + collision check: can the robot turn round and leave a bay? | `python3 <script>.py` |
| `ghost.py` | On recorded near maps: which marks refuse a turn, and without those behind the arm | `python3 ghost.py` |
| `filter_test.py` | Self-check of the rear scan filter as `nav2.launch.py` starts it | `python3 filter_test.py` |
| `see.py` | Draws recorded stops (map, near map, scan, plan, body) | `python3 see.py out.png stops/*.npz` |
| `stops.py` | Every goal of 2026-12-24 from the copied logs: what stopped it | `python3 stops.py` |
| `why.py` | Recorded moment vs what each setting changes | `python3 why.py` |
| `table.py`, `logs.py`, `grab.py`, `ask_map.py` | Small helpers: summary of `out/`, log reading, map for asking which places | |
| `fix/` | Tree and settings of the fix that was tested | |

### nav_bench/real (real robot, before tb3_nav2)

| Script | What it does | Usage |
|---|---|---|
| `lap.py` | **Moves the robot**: drives a lap of goals or a recorded route, writes CSV | `lap.py --check`, `lap.py --laps 3`, `lap.py --route my_route.yaml`, `lap.py --place X Y YAW` |
| `route.py` | Saves points clicked in RViz as a test route; different domain, robot does not move | `route.py [map.yaml] [route.yaml]` |
| `build.py` | Puts the tested settings of `configs/ID` into this folder for the Pi | `build.py ID` |
| `nav2.launch.py`, `nav2.yaml`, `tree.xml` | The real robot's Nav2 at that time | |
| `my_route_36.yaml` | The six-waypoint route of 2026-12-24 (`SIX` in `mppi/lab.py`) | |
| `locks.py` | Same as `nav_bench/locks.py` | |

### nav_bench/mppi (tuning of the present tb3_nav2)

| Script | What it does | Usage |
|---|---|---|
| `lab.py` | Drives `tb3_nav2` (launch file and tree unchanged, only `nav2.yaml` changed) in Gazebo and scores the true pose; `--pi` runs Nav2 on the Pi; `--film` records a camera | `lab.py VARIANT SEED --domain D [--cores 4,5] [--course loop|wall|six_r|nook_s|home|...] [--pi] [--film]` |
| `variants.json`, `base.yaml`, `tree_*.xml` | Every variant tried (`W3` is the final one), the starting `nav2.yaml`, trees compared | read by `lab.py` |
| `run.py` | Many `lab.py` drives side by side, two cores and a domain per lane; resumable | `run.py V1,V2 SEEDS [--course loop,wall] [--lanes 8]` |
| `pi.py` | On the Pi, called by `lab.py --pi`: starts Nav2, prints CPU per node every second | (called by `lab.py`) |
| `show.py`, `table.py`, `scenes.py` | One line per drive / per variant and course / per scene | `show.py [--pi] [--legs] PATTERN`, `table.py`, `scenes.py VARIANT ...` |
| `cmp.py`, `cmp_cpu.py`, `cmp_fig.py`, `cmp_smooth.py` | Variant against variant: arrival, Pi CPU, turning near the goal, path smoother | `cmp.py [--seeds 11,12,13] V1 V2`, `cmp_cpu.py COURSE SEEDS V1 V2`, ... |
| `stuck.py`, `est.py`, `est2.py`, `peek.sh` | Look into one leg: pose vs goal, AMCL vs truth, running drives | `stuck.py DRIVE LEG` |
| `apply.py`, `final.py` | Write a variant into a copy of `nav2.yaml` by text (comments kept), checked against what was tested | `apply.py VARIANT OUT.yaml` |
| `chain.sh` | Runs the final comparison (W3, W3 + near-goal tree, base) | `bash chain.sh` |
| `film.py` | Videos from `--film` drives: goals, true track, latest global path, clock; two side by side | `film.py make OUT.mp4 SPEED 'TITLE=STEM' ['TITLE=STEM']` |
| `figs.py`, `tables.py`, `report.py` | Report pictures and tables, and the PDF from `REPORT.template.md` | `figs.py tracks FILE.png COURSE 'TITLE=V'`, `tables.py FINAL`, `report.py` |
| `smooth.launch.py` | Nav2 with a path smoother, for `cmp_smooth.py` | |
| `nav2_rec.py` | **On the Pi beside bringup and Nav2**: records a bag and the CPU of every process until Ctrl+C; only listens | `python3 nav2_rec.py [NAME]` → `~/nav2_rec/DATE_NAME/` |
| `real.py` | Numbers of a real drive from `nav2_rec.py`: legs, stops, turning, gaps from the LiDAR, rates, warnings | `real.py FOLDER` → table + `FOLDER/result.png` |
| `real_film.py` | Top-down video of a real drive (the GIFs in the top README) | `real_film.py FOLDER OUT_STEM SPEED TITLE` |
| `pi.env.example` | Pi address for `--pi` | copy to `pi.env`, `source pi.env` |

## src/lessons

`19-open-rmf/arena_map.py` (arena geometry, wall boxes) and
`20-task-allocation/arena/arena_1216_final.*`, `graph.yaml` (the Gazebo arena map and
its route graph) come from an earlier project in `~/workspaces/waffle_mpx`; the scripts
import them under these paths.
