# Repo structure

How the F1Tenth folder maps onto git and GitHub. **Keep this diagram current.** The
`.githooks/check_repo_structure.sh` hook runs on every commit and push. It blocks the commit or push
when a tracked folder (depth 1-2) or a submodule (path, fork, branch) isn't named in this file.
Turn the hook on once per clone: `git config core.hooksPath .githooks`. Claude Code also gets a
reminder from `.claude/settings.json`: before it commits or pushes, and after it pulls, checks out,
switches, merges, rebases or changes submodules.

```
LOCAL  ~/…/SigRobotics/F1Tenth                          GITHUB (Udog-ILLINOIS)                     UPSTREAM (forked from)
═══════════════════════════════                         ══════════════════════                     ══════════════════════
F1Tenth/  ─────────────────────────── git repo ───────► f1tenth_workspace  (main)                  (standalone, not a fork)
│
├── README.md  .gitignore  .gitmodules        ┐
├── .githooks/   (git: structure check)       │
├── .claude/hooks/ + settings.json (Claude)   │
├── sim.sh  autodrive.sh  forzaeth.sh         │
├── getup.sh go.sh race_cars.sh map.sh (up/race/2-car race/map)  │
├── docker/                                   │  your files, committed
├── docs/*.md                                 │  directly in f1tenth
├── racelines/{autodrive_roboracer,iros2026}  │
├── data/{raceline_comparison,archive}        ┘
│     data/porto_overtake_reference_20261107, data/autodrive_roboracer_min_time_x0.5_20261023_005434  committed
├── docs/F1Tenth_Papers/                      ✗ local only
├── data/head_to_head/                        ✗ local only (644 MB two-car race logs, too big for git)
│
├── autodrive/
│   ├── simulator_multitrack/                 ✗ local only ◄── ./autodrive.sh fetch ── AutoDRIVE  release f1tenth_multitrack_v3 (f3b447a)
│   │                                         (the build is track_builder 91b65ed on f1tenth_multitrack: + Mapping map placement kept through resets, floor only on the track, gamepad in Manual, MultiCar (--cars N); pushed to the fork, not released)
│   ├── track_builder/  ═══ submodule ═══════════════════► AutoDRIVE  (f1tenth_multitrack) ┐
│   └── devkit/         ═══ submodule (shallow) ═════════► AutoDRIVE  (AutoDRIVE-Devkit)   ┴───► Tinker-Twins/AutoDRIVE
│   ├── driver_env.sh driver_compose.yml      your files: per-driver containers (multi-car)
│   ├── map_feed.py map_view_node.py          your files: map to the sim's Mapping tab
│   ├── ghost_replay.py multicar_test.py      your files: multi-car replay and test
│   └── truth_recorder.py truth_analysis.py   your files: pose estimate vs sim ground truth
│
├── planners/
│   ├── sigrobotics/    ═══ submodule ═══════════════════► roboracer  (main)  club stack, PRs ─► SIGRobotics-UIUC/roboracer
│   │   ├── ws/src/{autodrive_bridge,perception,planning,control}, ws/scripts/   (full sim stack)
│   │   └── fork main 291cfee = SIGRobotics main 1ac7388 (PRs #16, #17 MCL via #18) + MCL global
│   │       search / re-anchoring, review fixes, hybrid raceline-first search, MCL re-anchor agreement/burst
│   │       hold, build_raceline mintime fix + fallback + provenance, MCL expected start pose, MCL fit-gated
│   │       re-anchor/relocate + per-message odometry jumps 745fad5, full-stack review fixes a21e998,
│   │       merge of pp_adaptive_lookahead c812cec, adaptive lookahead on by default fc79b0d,
│   │       test_pure_pursuit off-case fix d8a48d1, map_view removed 291cfee (sim tooling, to move to the
│   │       AutoDRIVE side; the app's Mapping tab gets no data until then). SIGRobotics #19 merged 2026-10-29;
│   │       as of 2026-11-11 fork main is 1 ahead (6f33b94, not PR'd) and 37 behind SIGRobotics main e6372b1 (through #27)
│   │       (#20 steering feedback units, #21 ETH MAP controller, #22 localization debug logger, #23 SLAM Toolbox)
│   │       fork main 6f33b94 = overtaking segments (plan_segment, segment_planner_node segments:=true) + pass line
│   │       (pass_line:=true default); needs an image rebuild (TUM open-segment patch). Checkout on fork main 6f33b94;
│   │       Docker image rebuilt 2026-10-28 (TUM one-row safe_traj)
│   │       local (not pushed): integrate_all aa4fc95 = fork main + SIGRobotics main aa921ed + open PR #24 (lap logger);
│   │       pr24 aabd4bb (checkout of SIGRobotics PR #24)
│   │       fork review branches (2026-11-04/05, reviews of #21-#23): review/{integration, upstream-fixes,
│   │       pr21-map-controller, perception-pr22-pr23, perception-localization, upstream-fixes-pr21-pr22},
│   │       claude/roboracer-prs-review-dyhnyq
│   │       fork branches: main; overtaking_mintime_segment 4f7c1ca = main 59975d9 + offline overtaking
│   │       segments (superseded by fork main 6f33b94; plan_segment, TUM open-segment patch),
│   │       teleop hold keys; not PR'd. test_pr15_gap_follow, classical_overtaking deleted 2026-10-27;
│   │       mcl_merge (local) and pp_adaptive_lookahead (merged into main) deleted 2026-10-29
│   │       stash@{0}: overtaking idea, now committed as overtaking_mintime_segment 4f7c1ca (kept as backup)
│   │       agent team (2026-12-03, local only, not pushed): worktrees in ../F1Tenth_worktrees/ (outside this repo):
│   │         roboracer_refiner (refiner/main: planner/controller/localizer blocks), roboracer_design (design/main:
│   │         PR #30 + Neev Makin's spliner/tracker/predictive-spliner planning commits + guards), roboracer_review
│   │         (detached, PR checkouts), roboracer_test (tester: pr31/pr32 = SIGRobotics PR heads), roboracer_designtest
│   │         and roboracer_refinertest (detached, tester builds). wip/snapshot_20261203 = 6f33b94 + the then-uncommitted
│   │         checkout changes (base of refiner/main and design/main). Coordination: F1Tenth/.agents/ (git-excluded)
│   │       stash@{1}: older WIP (segments, teleop, docs)
│   │       2026-12-05: fork main e193f05 = 6f33b94 + club PRs #28-#33 with review fixes (SIGRobotics #34 merged it;
│   │         #29/#31 closed as superseded). Submodule pointer -> e193f05. Local main ref and checkout still on
│   │         6f33b94 + uncommitted changes (same tree as wip/snapshot_20261203).
│   │       2026-12-06: pushed to the fork as backup branches (not PR'd): design/main f8a257b (FSDP planner,
│   │         planner:=fsdp, spliner fixes), refiner/main de9e4b9 (planner registry), refiner/control_fixes 6d8cefb,
│   │         refiner/review_fixes 7697820. Not yet folded onto fork main.
│   │       fork branch car_baseline d5c73be (e193f05 + car preset, Ctrl-C stop burst, car pre-flight docs) ─► PR
│   │         SIGRobotics #35 (2026-12-06; own branch at the user's request). design/tape_track (local): virtual walls.
│   └── forzaeth/
│       ├── autodrive_forzaeth/               your files, committed
│       ├── race_stack/ ═══ submodule ═══════════════════► ForzaETH  (ros2-humble)  +2 fixes ──► ForzaETH/race_stack
│       └── build_cache/                      ✗ local only
│
├── gym_ros_workspace/
│   ├── f1tenth_gym_ros/ ══ submodule ═══════════════════► f1tenth_gym_ros  (dev-humble)  +edits ► f1tenth/f1tenth_gym_ros
│   └── labs/lab1…lab8                        ✗ local only (each still its own clone of f1tenth/f1tenth_labN_template)
│
└── raceline_optimization/
    ├── README.md  setup.md  autodrive_lines/  f1nn_vs_tum/  archive/   your files, committed (.venv ✗)
    ├── tum_optimizer/  ═══ submodule ═══════════════════► global_racetrajectory_optimization (master) ► TUMFTM/…
    ├── f1nn_init_shehadeh2026/ ═ submodule ═════════════► f1-data-init-optimization  (main) ──► samir-shehadeh/…
    └── track_data/
        ├── full_scale_tracks/    ═ submodule ═══════════► racetrack-database   (master) ──────► TUMFTM/racetrack-database
        ├── f1tenth_scale_tracks/ ═ submodule ═══════════► f1tenth_racetracks   (main) ────────► f1tenth/f1tenth_racetracks
        └── occupancy_maps/       ═ submodule ═══════════► f1tenth_maps         (master) ──────► CPS-TUWien/f1tenth_maps

Legend:  ═══ submodule = f1tenth_workspace stores only a commit pointer to that fork's branch
         ✗ local only  = gitignored (also every venv/.venv, __pycache__, .DS_Store, .vscode/)
```

## How changes flow

`planners/sigrobotics` is the club stack. Only stack work goes there: commit to `main` in
`Udog-ILLINOIS/roboracer`, push, then open a PR to `SIGRobotics-UIUC/roboracer`
(`gh pr create -R SIGRobotics-UIUC/roboracer --head Udog-ILLINOIS:main`).
Work is on the fork's `main`; the workspace pointer records its latest commit. After a PR is merged, fast-forward the fork to
`upstream/main` (`git fetch upstream && git merge upstream/main && git push`) so the next PR shows only new commits.
Everything else (sims, ForzaETH, raceline tools, data) lives in `f1tenth_workspace`.

```
 edit inside a submodule ──► git commit + git push        (goes to the fork, e.g. Udog-ILLINOIS/ForzaETH)
                         └─► cd F1Tenth && git add <path> && git commit && git push   (moves f1tenth_workspace's pointer)

 fork changed on GitHub  ──► git submodule update --remote <path>  ──► commit + push in F1Tenth

 new upstream changes    ──► cd <submodule> && git fetch upstream && git merge upstream/<branch> && git push
```
