# comma4tweaks

**Custom comma four builds for a 10th-generation Honda Accord Hybrid** — Bosch-A radar harness, openpilot longitudinal, on top of the Biscuit-Labs fork of StarPilot.

This repository is the public backup of one owner's custom openpilot branches. It is written so that **both a person and an LLM** can read it and build their own comma 4 custom build from these branches.

---

## TL;DR — how this changes openpilot

A custom comma 4 build for a **2018–22 Honda Accord Hybrid** (classic Bosch-A radar harness, openpilot longitudinal), on top of Biscuit-Labs' StarPilot-based openpilot. Newest branch: **`accord-downhill-taps`** (the main line is `next-20261228`). Compared with upstream openpilot, the owner's branches change it like this:

**Driving — gas, brakes and following (Accord Hybrid on the Bosch-A harness)**

- **Drive with Load** — holds a steady, efficient gas in a speed band and glides at zero torque instead of hunting the set speed; learns the hybrid's lockup load; off until the flag file `/data/honda_drive_with_load` exists.
- **Steady throttle behind a radar lead** — one slow gas instead of pulsing between coast and push; a slowing lead cuts the gas; no push after a hold releases.
- **Calmer following** — chosen gaps 0.9 / 1.2 / 1.5 s at highway speed; coast first for a far, slower car; the chosen gap wins over the model's mild request.
- **Coast instead of a light brake** — a brake request the brakes can't give softly becomes a zero-torque coast; one short brake dip during a lane change on an empty road.
- **Downhill brake taps become a coast; shallow brakes ramp in** (the newest commit) — a brake request needs a real decel plan; −0.40 to −1.05 m/s² ramps in like the regen paddle.
- **Stop safety** — stops about 5 m behind a stopped lead; an 8 s standstill auto-resume window; creep braking so the hybrid doesn't crawl into the car ahead; queue move-up keeps the stop line; a stop latch.
- **Hard-braking lead fixes** — uses the nearer of the model's and the radar's forecast; plans from the real speed while braking; brake-onset relief fades behind an urgent lead; an emergency brake builds at 10 m/s³ at most when there is time to spare.
- **Traffic personality** — a fourth distance-button personality: shorter low-speed gap, gap filling, quicker gas.
- **Set speed matches the dash** — the Accord's wheel speed reads ~2.5 % high, so the selected speed is scaled (tuned to the owner's tires).
- **Cruise dead zone** — the planner asks for nothing inside the speed band (in both the StarPilot and upstream planners).

**Display and alerts**

- **Acceleration bar** (green up, red down, cyan for zero-torque glide), **confidence as a 0–100 number**, unitless distances and brighter camera video — on the comma screen and the Android Auto screen.
- **Stoplight timer**, **gap meter**, **"why the car is slowing" notes**, lead/stop numbers above the lead line.
- **Head-up display** shows openpilot's status, seconds behind the lead, instantaneous mpg, engine rpm and a lockup sign instead of the route (fitted to 13 characters).
- **Driver monitoring alerts 3× slower**, with an attentiveness score.
- **Turn card and route line held through short GPS gaps**; standstill flicker fixes; the C4 settings screen stays open while parked.

**StarPort (Android Auto projection)**

- **Honda Accord head-unit fixes** — phone-style setup, focus re-requests, soft USB replug, phone Class of Device, "Waiting for the car to show Android Auto" status, transport at nice 10.
- **Car-screen menu** for destination entry and settings; radar dots on the projected map; navigation field and GPS-gap fixes.

**Tooling**

- Parked HUD symbol test, hybrid CAN analysis tools, intersection log, hill-preview daemon (grade ahead from a ground map), declutch learning.

Everything is gated to the car: a non-Accord Bosch-A Honda gets only a small subset of the fixes, and other cars behave like upstream. The changes are pure Python plus tests — nothing in safety or firmware — and many features are marked *simulated only*; the newest branch has not been driven yet.

---

## Read this first

- **What this is.** Eighteen branches of custom work on top of [`Biscuit-Labs/openpilot`](https://github.com/Biscuit-Labs/openpilot) (branch `Honda-ATM-Testing`). Almost all of it is tuning for one car: a 2018–22 Honda Accord Hybrid on the classic Bosch-A radar harness with openpilot longitudinal control. Most of the tuning is gated in code to that car; a smaller set applies to any verified Bosch-A Honda with radar and openpilot longitudinal (see [Car gate](#car-gate--who-each-feature-applies-to)). Everything else — other brands, Bosch radarless, CAN-FD, Nidec — behaves like the upstream branch.
- **What this is not.** Not a supported release, not affiliated with comma.ai, StarPilot or Biscuit-Labs. Driving features here were tuned on one car with one driver's preferences. Many commits say *simulated only* or *not road tested*, and the newest branch has not been driven yet. You are the driver: openpilot is a Level 2 driver-assistance system, and you are responsible for the car at all times.
- **No safety or firmware changes.** The owner's commits are pure Python plus tests and test data, the Param keys in `openpilot/common/params_keys.h`, and the adapted-file pin in `openpilot/starpilot/longitudinal/upstream/provenance.json`. Nothing under `opendbc_repo/opendbc/safety/` or `panda/` was touched.
- **Where the code is.** The default branch `main` holds only `LICENSE` and this README (GitHub's placeholder when the repo was created). **The code lives in the branches** listed below — start with `accord-downhill-taps` (the newest tip) or `next-20261228` (the same tree one commit earlier).
- **Commit IDs differ from upstream and from the original working copy.** Before publishing, the owner's commit e-mails — and the `Claude <noreply@anthropic.com>` author used on some upstream commits — were rewritten to `terry@localhost` for privacy. Every commit that is, or descends from, such a commit therefore has a different hash here: that is almost every commit after 2026-10-28, including the upstream `Honda-ATM-Testing` commits. Only the first 99 commits (2026-10-17 → 10-28, by JamesL787) keep their upstream hashes. **Identify commits by branch, date, subject and path — never by a SHA copied from somewhere else.**

### Who this README is for

| You are… | Start at |
| --- | --- |
| A person who wants the owner's driving feel on a comma 4 | [The two active branches](#the-two-active-branches), then [Build your own](#build-your-own) |
| A person who wants one feature (a widget, the HUD, the stoplight timer, a StarPort fix) | [The checkpoints and side branches](#the-checkpoints-and-side-branches) for the feature's history, then cherry-pick from the active branch |
| An LLM asked to implement, port or review a change | [For an LLM](#for-an-llm-working-in-this-repository) — rules, gates, file map, traps |

---

## Fork lineage — where these branches come from

```
commaai/openpilot                       upstream openpilot (0.11.x)
        └── StarPilot                   StarPilotHQ/StarPilot — "StarPilot 7.0 / Domathon" development
                └── Biscuit-Labs/openpilot   Honda-focused fork: Honda-ATM-Testing, XCP radar, Night Star EPS
                        └── spotmaxdog/comma4tweaks   THIS REPO — the owner's branches
```

### 1. commaai/openpilot

The upstream openpilot by comma.ai. `upstream-sync.json` records the upstream baseline commit (`ad4c9cdf1857034bb06c12e4b0cfba093e6ae3d6`) and the pinned revision and tree hash of each vendored dependency folder (`opendbc_repo`, `panda`, `msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `tinygrad_repo`, `mapd_repo`, and the `jetlink_repo` extension). `RELEASES.md` keeps the full upstream release history (0.1, 2016 → 0.11.3, still dated 2026-XX-XX) below a StarPilot 7.0 header.

### 2. StarPilot (StarPilotHQ/StarPilot)

A community fork family for comma 3 / 3X / 4. `RELEASES.md` describes it as StarPilot 7.0 "Domathon" development with the openpilot 0.11.x rebase still in progress; the StarPilot section of `README.md` says "This branch is where you can try StarPilot 7.0." What it adds:

- **StarPort** — projects the comma's driving display onto a car's Android Auto head unit, with navigation, music controls and model status.
- **Galaxy** — browser/phone companion (port 8082) for settings, updates, diagnostics, layouts, dashcam footage.
- **Soloist** — headless Spotify Connect player and phone Bluetooth audio passthrough.
- **Navigation** — Mapbox / Google route engine, map and traffic tiles, speed-limit road data, turn guidance.
- **Driving features** — Lane Centering 2.0, Enhanced Stops (stop signs and traffic lights), custom controllers (Firestar Lateral Method, StarPilot longitudinal planner), custom models, Always On Lateral, Speed Limit Controller, Curve Speed Controller, driving profiles and Traffic Mode.
- **JetLink** external inference and various vehicle ports (credited in `CREDITS.md`).

### 3. Biscuit-Labs/openpilot

A Honda-focused fork of StarPilot. Its git history starts at a **snapshot commit** (2026-10-17, "StarPilot 7.0 snapshot: SecretGoodStarPilot @ 89430a70da") rather than descending from StarPilot's history — see `docs/night_star_port/README.md` (the snapshot avoids ~5 GB of model files). On top of that it adds:

- The **Night Star** Honda EPS torque-mod lateral stack and the **Honda-ATM** line of work (Accord/Accord hybrid, Civic, Insight, CR-V tuning; angle mode; gas learners).
- **Honda Bosch-A XCP radar pipeline** — a read-only XCP carve-out in the panda plus `xcpd`, `XcpRadarLogger`, `XcpRadarAssist` and an Accord-tuned lead policy; one-tap **Galaxy → Vehicle Settings → Set up XCP automatically** (parked only, writes UDS DID `0xFD07` once, keeps a factory backup) and **Lock XCP (back to stock)**. The upstream branch's `README.md` is the manual for this.
- A sibling release line `Honda-PTM-Stable ← Honda-PTM-Stage ← Honda-PTM-Testing` documented in `docs/BRANCH_WORKFLOW.md` (not an ancestor of `Honda-ATM-Testing`; ignore it unless you work on EPS torque modding).
- **`Honda-ATM-Testing`** is its current Honda integration branch — the base of everything in this repository. Fresh install of upstream: on the comma choose **Custom Software** and enter `installer.comma.ai/Biscuit-Labs/Honda-ATM-Testing`.

### 4. spotmaxdog/comma4tweaks — this repository

The owner's branches sit on top of `Biscuit-Labs/openpilot` `Honda-ATM-Testing`. The owner merges the upstream tip into a working branch with ordinary merge commits (e.g. "Merge upstream Honda-ATM-Testing … into the Accord work"), then adds about 115 owner-authored commits dated 2026-12-12 → 2026-12-28 (107 on the main line plus 8 on the `braking-steady-hold` side line; shown here as author `terry`, `Ubuntu` or `Claude`, all with e-mail `terry@localhost`). Upstream work by `EdwardApollo`, `trung791997`, `JamesL787`, `Peter Nguyen`, `RiskyBiscuit-arc` — and by `Claude` (e.g. the upstream "Honda XCP Anchor-Only" commits of 2026-12-21, which also show as `Claude <terry@localhost>` here) — that appears inside these branches through merges is **upstream Biscuit-Labs code the owner pulled in**, not the owner's work.

---

## Branch map

All 18 branches and the tag, newest and most useful first. "Build from it?" is the short answer; the sections after this table give the detail.

| Branch | Tip date | Status | Base | What it is | Build from it? |
| --- | --- | --- | --- | --- | --- |
| **`accord-downhill-taps`** | 2026-12-28 | **active — newest tip** | `next-20261228` + 1 commit | The whole Accord work plus the downhill brake-tap / paddle-ramp fix. Laptop only, not yet driven. | **Yes — recommended.** |
| **`next-20261228`** | 2026-12-28 | **active** | upstream `Honda-ATM-Testing` + merges up to 2026-12-27 | The main Accord line: Drive with Load, lead hold, stop safety, Traffic personality, UI widgets, HUD, StarPort fixes. | Yes (same as above minus the last fix). |
| `next-20261227-noclose` | 2026-12-27 | checkpoint | `next-20261227` − close-up | Accord work + Traffic + FarCoast, without the Dec 28 changes. | Only if you want the pre-Dec-28 state. |
| `next-20261227` | 2026-12-27 | superseded | `nav-hold-20261227` | First Traffic personality + FarCoast + a dropped "close up to the gap" experiment. | No — use `noclose` or newer. |
| `nav-hold-20261227` | 2026-12-27 | checkpoint | `hud-mpg-20261227` | Turn card / route line held through GPS gaps; HUD fitted to 13 characters. | No — historical. |
| `hud-mpg-20261227` | 2026-12-27 | checkpoint | `merge-testing-3b1bb549` | First HUD mpg readout from the car's fuel counter; parked HUD symbol test. | No — historical. |
| `merge-testing-3b1bb549` | 2026-12-27 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-24 (PR #419) + Accord work + braking merge | First big checkpoint of the main line: everything up to 2026-12-27 midday. | No — reference patch set. |
| `braking-review-fixes` | 2026-12-24 | WIP, abandoned | `braking-steady-hold` + 4 | Two fixes that were kept (and are on the main line) and two unfinished "wip finding" experiments that were not. | No. |
| `braking-steady-hold` | 2026-12-24 | merged | `merge-testing-d9e36de0` + 8 | Braking and lead-follow fixes; steady throttle behind a lead; load cap behind a lead. | No — already in the active branches. |
| `merge-testing-d9e36de0` | 2026-12-22 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-21 (PR #393) + work to 12-22 | The "before" picture: Drive with Load, stop safety, StarPort fixes, UI widgets in first working form. | No — reference. |
| `merge-upstream-225165aa` | 2026-12-20 | checkpoint | upstream `Honda-ATM-Angle-v3only-xcp-radar` 2026-12-18 (PR #365) | The same feature set re-merged onto the 2026-12-18 upstream XCP-radar branch. | No — historical. |
| `aa-onroad-port` | 2026-12-16 | checkpoint | `stoplight-timer` | Accel bar + confidence number on the large (Android Auto) profile; radar dots on the projection. | No — historical. |
| `stoplight-timer` | 2026-12-16 | checkpoint | `onroad-accel-bar` | Stoplight count-up timer refinements. | No — historical. |
| `onroad-accel-bar` | 2026-12-15 | checkpoint | `starport-aa-fixes` | Compact-screen accel bar, confidence number, unitless distances, brighter video; Bluetooth phone-class fix. | No — historical. |
| `starport-aa-fixes` | 2026-12-15 | checkpoint | `dwl-integrate` | First StarPort Honda head-unit ("tva") fixes; waiting-for-focus status; soft USB replug. | No — historical. |
| `dwl-integrate` | 2026-12-14 | checkpoint | `drive-with-load` + upstream merge | Drive with Load + stop safety + 8 s resume window merged with upstream 2026-12-14; DWL renamed to its own namespace. | No — historical. |
| `drive-with-load` | 2026-12-14 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-11 (PR #240) | The original Drive with Load branch, stop-safety P1/P2, 8 s resume window, CAN analysis tools. | No — historical. |
| `Honda-ATM-Angle-v3only-xcp-radar` | 2026-12-11 | frozen upstream snapshot | upstream branch of the same name | A local copy of an older upstream branch; **zero owner commits**. Upstream retired this line into `Honda-ATM-Testing`. | **No** — ignore. |
| tag `dom-a4e552c7a3-sync` | — | sync marker | — | "Dom a4e552c7a3 synced into Honda-PTM-Testing via #28". | No. |

The owner's branches are **one mostly linear chain** (each branch below is an ancestor of the next unless noted):

```
drive-with-load (12-14)
  → dwl-integrate (12-14)
  → starport-aa-fixes (12-15) → onroad-accel-bar (12-15) → stoplight-timer (12-16) → aa-onroad-port (12-16)
  → merge-upstream-225165aa (12-20)        [merges upstream Honda-ATM-Angle-v3only-xcp-radar, 2026-12-18]
  → merge-testing-d9e36de0 (12-22)         [merges upstream Honda-ATM-Testing, 2026-12-21]
       └── braking-steady-hold (12-24) → braking-review-fixes (12-24, 2 of 4 commits kept)   [side line, merged into the main line 12-24]
  → merge-testing-3b1bb549 (12-27)         [first checkpoint of the combined line]
  → hud-mpg-20261227 (12-27) → nav-hold-20261227 (12-27) → next-20261227 (12-27) → next-20261227-noclose (12-27)
  → next-20261228 (12-28)                  [merges upstream Honda-ATM-Testing, 2026-12-27]
  → accord-downhill-taps (12-28)           ← owner's tip
```

`Honda-ATM-Angle-v3only-xcp-radar` is an ancestor of the early branches but is upstream-only and frozen.

---

## The two active branches

These are the branches to build from. `accord-downhill-taps` is `next-20261228` plus one commit; everything described under `next-20261228` applies to both unless noted.

### `accord-downhill-taps` — the owner's newest tip (recommended)

**One line:** `next-20261228` plus one self-contained commit: *"Accord: downhill brake taps are a coast, and shallow brake requests ramp in like the regen paddle"* (2026-12-28). **Laptop only — not installed or driven on the car yet.**

It fixes two things measured on the car on 2026-12-28:

1. **Downhill brake taps become a coast.** With a brake request the car only regens at a fixed coast floor (~0.44 m/s² of its own decel) — the same as the gas sentinel already gives — but the brake bit, brake lights, 1.5 s minimum hold and release gas ramp all came with it. Plans of −0.008 to +0.03 m/s² pushed under the force threshold by the downhill hill term alone were latching the brake request for nothing. Now the brake edge starts only when the planner's accel asks for at least **0.02 m/s²** of decel (`BOSCH_A_BRAKE_PLAN_MIN` in `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py`, `BoschABrakeEdge(plan_min=…)`). Once on, the hold/release/stopping rules are unchanged. Only the Accord gets `plan_min = 0.02`; other Bosch-A cars keep the old `accel <= 0.0` rule.
2. **Shallow brake requests ramp in like the regen paddle.** Measured paddle decel is a staircase (0.42–0.45 → 0.59 → 0.82 → 0.95 m/s²), and the owner reads decel built that way as smooth. New `ShallowBrakeRamp` (same file): for a new brake onset with a request strictly between `BOSCH_A_PADDLE_DEEPEST` −1.05 and `BOSCH_A_PADDLE_SHALLOWEST` −0.40 m/s², above `BOSCH_A_PADDLE_MIN_V` 3 m/s, not stopping / not a hard lead / not already braking, the commanded accel starts at `BOSCH_A_PADDLE_FLOOR` −0.45 and ramps at `BOSCH_A_PADDLE_RATE` 0.6 m/s²/s toward the request. An easing request is followed at once; stopping, hard-lead, low-speed or deeper-than-−1.05 requests pass through in full; the ramp resets. It only shapes `ACCEL_COMMAND` on the Accord (`self.paddle_ramp`, hooked in `BoschLongitudinal.update()` after `_update_lead_soft_start`).

**Files:** `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py` and tests `test_bosch_longitudinal.py`, `test_bosch_coast.py`, `test_bosch_joint_hold.py` (new tests: the edge needs a plan that asks for decel; a zero plan downhill tap is no brake request on the Accord only; the paddle roll-off ramps smoothly from the floor; easing/urgent requests are followed/sent at once; a shallow request through the real controller). No new Params keys. Commit reports: Honda tests 4087 passed; full suite 23,019 passed with one known pre-existing failure (`test_control_cycle_timing`) and 17 `projection_menu` errors caused by a long AF_UNIX results path (that file passes with a short path).

**How to use:** take this branch as the base for an Accord Hybrid build. If you are already on `next-20261228`, cherry-pick this single commit (or copy the diff in `bosch_longitudinal.py` and the three test files). On a non-Accord Bosch-A Honda it is inert.

---

### `next-20261228` — the main Accord line

**What it is.** The owner's daily-driver Accord Hybrid line as of 2026-12-28 morning. It sits on upstream Biscuit-Labs `Honda-ATM-Testing` (base tip 2026-12-24) and merges the upstream branch several times, ending with upstream's 2026-12-27 tip (PR #405, merged 2026-12-28) which brings EdwardApollo's Accord angle mode / Quicker Unwind / XCP radar lead gate / card control settings / AOL late-source hold / Galaxy drives and Peter Nguyen's XCP fixes. On top are about 115 owner-authored commits (2026-12-12 → 2026-12-28; 107 on the main line plus 8 from the braking side line).

**Who it is for.** Anyone who wants the owner's driving feel on a 10th-gen Accord Hybrid (Bosch-A harness, openpilot longitudinal). Anyone who wants a single feature can copy the files named under it — nearly everything is gated to that car, so the rest of the tree behaves like upstream.

#### Car gate — who each feature applies to

- `bosch_a_harness(cp)` (`opendbc_repo/opendbc/car/honda/bosch_longitudinal.py`): car in `VERIFIED_BOSCH_A_CARS`, radar available, not `HondaFlags.BOSCH_RADARLESS`, not `HondaFlags.BOSCH_CANFD`.
- `accord_bosch_a(CP)` (`openpilot/starpilot/longitudinal/cruise_deadband.py`): `brand == honda`, `CAR.HONDA_ACCORD`, `openpilotLongitudinalControl`, `bosch_a_harness`.
- `bosch_a_accord` / `bosch_a_accord_hybrid` (`openpilot/starpilot/longitudinal/extension.py`): the above, optionally requiring `HondaFlags.HYBRID`.
- `traffic_personality.this_car` also excludes `HondaFlags.BOSCH_ALT_RADAR`.
- **openpilot longitudinal must be on** (`AlphaLongitudinalEnabled` Param, Galaxy "Alpha Long" / openpilot longitudinal).
- **Accord-only vs any Bosch-A Honda.** Most of the owner's tuning — Drive with Load, the cruise dead zone, LeadHold, the coast band, mild-brake coast, lane-change dip, the 8 s resume window, creep braking, the Enhanced Stop changes, the set-speed correction, the HUD, the UI widgets, Traffic, FarCoast, the paddle ramp and the downhill-tap rule — is gated to the Accord (`accord_bosch_a` / `bosch_a_accord_hybrid` / `CAR.HONDA_ACCORD`). A smaller set applies to **any verified Bosch-A Honda with radar and openpilot longitudinal** (`bosch_a_toggles.long_tuning_active`, `vehicle_supported`): HighwayFollow, Set Speed Assist kept in bends, HardLeadPaths, BrakingStartSpeed, StoppedLeadShift, the 5 m stop gap and low-passed hold release, and the Stock Brake Feel standing-lead and emergency-build-rate fixes. So a Civic, CR-V or Insight on the Bosch-A harness does **not** behave exactly like upstream. Everything else (other brands, radarless, CAN-FD) is upstream.

#### Driving features (plain words, then code)

**Drive with Load — efficient throttle in a speed band.** On a clear road the car does not chase the set speed with the stock trim loop. It holds a slow, steady gas near the engine's efficient load (just under the hybrid's lockup/declutch point), glides at zero torque when the plan wants less, and lets speed drift inside a band. Modes in `opendbc_repo/opendbc/car/honda/bosch_dwl.py`: LOAD (plan clipped to the load cap), GLIDE (`GLIDE_GAS = 20`), RECOVER (uncapped push back to set speed), HOLD (HighwayThrottle / CityHold send their own gas), PASS. Bands: city −2.2/+1.3 mph below a 55 mph set; highway default **narrow −5/+3 mph** (owner 2026-12-12: slower would hold up traffic), optional wide −7/+4 mph. Over-speed brake only past **+10 %** over the set speed (`OVERSPEED_BRAKE_FRACTION`). `DeclutchLearner` brackets the hybrid's declutch force per speed bin and saves `/data/honda_declutch_map.json`. `HighwayThrottle` / `CityHold` (from 25 mph) hold a steady gas with a speed-error trim, a grade term and a map-ahead term, capped by the kickout-gas table on the highway and by `CITY_MAX_GAS` 330 in the city. **Off unless the flag file `/data/honda_drive_with_load` exists**; its first word picks `narrow` (default), `wide` or `city` (`read_drive_with_load` in `openpilot/starpilot/car/honda/longitudinal.py`). Only cruise-sourced plans are reshaped.

**Cruise dead zone in both planners.** Inside the car's speed band the planner's cruise request is 0 (so the car holds its load); a small seek under the set speed, a `RECOVER_GAIN` push below the band, and a gentle regen-only trim above the band top; build rate 0.4 m/s²/s, easing immediate; steps aside when any ceiling (curve, speed limit, navigation) lowers cruise under the driver's set speed. Shared code in `bosch_dwl.deadband_cruise_request/edge_request` and `openpilot/starpilot/longitudinal/cruise_deadband.py` (`CruiseDeadband`); wired into the StarPilot planner via the `dwl_error` keyword of `get_cruise_accel` in `openpilot/selfdrive/controls/lib/longitudinal_planner.py`, and into the upstream planner via the subclass below.

**Plan-source gating.** `openpilot/starpilot/car/honda/drive_with_load_caller.py` makes `card` subscribe to `longitudinalPlan`, `radarState`, `modelV2` and `selfdriveState` on the Bosch-A Accord while the DWL flag file exists, and sets on `BoschLongitudinal` each frame: `plan_source` (`cruise`, `cruise_shaped`, `cruise_stop`, `lead0`/`lead1`, `e2e`, else None; stale > 0.3 s is None), `lead_brake`, `follow_lead` (driver's chosen gap from `chosen_gap.py`), `traffic`, `road_clear`, `road_empty`, `hill_preview`. Unknown is always the stock path.

**Steady throttle behind a radar lead (LeadHold).** `opendbc_repo/opendbc/car/honda/bosch_lead_hold.py`. Behind a lead the car used to pulse between glide gas and a push; now one slow gas holds the speed: `gas = flat_gas(v) + level + hill gas + GAS_PER_ACCEL*trim`, still-foot hysteresis (`HOLD_STILL`), from 9.5 m/s (21 mph), a low-speed table below 45 mph and the highway table from 23 m/s. It lets go the same frame for a plan under `HOLD_PLAN_MIN` −0.06, TTC < 15 s, time gap < 1.2 s, lead braking (`HOLD_LEAD_ACCEL` −0.5), closing over `HOLD_CLOSING`, or missing/stale lead. Behind a lead the gas stays under the DWL load cap via `cap_gas()`; a slowing lead cuts gas; the `hold_over` offset in `BoschLongitudinal` (`HOLD_OVER_GAIN`, `HOLD_OVER_END`, `HOLD_OVER_MAX`) keeps the gas off after a hold releases so there is no push after a dip. **CALM by default** (`CLOSE_UP = False`): a chosen gap only adds the steady hold in Traffic too, a lifted foot on descents, 1 m farther hold in Traffic below 23 m/s, and the gap setting winning over the model's mild request in Traffic. A FULL close-up variant exists in code but is off by default.

**Chosen gap.** `openpilot/starpilot/longitudinal/chosen_gap.py` — the owner's distance-button following times **0.9 / 1.2 / 1.5 s** at highway speed (aggressive / standard / relaxed), blended with the planner's own time below 35 mph, plus `STOP_M` 6 m.

**Lead-following coast band, first-touch ramp and hard-braking lead.** Under a lead plan (`lead0`, `lead1`, `cruise_shaped`) `DriveWithLoad.update_lead_follow` keeps the plan's force in a coast band: zero-torque glide from `LEAD_BRAKE_FORCE` −0.30 up to `LEAD_LOAD_ENTER` 0.15, gas above it, brake request only below −0.30. A brake that starts out of the coast ramps `ACCEL_COMMAND` in from zero over `LEAD_SOFT_START_S` 0.5 s (skipped at or below −0.6). When the radar lead is closing and braking hard (`hard_lead`: `aLeadK <= -1.5`, closing > 0.5 m/s) the stock −0.20 threshold and the full request are used, no soft start.

**Clear-road coast instead of a light brake (MildCoast) and lane-change dip.** `bosch_mild_brake.py`: any brake request on the Accord slows the car at least ~0.37 m/s², so a light planner request on a clear road with an e2e plan becomes a coast — down to about −0.20 (`ALWAYS_BRAKE` −0.20 is the deepest request still held back; anything deeper brakes, and on descents the limit moves toward 0; `LEAST_BRAKE` 0.37, `CLEAR_S` 1.0, above 18 mph). `bosch_lane_change_dip.py`: one short dip per lane change on an empty road above 24 m/s after the driver's own signal ends with the change still running. **Both simulated only.**

**Accord brake-onset relief fades behind an urgent radar lead.** `brake_onset.py` (`BrakeOnsetCompensation`) plus `LeadReliefFade`: the brake-onset softening fades out as TTC drops 6→4 s, lead accel −1.0→−1.5, or our request −0.6→−1.0, rate-limited so the command never steps.

**Set speed correction — hold the speed the dash shows.** The Accord's wheel speeds read about **2.5 % high** (vEgo; the dash is right), so `opendbc_repo/opendbc/car/honda/set_speed.py` multiplies the selected speed by `ACCORD_HYBRID_SET_SPEED_FACTOR` 1.025 (hybrid Accord on the classic Bosch-A harness only) in both planners and in the DWL band. vEgo itself, following distances, steering and learning are untouched; ceilings are not raised. **The factor is for the owner's tires.**

**Upstream planner subclass (`openpilot/starpilot/longitudinal/bosch_a_upstream.py`).** The upstream (commaai-derived) planner `openpilot/starpilot/longitudinal/upstream/planner.py` is StarPilot's adapted copy of upstream's planner; its adapted sha256 is pinned in `upstream/provenance.json` (checked by `tests/test_planner_selection.py`). The owner's additions are mostly a subclass, `bosch_a_upstream.LongitudinalPlanner`, swapped in by `planner_selection.run_selected` when the owner selects the upstream planner (`UseStarPilotLongitudinalPlanner = 0`; default 1 is the StarPilot planner). Inert on other cars. One small direct hook was also added to `upstream/planner.py` and `upstream/mpc.py` (the stopped-lead shift, 2026-12-21), with the `provenance.json` pin updated in the same commit. Contents: DWL dead-zone routing and set-speed correction; MPC start-speed floor for the hybrid crawl; `BrakingStartSpeed` (plan from the real speed while braking for a closing lead); `StoppedLeadShift` (take back the 0.6 m stopped-lead shift behind a hard-braking lead); **Set Speed Assist kept in moderate bends** (`SET_SPEED_BEND_LAT` 1.5–2.0 m/s²); **HighwayFollow** — shorter following time behind a steady radar lead at highway speed: **0.9 s aggressive, 1.2 s standard, 1.5 s relaxed** (owner's choice 2026-12-27; the earlier 0.8/1.0/1.2 measurement was replaced), blending in 35→65 mph, restored while a lead brakes or is closed on; **FarCoast** (hybrid Accord only): for a far, slower car, coast first then a light brake growing with need, only in steady far following, never in normal following; `HardLeadPaths` and camera-model for the standing-lead check; Traffic GapFill/keep_gap hooks and `LOW_FOLLOW_S` 0.75 s.

**StarPilot planner (the default) additions.** `longitudinal_planner.py` gains the `dwl_error` keyword on `get_cruise_accel`, `CruiseDeadband`, `set_speed_factor` on selected/cruise speed, `mpc.stopped_lead_shift_m` when `bosch_a_stop_gap.enabled`, and the per-frame camera model for the standing-lead check.

**Stock Brake Feel fixes.** `openpilot/starpilot/longitudinal/honda_bosch_a_long.py`: a standing radar lead counts as a stop need only when the camera's own matched lead is also slow; an emergency latch builds the brake at most `EMERGENCY_BUILD_JERK` 10 m/s³ when there is time to spare (TTC > 2 s, no FCW, need < 2.5 m/s²). `human_following.HardLeadPaths` uses the elementwise nearer of the model forecast and the MPC's `aLeadK` extrapolation for a hard-braking radar lead. `long_mpc.py` / `upstream/mpc.py`: `stopped_lead_shift_m` shifts a stopped lead's obstacle 0.6 m farther (fading by 5 m/s lead speed).

**Stop safety — 5 m stop gap, vision-lead hold, stop latch, creep braking, 8 s resume window.** `follow_distance.py`: `STOP_GAP_TARGET_M` 5.0 m reported dRel (owner 2026-12-21: stop about 5 m behind a stopped lead; ~3.7 m true gap). `bosch_a_stop_gap.py`: radar hold releases only on low-passed lead motion; vision-lead hold on the Accord; creep instance for a confident camera-only lead. `extension.py`: stop latch (`STOP_LATCH_V` 0.6 m/s), hybrid creep floor (−0.6 m/s² while rolling), `resume_required` hold. `bosch_creep_approach.py`: `CreepApproachGate` (armed while engaged; a driver resume out of the hold disarms it until 1 m/s). `bosch_longitudinal.py`: Accord hybrid creep feedforward `CREEP_FF_*` and `_limit_creep_ff_edge`. **`bosch_resume_window.py`: `RESUME_WINDOW_S` 8.0 s** (owner decision 2026-12-13): after a true standstill under long control the car may pull away by itself only within 8 s, then it holds and shows `resumeRequired` until RES or gas; a launch called off at rest does not restart the window (2026-12-25). Owner preference recorded in code: creep braking stays armed whenever long control is engaged — a later launch is preferred over a missed crawl.

**Enhanced Stop on the Accord.** `enhanced_stop.py`: a light (no sign) stop is only believed while the driving model itself plans to slow on its path; a committed light stop is let go after 1 s without that; queue move-up (RES or gas while standing in a queue keeps the remembered stop line, stops 1.5 m before it); `upstream/force_stop_port.py`: a model-path sign approach (`plan.forcing`) now brakes under the openpilot planner too (never above 0, never under −2.5 m/s²).

**Grade preview from a ground map for Drive with Load.** A background process `hill_previewd` (`openpilot/starpilot/car/honda/hill_previewd.py`, registered in `process_config.py`) reads USGS 1/3 arc-second heights along the model's path, removes bridges, and writes the grade ahead into `/dev/shm/honda_hill_preview` (`opendbc/car/honda/hill_preview.py`, `hill_map.py`). Off unless `/data/honda_hill_preview` exists and `/data/hill_map` has map tiles. HighwayThrottle follows the mean grade of the next 8 s; CityHold the change over 1.5 s. **Simulated only.**

**Traffic personality — a fourth personality on the distance button.** On the hybrid Accord on the classic Bosch-A harness with radar, on the upstream planner, SafeMode off: `selfdrived` owns a `TrafficButton` (`openpilot/starpilot/longitudinal/traffic_personality.py`) — a short wheel press cycles Relaxed → Standard → Aggressive → Traffic → Relaxed; a long press turns Traffic on/off. Memory only (restart returns to Aggressive), signalled in `selfdriveState.deprecated.alertSound` so no new Param exists. Planner side (`traffic_driving.py`): follows closer at low speed (`LOW_FOLLOW_S` 0.75 s under 35 mph) and `GapFill` closes a gap wider than wanted behind a steady radar lead. Controller side: gas follows the plan up quicker (`TRAFFIC_GAS_UP` 600 units/s), a push that ends goes in half a second, and the steady hold closes up faster to the chosen gap. The HUD shows "Traffic on/off" briefly. **Simulated only.**

#### On-road screen and HUD

**Compact on-road UI (four Settings toggles, all default on).** Params in `openpilot/common/params_keys.h`, labels in `openpilot/starpilot/ui/appearance_owner.py`: `AccelBarWidget` "Acceleration bar", `ConfidenceNumber` "Confidence as number", `DistanceNumbers` "Distance numbers (no units)", `BrightVideo` "Brighter driving video". The accel bar (`onroad_accel_bar.py`, `onroad_accel_layout.py`) is a full-height bar left of the rail, zero at mid-screen, throttle up in green, braking down in red, with a **cyan slot when the Honda Bosch-A is in zero-torque glide** (`honda_glide()` in `onroad_state.py`). Confidence is a colour-shaded 0–100 number (`onroad_compact_widgets.py`) instead of the ball. Distances drop units (`path_markers.py`). BrightVideo is a bottom-only gradient (`onroad_bright_video.py`, `camera_color.py`).

**Large (Android Auto) profile.** The accel bar and confidence number toggles also apply to the large profile (`onroad.py`, `onroad_confidence.ConfidenceTracker` holds the last number through late model frames). `projection_onroad.py` draws radar dots when the layout's `radarPoints` is on.

**Gap meter and slowdown notes.** `onroad_drive_notes.py`: `GapMeter` shows the seconds behind the car ahead; `SlowNote` says why the car is slowing ('Car ahead', 'Stop ahead', 'Curve', 'Speed limit', 'Set speed', 'Slowing') from the winning planner candidate. Params `GapMeter` "Seconds behind the car ahead", `SlowdownNotes` "Why the car is slowing" (default on).

**Stoplight timer.** `onroad_light_stop_timer.py`: a display-only count-up clock (M:SS) while stopped at a light or stop sign, latched for the rest of the standstill; amber after 30 s, red after 90 s; 4 s qualify window; 1 s stale grace; drawn in ordered layouts and on the large profile. Param `StoplightTimer` "Stoplight timer" (default on). Cue: the live End to End 'Stopping' or Force Stop (the old conditional-mode cue was removed by StarPilot 7.1.3).

**Driver monitoring one third as sensitive, with an attentiveness score.** `openpilot/starpilot/monitoring_sensitivity.py` (`TIMEOUT_SCALE` 3.0) multiplies every stock alert timeout (vision 5/8/13 s → 15/24/39 s; wheel touch 5/15/25 s → 15/45/75 s), keeping the alert ladder and lockout stock; applied at the end of `monitoring_settings_for` in `openpilot/selfdrive/monitoring/policy.py`. `onroad_dm_score.py` draws the active policy's 0–100 awareness percent under the DM indicator. *(This makes driver monitoring more lenient — the repo's `docs/BRANCH_WORKFLOW.md` requires naming such changes; the owner chose it deliberately.)*

**Lead and stop numbers above the lead line.** `path_markers.py`: the lead's speed/distance number above the lead line on a subtle dark plate; the planned stop distance beside the stop line; drawn last in both renderers (`selfdrive/ui/onroad/model_renderer.py`, `selfdrive/ui/mici/onroad/model_renderer.py`).

**Standstill flicker fixes.** The Accord's wheel sensors flicker around 0.003 m/s in Park. `openpilot/starpilot/drive_state/standstill.py` `looks_stopped()` counts under 0.1 m/s as stopped **for displays and notices only** (never control or safety); used by the departure alert, the Force Stop hold alert and the stop clocks; the C4 settings screen staying open while parked uses its own copy of the 0.1 m/s threshold (`mici/layouts/main.py`).

**Turn card and route line held through short GPS gaps.** `openpilot/starpilot/navigation/guidance_hold.py` (`GuidanceHold`) keeps the last navigation step through `waitingForLocation` up to 20 s, counting the distance down at the car's speed, and drops the step once the car is `PASSED_M` 25 m past the turn. Used by `navigation_state.NavigationHold` (comma turn card), `onroad_map.MapFeed._route_hold` (route line) and StarPort `nav_status.NavFeed` (the fallback route feed for head units without the HUD status). Display only.

**Head-up display (HUD): what openpilot is doing, on the car's windshield display.** The car's head unit only accepts turn-by-turn messages, so StarPort's `nav_status` channel now carries **driving status instead of the route** (`openpilot/starpilot/system/starport/hud_status.py`: `DriveStatus` / `DriveReader`). The distance field shows the lead distance, the text field a status line, the arrow stays straight. **Width is 13 characters** (the 2018 Accord's display cuts longer text). Texts: `Off`, `LKAS` (steering only), `Gas override`, `Paused`, `Stop`, `Stopping`, `Slow for car`, `Slowing`; following/close/cruising show no word but the seconds behind the car ahead (`1.2s`, `0.5s`). After a space comes **instantaneous mpg** right-aligned in 2 (or a bolt when no fuel is used) from the car's own fuel counter — `fuel.py` reads CAN 804 bus 1 `TRIP_FUEL_CONSUMED` about once a second, 0.1 mL per count, `GALLON_COUNTS` 37854.1 — then a space, **engine rpm** (nearest 10, up to 9990) right-aligned in 4, and a `*` when the hybrid's lockup clutch is closed (`lockup_state` from rpm / vEgo). Plain spaces separate the fields (owner, 2026-12-28); non-breaking spaces still pad the empty places inside each field so the mpg does not move. The note words (`Slow for car`, `Slowing`, `Stopping`, `Gas override`, `Paused`) fill the whole line and carry no mpg or rpm. 'Traffic on/off' shows for 2 s. **Parked symbol test** (`hud_symbols.py`): while `/data/honda_hud_symbols` exists and the car is in Park, the HUD steps through every turn symbol and sign once, then removes the flag — a reusable tool to see which glyphs your own car's display draws. Engine rpm comes from `carstate.py` `POWERTRAIN_DATA.ENGINE_RPM`. Display only.

#### StarPort (Android Auto projection) and Galaxy

**StarPort car-screen menu — destination entry and settings.** `projection_menu.py` (`ProjectionMenu`): a button on the Android Auto screen opens a menu. While moving it is a narrow panel below the speed and speed limit with saved and recent places (one tap each) and an on-screen keyboard with Google or Mapbox suggestions (same shape as the address searcher); standing still it also shows the comma's own settings pages (`projection_settings.py`, `projection_screen_page.py`, `projection_settings_link.py` over `/tmp/starpilot-projection-settings.sock`) plus the car screen's own switches. `projection_places.py` runs searches on a worker thread; Mapbox usage is counted across processes with flock (`mapbox_budget.py`). A tap within `UNSEEN_S` 0.4 s of a layout change does nothing; a real radar alert hides the menu but typed text survives; settings only while standing still.

**StarPort Honda head-unit identity fix, focus retry, soft USB replug, phone class.** For the 2018 Accord head unit (Honda `tva`): `head_unit_fixes.IdentityFix` `HONDA_TVA_PHONE` opens car-data (driving status, night), Bluetooth plus the pairing request and the vendor channel read-only before asking for the screen, and retries the focus request when the car answers 'native' (`FOCUS_RETRY_DELAYS` 2/5/10/15 s, budget 12 per 600 s; config key `honda_tva_phone_services`, default on). `supervisor.py`: new status `waiting_for_focus` ("Waiting for the car to show Android Auto"); wired hands-free retry after a failed link (5/10/20/30 s, give up after 600 s); `SoftReplugPolicy` (`auto_connect.py`, `usb_accessory.py`; config key `usb_soft_replug` `off`/`auto`/`on`, auto only for Honda tva after a session that streamed and lost the head unit). `bluez_phone.py` sets the phone Class of Device with `minor << 2` so the car sees a smartphone, not an audio device. `daemon.py` runs the transport at **nice 10 on core 6** behind controlsd. **Draft: not validated on the real head unit; the nice-10 change "needs a drive".**

**Offline analysis tools (not runtime code).** `openpilot/starpilot/car/honda/hybrid_analysis/` (`extract_can.py`, `inventory_29bit.py`, `load_dataset.py`, `README.md`) decodes the Accord hybrid's motor torque (0x94), regen (0x183), wheel torque (0x130), brake demand and temperatures from routes — the findings behind `GLIDE_GAS`, the declutch learner and the brake floor. `openpilot/starpilot/intersections/` is a parked pass (`intersection_log`) writing one gzip JSON per route to `/data/intersections`.

#### Settings and switches on `next-20261228` / `accord-downhill-taps`

| Setting | Where | Default |
| --- | --- | --- |
| `AccelBarWidget` "Acceleration bar" | `params_keys.h` / Appearance settings | on |
| `ConfidenceNumber` "Confidence as number" | same | on |
| `DistanceNumbers` "Distance numbers (no units)" | same | on |
| `BrightVideo` "Brighter driving video" (compact only) | same | on |
| `StoplightTimer` "Stoplight timer" | same | on |
| `GapMeter` "Seconds behind the car ahead" | same | on |
| `SlowdownNotes` "Why the car is slowing" | same | on |
| `UseStarPilotLongitudinalPlanner` | Params | 1 = StarPilot planner; **0 = upstream planner** (needed for Traffic, FarCoast, HighwayFollow) |
| `/data/honda_drive_with_load` | flag file | absent = Drive with Load off; first word `narrow` (default) / `wide` / `city` |
| `/data/honda_declutch_map.json` | learned file | written by `DeclutchLearner` |
| `/data/honda_hill_preview` + `/data/hill_map/` | flag + tiles | hill preview off without both |
| `/data/honda_hud_symbols` | flag file | parked HUD symbol test; removed when done |
| `honda_tva_phone_services` | StarPort config | true |
| `usb_soft_replug` | StarPort config | `auto` (`off` / `auto` / `on`) |
| SafeMode | Galaxy | must be off for the Traffic button; `LongitudinalPersonality` stays saved as aggressive while Traffic is on |

#### Caveats you must know before trusting this branch

- **A stale native Params library.** The committed `openpilot/common/libparams_c.so` does **not** contain the seven owner appearance keys (`AccelBarWidget`, `ConfidenceNumber`, `DistanceNumbers`, `BrightVideo`, `StoplightTimer`, `GapMeter`, `SlowdownNotes`); only `HondaEpsQuickUnwind`-era keys are in it. The owner's code reads/writes those keys by opening the Param file directly (`appearance_preferences.read_visibility`, `saved_document.commit_exact`), which is why it works without a rebuild — but if **you** add a key and use `Params.get/put`, rebuild `libparams_c.so` (`./build --params`) and commit it.
- **The build receipt is stale on every owner branch.** On the two active branches the last refresh was an upstream merge on 2026-12-26; the older branches were last refreshed by upstream commits between 2026-12-11 and 2026-12-24. Owner commits after the refresh changed protected files (e.g. the 2026-12-27/28 HUD and brake-tap commits). Refresh it on your own branch (see [Build your own](#build-your-own)); until then Galaxy takes the full-update path instead of Fast Update. A stale receipt is slower, never unsafe.
- **Simulated-only features.** Most Drive with Load, lead-hold, far-coast, hill-preview, mild-brake, lane-change-dip, Traffic and stop-gap logic says *simulated only / replayed only / not driven* in the commit messages; the 2026-12-28 gap-keeping changes are laptop-only; `accord-downhill-taps` is laptop-only. Do not present them as road-proven.
- **Flag files are not in git.** `/data/honda_drive_with_load`, `/data/honda_declutch_map.json`, `/data/honda_hill_preview`, `/data/hill_map`, `/data/honda_hud_symbols` must be created on the device.
- **Owner-specific numbers.** The 1.025 set-speed factor is for the owner's tires; the HUD's 13-character width and text set were fitted to a 2018 Accord head unit; mpg has not been compared with the dash; the `*` lockup sign is unverified until the parked symbol test shows it.
- **Upstream code inside the branch.** Accord angle mode, `HondaEpsQuickUnwind`, the XCP/radar lead gate, card control settings, AOL late source hold and Galaxy drives arrived through upstream merges — they are Biscuit-Labs/EdwardApollo work, not the owner's.
- **Tests reported by the last commit:** Honda tests 4087 passed; full suite 23,019 passed with one known pre-existing failure (`test_control_cycle_timing::test_overrun_report_is_after_command_publication`) and 17 `projection_menu` AF_UNIX path-length errors that pass with a short results path.

#### How to build from this branch

1. Use it as your base: `git checkout -b my-build accord-downhill-taps` (after fetching the branch from this repo or your own fork).
2. Or cherry-pick the owner commits (author `terry`/`Ubuntu`/`Claude`, dates 2026-12-12 → 2026-12-28) onto a newer upstream `Honda-ATM-Testing`. Order by dependency: (a) opendbc side — `bosch_longitudinal.py`, `bosch_dwl.py`, `bosch_lead_hold.py`, `bosch_mild_brake.py`, `bosch_lane_change_dip.py`, `bosch_resume_window.py`, `bosch_creep_approach.py`, `bosch_low_speed_brake.py`, `brake_onset.py`, `set_speed.py`, `hill_preview.py`; (b) planner side — `cruise_deadband.py`, `bosch_a_upstream.py`, `longitudinal_planner.py`, `honda_bosch_a_long.py`, `human_following.py`, `traffic_*.py`, `chosen_gap.py`, `bosch_a_stop_gap.py`, `follow_distance.py`, `extension.py`, `enhanced_stop.py`, `force_stop_port.py`, `long_mpc.py`/`upstream/mpc.py`; (c) card/selfdrived — `drive_with_load_caller.py`, `card.py`, `car_events.py`, `selfdrived.py`; (d) Params — the seven keys in `params_keys.h` and rebuild `libparams_c.so` if you use `Params`; (e) UI/HUD/StarPort — `openpilot/starpilot/ui/*` and `openpilot/starpilot/system/starport/*`; (f) create the `/data` flag files you want.
3. Run the tests listed under each feature (pytest), then the repo's `./test`.

---

## The checkpoints and side branches

These are **history**, not build targets: every one is an ancestor of the active branches (or, for `braking-review-fixes`, a side line whose kept parts are in them). They are useful to (a) read how a feature was first written — the commit messages are detailed, (b) reproduce an exact past state, or (c) cherry-pick a single feature's first commits onto an older base. **For a new build, start from `accord-downhill-taps` or `next-20261228`.**

### On the main line, newest first

**`next-20261227-noclose` (2026-12-27).** `next-20261227` minus the "close up to the chosen gap" experiment: the clean "Accord work + Traffic + FarCoast" snapshot. It is the first parent of the upstream merge on `next-20261228` (the merge of upstream Honda-ATM-Testing 2026-12-27), five commits below the tip. Use it only if you want the pre-Dec-28 state (it still has the HUD gas-pump glyph and the older HUD texts that `next-20261228` later changed).

**`next-20261227` (2026-12-27).** First version of the **Traffic personality** (fourth distance-button personality: shorter low-speed gap, gap fill, faster gas following), **FarCoast** (coast first for a far, slower car on the highway), and a **close-up experiment** in the steady lead hold (aim up to 1 mph over the lead's speed to close a long gap). The review-fix commit on the same branch turns FarCoast off in normal following (in simulation it made 3 more contacts of 24 when an easing lead then braked at 5 m/s²), ends the held turn card 25 m after the turn, and makes Safe Mode end Traffic. **The close-up was dropped in `noclose` — do not take it from here.** Both commits say *simulated and replayed only*.

**`nav-hold-20261227` (2026-12-27).** Adds the **GPS-gap hold** for the comma's turn card and route line (the HUD already did it), fits every HUD text to the windshield's **13 characters** (`WIDTH = 13`, "Slow: car ahead" → "Slow for car"), shows **mpg as a gas-pump glyph** (U+26FD) and **EV as a bolt** (U+26A1), and extends the parked symbol test to nine glyphs. The GPS-gap hold and the 13-character fit survived into `next-20261228` (with the `PASSED_M` 25 m review fix); the gas-pump glyph was dropped there and the gaps between fields became plain spaces, while the EV bolt and the non-breaking-space padding survived.

**`hud-mpg-20261227` (2026-12-27).** First HUD fuel readout: `fuel.py`, the text `Car 1.2s 42 mpg` (word "Car" instead of "Following" to make room), a `*` gear sign while the engine drives the wheels directly (lockup clutch closed; 96 % of highway time on 2026-12-27), a non-breaking space placeholder so the mpg does not move, and the parked **HUD symbol test** (`/data/honda_hud_symbols`). US units only; the fuel counter scale (0.1 mL/count) is assumed and "not yet compared with the dash". Superseded twice.

**`merge-testing-3b1bb549` (2026-12-27).** The **first big checkpoint** of the combined line: everything built 2026-12-12 → 12-27 midday — Drive with Load, steady lead throttle, stop safety, the upstream-planner subclass, Stock Brake Feel, mild-brake coast, UI widgets, StarPort fixes, the first HUD. `git diff origin/Honda-ATM-Testing merge-testing-3b1bb549` is the complete Accord work as of that date (180 files). It does not yet contain the HUD mpg line, the GPS-gap hold, Traffic/FarCoast, or the Dec 28 changes.

### The braking side line (merged into the main line on 2026-12-24)

**`braking-steady-hold` (2026-12-24).** The response to a 2026-12-22 test drive where four stops ended 1.6–2.7 m behind a lead that braked hard, a lead first seen already stopped was met too late in simulation, and the Accord pulsed between coasting and pushing behind a steady highway lead. Eight commits: the upstream planner takes the nearer of the model and radar forecasts for a hard-braking lead; plans from the real speed while braking for a closing lead; no 0.6 m stopped-lead shift behind a braking lead; the Accord brake-onset relief fades behind an urgent radar lead; no −0.30 threshold / soft start behind a hard-braking lead; a standing lead counts as a stop need; **steady throttle behind a radar lead** (`bosch_lead_hold.py`); the declutch load cap also holds behind a near lead. All eight are in the active branches (merged at "Merge braking fixes, steady throttle behind a lead and the lead load cap into the Accord work"), with later tuning on top. Every commit says simulation/replay only.

**`braking-review-fixes` (2026-12-24).** Four commits off `braking-steady-hold`. Two were kept and re-applied to the main line the same morning ("Stock Brake Feel: a standing lead must also stand for the camera"; "an emergency with time to spare builds the brake at 10 m/s³ at most"); two — `wip finding 3 near` and `wip finding 4` — are unfinished experiments that restrict the hard-braking lead rules to leads that are near in time, with no commit body and no tests, and were never carried anywhere. **Ignore for a build**; look only if you want to finish those experiments.

**`merge-testing-d9e36de0` (2026-12-22).** "The before picture": Drive with Load, stop safety, the upstream-planner subclass, the Bosch-A lead-follow coast band, brake-onset relief, StarPort fixes, the UI widgets and the driver-monitoring change in their first working form (113 files, ~9,000 lines over upstream `Honda-ATM-Testing` 2026-12-21). Every commit is already in the active branches (with later fixes). Use as a smaller, stable reference for how a feature was first written.

### The first integration and the StarPort/UI line (2026-12-14 → 12-16)

**`merge-upstream-225165aa` (2026-12-20).** The same feature set re-merged onto upstream `Honda-ATM-Angle-v3only-xcp-radar` (2026-12-18) with nine follow-up commits. Includes the commit "Alt-radar exclusion belongs to the Accord start-speed-floor gate, not `bosch_a_harness`" — upstream admitted `BOSCH_ALT_RADAR` cars to `bosch_a_harness`, and the owner's start-speed-floor gate keeps excluding them itself. A checkpoint; `next-20261228` is far ahead of it.

**`aa-onroad-port` (2026-12-16).** Puts the acceleration bar and confidence-as-number on the **large profile** (the layout StarPort projects to the car's screen) with geometry in `onroad_accel_layout.py` and smoothing in `onroad_confidence.py`, makes both toggles appear in the large-profile settings list, and lets the projected camera layer draw **radar dots** when the layout's `radarPoints` is true. Last of the five branches in the StarPort/UI line.

**`stoplight-timer` (2026-12-16).** The stoplight count-up timer (`onroad_light_stop_timer.py`, Param `StoplightTimer`): qualifies at the start of a stop under long control in a drive gear with no lead, latches for the rest of the standstill, amber after 30 s, red after 90 s, 4 s qualify window, 1 s stale grace; draws in ordered layouts and both profiles. Display only. On the active branches its second start cue is the live End to End stop cue (2026-12-24 change) instead of conditional mode.

**`onroad-accel-bar` (2026-12-15).** Four compact-screen Settings toggles — `AccelBarWidget`, `ConfidenceNumber`, `DistanceNumbers`, `BrightVideo` — and the **phone Class of Device fix** (`bluez_phone.py`, `btmgmt` expects the minor class already shifted) that makes the comma present itself as a smartphone to the car so hands-free pairing is allowed. Needs `libparams_c` rebuilt for the keys (the active branches carry the same caveat).

**`starport-aa-fixes` (2026-12-15).** First StarPort fixes for the 2018 Accord "tva" head unit over wired USB: the **phone-style setup** identity fix (open car-data, Bluetooth + pairing request and the vendor channel read-only before asking for the screen), bounded **focus re-requests** when the car answers 'native' (`FOCUS_RETRY_DELAYS` 2/5/10/15 s), a bounded **soft USB replug** after a failed wired session, and the **'Waiting for the car to show Android Auto'** status. Marked *draft / not validated on the real head unit*. The phone-class fix and the hands-free retry came on the next branches.

**`dwl-integrate` (2026-12-14).** `drive-with-load` merged with upstream `e5ef463b` (2026-12-14, "atmv3-coast-dwell") plus the namespace rename `bosch_coast.py` → `bosch_dwl.py` and `coast*` attributes → `dwl*` so the owner's module can sit beside upstream's separate "Coast Before Braking". Root of the 2026-12-14..16 line.

**`drive-with-load` (2026-12-14).** The original Drive with Load branch off upstream `6e8f5d7f` (2026-12-11): the capped-load speed band with zero-torque glide, the −5/+3 mph highway band, the learned declutch cap, the first `DeclutchLearner`, the planner-side cruise dead zone, the card plan-source hook, the Accord hybrid CAN analysis tools, stop-safety P1/P2 (the hybrid's creep cancelled ~0.5 m/s² of brake below 0.7 m/s and the car crawled to ~3 ft behind a stopped car at a stoplight; P1 adds a creep feedforward, P2 a min(radar, vision) stop bound) and the **8 s standstill auto-resume window**. The start of the whole story; everything is in the active branches.

### Frozen upstream snapshot — ignore

**`Honda-ATM-Angle-v3only-xcp-radar` (local copy dated 2026-12-11).** A local copy of an older upstream Biscuit-Labs branch of the same name: the Honda Bosch-A **XCP radar** work (panda read-only XCP carve-out on `0x1EC00079`, `xcpd`, `XcpRadarLogger`, `XcpRadarAssist`, parked-only unlock utility `enable_bosch_a_xcp.py`, a firmware table for `36802-*` radars). **Zero owner commits.** Upstream merged this branch into `Honda-ATM-Angle-Testing` on 2026-12-19 and that branch migrated to `Honda-ATM-Testing` on 2026-12-20; the branch is now frozen. If you want XCP radar, take it from upstream `Honda-ATM-Testing` (or the active branches, which merge it). Its `README.md` is still the best manual for the XCP unlock, lock and survey flow: **parked, ignition fully ON, Drive Mode Offroad; cycle ignition off ≥ 5 s after Lock XCP**.

---

## Build your own

Everything below was checked against the repository on `accord-downhill-taps` (2026-12-28) unless a branch is named. Anything taken from general openpilot practice rather than this repo is marked **(not in this repo)**.

### Do you need to compile?

This fork ships a `prebuilt` marker and committed ARM64 binaries, so the comma does not compile on install. `docs/BRANCH_WORKFLOW.md`: *"A Python-only change needs no rebuild. A change to native code needs the binaries rebuilt and committed in the same pull request."*

| Your change touches… | Device build? | What else you must do |
| --- | --- | --- |
| Python only under `openpilot/starpilot/ui/**`, `openpilot/starpilot/galaxy/**`, `openpilot/starpilot/software/**`, `openpilot/system/ui/**`, `openpilot/selfdrive/ui/**` | No | Refresh `prebuilt.json` (these paths are excluded from the hash, but refreshing is always safe and is what CI expects) |
| Python only anywhere else (e.g. `opendbc_repo/opendbc/car/honda/*.py`, `openpilot/starpilot/longitudinal/*.py`) | No | Refresh `prebuilt.json` as your **last commit**: `python3 openpilot/common/prebuilt_manifest.py .`, commit only `prebuilt.json` |
| `openpilot/common/params_keys.h` (a new Param key) | **Partially**: `./build --params` rebuilds `openpilot/common/libparams_c.so`; commit it | `python3 tools/laptop_device_build/validate_params_registry.py .` |
| C/C++/SCons, `panda/`, `opendbc_repo/opendbc/safety/`, `.capnp` schemas, models, anything native | **Full build** (`./build` on a laptop in an ARM64 container, or natively on the comma) and commit the rebuilt binaries | Refresh `prebuilt.json` after the binaries; do not weaken safety code (see `docs/SAFETY.md`) |

The owner's own commits are pure Python plus tests and test data, the `params_keys.h` keys and the `provenance.json` pin; the native files that differ on the active branches (`libparams_c.so`, `libcommon.a`, `prebuilt.json`) arrived through upstream merges. That is why the owner never had to compile anything.

### Prerequisites

**The car.** Honda Accord / Accord Hybrid 2018–22 (10th generation), `CAR.HONDA_ACCORD` in `opendbc_repo/opendbc/car/honda/values.py`; **classic Bosch-A radar harness** (`honda_bosch_a_radar`, firmware `36802-*`) — not Bosch radarless (`HondaFlags.BOSCH_RADARLESS`), not Bosch CAN-FD (11th-gen Accord 2023–25), not Nidec (9th gen). Some features also exclude alt-radar Bosch-A cars (`HondaFlags.BOSCH_ALT_RADAR`). **openpilot longitudinal** (`AlphaLongitudinalEnabled` Param; Galaxy "Alpha Long") must be on — the owner's features require `CP.openpilotLongitudinalControl`.

**The device.** comma four (`mici` in code) or comma 3X (`tizi`), running AGNOS. `launch_env.sh` pins `AGNOS_VERSION="20.8.3"`; Fast Update refuses an update that needs a different OS version. Python 3.12 (`.python-version` 3.12.13). SSH: enable in device settings, enter your GitHub username (keys are fetched once; re-enter to refresh), user `comma`, port 22 (`docs/how-to/connect-to-comma.md`). **Galaxy** (browser/phone companion on port 8082) is how settings, updates, XCP setup and layout editing are reached.

**The laptop (for tests; only needed for device builds if you change native code).** Linux or macOS, `git`, `uv`, a C/C++ compiler. `tools/setup_dependencies.sh` installs system packages; `./tools/op.sh setup` builds the isolated host venv. Node.js 24 for Galaxy JavaScript tests, Go 1.25.1 for the map provider. For a full device build: Docker or Podman with Linux/ARM64 support; `scripts/laptop_device_build.sh doctor` tells you what is missing.

### Where the Accord / Bosch-A gate lives

If you write your own feature for this car, put the same gate on it that the owner's features use:

| Gate | File — symbol | Checks |
| --- | --- | --- |
| Radar harness | `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py` — `bosch_a_harness(cp)` | car in `VERIFIED_BOSCH_A_CARS` (built in `bosch_a_radar.py`), radar available, not radarless, not CAN-FD |
| Classic Bosch road-load controller | same file — `qualified(cp)` | brand honda, `CLASSIC_BOSCH_CARS`, `HondaFlags.BOSCH`, not CAN-FD, openpilot longitudinal, not passive |
| Accord + Bosch-A + openpilot longitudinal (**the owner's main gate**) | `openpilot/starpilot/longitudinal/cruise_deadband.py` — `accord_bosch_a(CP)` | brand honda, `CAR.HONDA_ACCORD`, openpilot longitudinal, `bosch_a_harness` |
| Accord + Bosch-A (+ hybrid) | `openpilot/starpilot/longitudinal/extension.py` — `bosch_a_accord`, `bosch_a_accord_hybrid` | as above, optionally `HondaFlags.HYBRID` |
| Stop-gap feature | `openpilot/starpilot/longitudinal/bosch_a_stop_gap.py` | same |
| Settings visibility | `openpilot/starpilot/ui/feature_settings_owner.py` | a toggle only appears for the right car |
| Drive with Load | flag file `/data/honda_drive_with_load` (`read_drive_with_load` in `openpilot/starpilot/car/honda/longitudinal.py`) | not a Param; read once at start |

In tests, `CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)` builds a Bosch-A Accord `CarParams` without a car (see `opendbc_repo/opendbc/car/honda/tests/test_bosch_longitudinal.py`). The Accord's angle-loop EPS is detected in `opendbc_repo/opendbc/car/honda/interface.py` (`is_accord_eps_angle_loop_fw`, `HondaFlags.EPS_ANGLE_LOOP_FW`).

### Get the code

The repo is large (~1.2 GB of git objects, ~10,700 tracked files at the tip). Clone normally; no sparse checkout or `--recursive` is needed.

```bash
# Upstream base (everything the owner built on):
git clone --branch Honda-ATM-Testing --single-branch https://github.com/Biscuit-Labs/openpilot.git
cd openpilot
git checkout -b my-build

# The owner's newest work: add this repository as a second remote and fetch a branch
git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
git fetch tweaks accord-downhill-taps next-20261228
git checkout -b my-build tweaks/accord-downhill-taps
```

- **Dependencies are vendored folders, not submodules.** `opendbc_repo`, `panda`, `msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `tinygrad_repo`, `mapd_repo`, `jetlink_repo` are ordinary directories committed in the repo (`git ls-tree` shows `040000 tree`; there is no `.gitmodules`). Never add a submodule or gitlink: the device updater and `tools/vendor/check.py` reject that layout. `upstream-sync.json` pins each dependency's commit and tree; `python3 tools/vendor/check.py --revision HEAD` validates it.
- A single-branch clone is what the device installer does. To add a branch later: `git remote set-branches --add origin <branch> && git fetch origin <branch>`.

### Install on the comma

**A. Fresh install — Custom Software.** On a device with no software (or after uninstalling openpilot in Settings), choose **Custom Software** during setup and enter `<github-user>/<branch>`; the setup code rewrites that to `https://installer.comma.ai/<github-user>/<branch>`, downloads the installer and runs it. The repo's README example is `installer.comma.ai/Biscuit-Labs/Honda-ATM-Testing`; the tutorial (`docs/how-to/turn-the-speed-blue.md`) says to fork openpilot and reinstall with `installer.comma.ai/<your-github-username>/master`.

> **Repo name caveat.** The documented installer URL is a two-part `<user>/<branch>` path and every example points at a repository named `openpilot`. **This repository is named `comma4tweaks`**, so the two-part URL was not verified to work for it. To use Custom Software, either rename your fork/repo to `openpilot` on GitHub (or push the branch to a fork named `openpilot`), or use the SSH route below. (Some community forks are installed with a three-part `installer.comma.ai/<user>/<repo>/<branch>` URL; that is outside this repo and unverified here.)

**B. Switch branches over SSH (already running a Biscuit-Labs build).** From the upstream README:

```bash
ssh comma@<device-ip>
cd /data/openpilot
git remote set-branches origin <branch>
git fetch origin <branch>
git checkout -B <branch> origin/<branch>
sudo reboot
```

The device is a **single-branch** clone (the upstream README; the installer itself is not in this repo, so whether the install clone is shallow is unverified), which is why `set-branches` comes first. `git checkout -B <branch>` resets a local branch of that name (local commits on it are lost — use a fresh name if you have any; the in-device updater stashes tracked changes to `refs/starpilot/local-changes/<time>` first). To install from **this** repository over SSH, add it as a second remote instead of reusing `origin`:

```bash
cd /data/openpilot
git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
git fetch tweaks <branch>            # (git fetch tweaks <branch>)
git checkout -B <branch> FETCH_HEAD
sudo reboot
```

After changing branches, cycle the ignition (or reboot) so the car-side code re-reads start-up settings — several toggles are read once at car start (`AlphaHondaXcpRadarAssist`, `HondaBoschCoast`, `HondaMepsAngleMode`, the Drive with Load flag).

**C. In-device updates — Galaxy → Software & Updates.** The supported way to move between commits of your installed branch; **parked only** ("Fast Update requires fresh parked state"). Fast Update fetches shallowly, validates `upstream-sync.json`, the AGNOS version, the `prebuilt` marker and the **build receipt**; when it cannot proceed the updater falls back to the full validated update. Rollback goes to `refs/starpilot/previous` / `starpilot.previousVersion`.

**D. From a laptop checkout (not in this repo).** The repo's only helper is `tools/scripts/devsync.py <device-ip> [--remote /data/openpilot] [-i key]` (rsyncs tracked files after validating the vendor worktree); it documents no formal copy-and-reboot install. The owner-style workflow needs none of this: the changes are Python-only, so you commit, push to GitHub, and install through A or B.

### Building and the build receipt

**What a build is for.** Native code: SCons C/C++ (`SConstruct`, `*_repo` sources, `openpilot/common/*.cc`, `selfdrive/**/SConscript`), panda firmware (`./build --panda`), cereal schemas (`./build --cereal`; fork messages go only in the reserved structs of `openpilot/cereal/custom.capnp`, enforced by `tools/ci/schema_policy.py`), `params_keys.h` (`./build --params`), the map provider (`./build --mapd`, Go 1.25.1).

**Laptop build** (`docs/how-to/laptop-device-build.md`):

```bash
scripts/laptop_device_build.sh doctor          # what is missing
scripts/laptop_device_build.sh setup           # venv + ARM64 container + AGNOS sysroot (network)
./build 8                                      # complete device-target build, 8 jobs
./build --params                               # only openpilot/common/libparams_c.so
./build --cereal                               # cereal libs, bridge, services.h
./build --panda                                # signed panda_h7 / body_h7 targets
scripts/laptop_device_build.sh verify-artifacts
```

A complete build runs SCons in a Linux/ARM64 container against a matching AGNOS sysroot (Cap'n Proto 1.0.1 pinned); only the plain default graph marks the build complete: it removes `prebuilt`, compiles, validates the artifacts and the Params registry, writes `prebuilt.json`, then touches `prebuilt`. Shortcut targets (`--params`, `--cereal`, `--panda`) leave `prebuilt` and `prebuilt.json` alone — refresh the receipt yourself. The build never connects to a device or flashes firmware. **On the comma itself** `./build` runs SCons natively (`scripts/native_device_build.sh`) and does the same checks.

**The build receipt — `prebuilt.json` + the empty `prebuilt` marker.** `openpilot/common/prebuilt_manifest.py` hashes every tracked file (path, mode, blob id) **except** `prebuilt`, `prebuilt.json`, and the runtime-excluded paths: `*.py` under `openpilot/system/ui/`, `openpilot/selfdrive/ui/`, `openpilot/starpilot/ui/`, `openpilot/starpilot/software/`, `openpilot/starpilot/galaxy/`, plus Galaxy static assets. Everything else — all other Python, `params_keys.h`, `.so`/`.a` binaries, DBCs, capnp, models — is "protected". The receipt is `{"schema_version": 1, "protected_inventory_sha256": "…"}`.

```bash
python3 openpilot/common/prebuilt_manifest.py .     # regenerate
git add prebuilt.json && git commit -m "Refresh prebuilt.json"   # last commit of the change
python3 tools/ci/check_prebuilt_receipt.py --revision HEAD       # the CI check
```

Do this as the **last commit**, and again after every merge of your base branch; a conflict on `prebuilt.json` is always resolved by regenerating, never by picking a side. The device compares the receipt against the target commit: if it does not match and the protected inventory changed, Fast Update refuses and the updater takes the full validated update — *"a stale receipt makes an update slower, never unsafe."* **The owner's branches all carry a stale receipt** (on the active branches the last refresh was an upstream merge on 2026-12-26; older branches were last refreshed by upstream commits between 2026-12-11 and 2026-12-24; owner commits after the refresh changed protected files), so refresh on yours.

**Params — adding a key to `params_keys.h`.** Keys live in `openpilot/common/params_keys.h`. The Python `Params` class loads `libparams_c.so` and raises `UnknownKeyName` for a key missing from the compiled registry, so a key added to the header without rebuilding the library crashes on the device. Rebuild with `./build --params`, then `python3 tools/laptop_device_build/validate_params_registry.py .`, and commit both files. (The owner's seven appearance keys bypass this by reading/writing the Param file directly — `appearance_preferences.read_visibility`, `saved_document.commit_exact` — which is why they work on a stale library; don't copy that unless you mean to.)

**Safety code and firmware.** Do not modify `opendbc_repo/opendbc/safety/` or `panda/` unless you take on full safety qualification: `docs/SAFETY.md` says a fork that modifies `opendbc/safety/` cannot use the openpilot trademark and must keep the full safety test suite passing, including new coverage; failure to comply gets you and your users banned from comma.ai servers. The owner's branches do not touch either tree.

### Testing

**Where tests live.** Honda car code: `opendbc_repo/opendbc/car/honda/tests/` (`test_bosch_longitudinal.py`, `test_bosch_dwl.py`, `test_bosch_resume_window.py`, `test_bosch_lead_hold.py`, `test_bosch_coast.py`, `test_brake_onset.py`, `test_bosch_close_up.py`, …). StarPilot longitudinal: `openpilot/starpilot/longitudinal/tests/` (`test_cruise_deadband.py`, `test_bosch_a_upstream.py`, `test_bosch_a_highway_follow.py`, `test_bosch_a_resume_window.py`, `test_traffic_personality.py`, `test_chosen_gap.py`, …). StarPilot Honda helpers: `openpilot/starpilot/car/honda/tests/`. UI: `openpilot/starpilot/ui/tests/`. StarPort: `openpilot/starpilot/system/starport/tests/` (with `fake_head_unit.py`). Galaxy: `openpilot/starpilot/galaxy/tests/`. Safety: `opendbc_repo/opendbc/safety/tests/test_honda*.py`.

**Running them.**

```bash
tools/setup_dependencies.sh        # one-time system prerequisites
./tools/op.sh setup                # isolated Python 3.12 venv (or: uv sync --frozen --all-extras)
./test                             # focused pre-push checks in the isolated host runtime
./test --full                      # complete Linux pre-deployment suite (add --download for pinned recordings)
./dev pytest opendbc_repo/opendbc/car/honda/tests/test_bosch_longitudinal.py -q
./dev pytest openpilot/starpilot/longitudinal/tests openpilot/starpilot/ui/tests -q
scripts/lint/lint.sh               # static analysis
```

`./test` runs the focused targets with disposable Params and a private messaging namespace (`RAYLIB_BACKEND=headless` on Linux); it does not build device artifacts, flash or qualify a road test. `./test --full` runs the stages `build`, `source`, `host`, `native`, `vehicles`, `recorded`, `replay` (process replay: `openpilot/selfdrive/test/process_replay/test_processes.py`, references under `refs/starpilot/`). Most tests are pure Python with synthetic inputs and need no car; some need native libs, Node 24 (Galaxy JS) or Go 1.25.1 (map provider).

**Previews without a car.** `./c4` (comma four UI), `./c3`, `./onroad <route>` (replay with the UI), `./dev galaxy` (Galaxy locally), `openpilot/tools/replay/replay --demo`. Desktop previews do not establish physical size on the device.

**What tests cannot prove.** Road feel, XCP unlock, radar layout surveys. Say in your change description *how it was checked: static, replay or road* (`docs/BRANCH_WORKFLOW.md`); `docs/CONTRIBUTING.md` asks you to describe how it was verified and to state what remains unverified.

### Safety checklist

1. **Read `docs/SAFETY.md` and `docs/LIMITATIONS.md`.** openpilot is a Level 2 driver-assistance system; the driver is always responsible. Do not disable or nerf driver monitoring or the excessive-actuation checks in `openpilot/selfdrive/selfdrived/helpers.py`.
2. **Never install while driving.** Updates are parked-only. Keep a known-good branch (upstream `Honda-ATM-Testing` or your last good build) to fall back to.
3. **Radar writes are parked-only.** XCP unlock/lock needs the car in Park, ignition fully ON, Drive Mode Offroad; never run `enable_bosch_a_xcp.py --enable/--disable/--restore` while moving; cycle ignition off ≥ 5 s after Lock XCP.
4. **Check Params before a drive.** Toggles read once at car start need an ignition cycle; a key missing from `libparams_c.so` throws `UnknownKeyName`.
5. **Debug safety code on replays, not on the road** (`docs/DEBUGGING_SAFETY.md`).
6. **One change at a time, with a test** (`docs/CONTRIBUTING.md`: keep each change focused on one feature or defect).

### Recipe — create your own branch

1. **Fork** `Biscuit-Labs/openpilot` (clean upstream base) or push a branch to any GitHub repo you own. Pick a base:
   - `Honda-ATM-Testing` — upstream Biscuit-Labs tip: XCP radar pipeline, Galaxy onboarding, Accord-tuned lead policy. Clean base.
   - `accord-downhill-taps` — everything upstream plus the owner's Accord work (this repo). **Recommended for an Accord Hybrid.**
   - `next-20261228` — the same tree one commit earlier.
2. **Clone and branch:**
   ```bash
   git clone https://github.com/<you>/openpilot.git
   cd openpilot
   git remote add upstream https://github.com/Biscuit-Labs/openpilot.git
   git fetch upstream Honda-ATM-Testing
   git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
   git fetch tweaks accord-downhill-taps
   git checkout -b my-feature tweaks/accord-downhill-taps      # or upstream/Honda-ATM-Testing
   ```
3. **Make the change in the right files** (see the file map under [For an LLM](#for-an-llm-working-in-this-repository)). Keep the car gate on anything you add. Keep feature state with its owning feature; prefer a new module over editing a pinned upstream file (`upstream/planner.py` is sha256-pinned — subclass it, as `bosch_a_upstream.py` does).
4. **Add tests next to the code** (`test_<name>.py` in the matching `tests/` folder), run `./dev pytest <file>` then `./test`.
5. **Refresh the receipt and push:**
   ```bash
   # if you changed native code or params_keys.h:
   ./build --params          # or --cereal / --panda / ./build 8 as needed
   python3 tools/laptop_device_build/validate_params_registry.py .
   git add openpilot/common/params_keys.h openpilot/common/libparams_c.so

   # always, as the last commit:
   python3 openpilot/common/prebuilt_manifest.py .
   git add prebuilt.json && git commit -m "Refresh prebuilt.json"
   python3 tools/ci/check_prebuilt_receipt.py --revision HEAD
   git push -u origin my-feature
   ```
6. **Install your branch** via Custom Software (`installer.comma.ai/<you>/my-feature` for a repo named `openpilot`) or over SSH (route B above). Expect the full-update path until the receipt is fresh.
7. **If you merge your base later:** merge, re-run `prebuilt_manifest.py`, commit `prebuilt.json` again.

### Pulling in the owner's changes

- **Merge the whole branch:** `git merge tweaks/accord-downhill-taps` — the chain is linear, so this brings every owner feature and the upstream merges they contain. Expect conflicts in `openpilot/common/params_keys.h`, `openpilot/starpilot/ui/appearance_owner.py` and the longitudinal files if your base differs.
- **Take one feature:** find its commits by date, subject and path — `git log --oneline tweaks/accord-downhill-taps -- <path>`, or `git log --author=terry --author=Claude --since=2026-12-12 tweaks/accord-downhill-taps` — then `git cherry-pick <commit>`. **Never cherry-pick by a SHA copied from this GitHub repo into a different clone:** the e-mail rewrite changed the hashes; cherry-pick from the fetched branch in your own clone.
- After any merge or cherry-pick: resolve `params_keys.h` by hand (keep both sides' keys), rebuild `libparams_c.so` if you added keys, refresh `prebuilt.json`, run `./test`.

### Pitfalls

1. **The device is a single-branch clone** — `set-branches` before `fetch`; `git checkout -B` discards local commits on that name.
2. **Stale build receipt** — refresh as the last commit; regenerate on conflict.
3. **A Param key without a rebuilt `libparams_c.so` throws `UnknownKeyName`** — rebuild and validate.
4. **Upstream merge commits say "build receipt regenerated"** — those are upstream authors' commits, not the owner's edits.
5. **Python 3.12 only** (`>= 3.12.3, < 3.13`); use `./dev`'s own venv.
6. **AGNOS version must match** (`launch_env.sh`); a branch that changes it is refused by Fast Update on a device with another OS.
7. **No submodules or gitlinks** — dependencies are committed folders; `tools/vendor/sync.py <dep> <commit>` is the supported way to update one.
8. **Cereal edits outside `custom.capnp`** fail `tools/ci/schema_policy.py`.
9. **Some tests need Node 24, Go 1.25.1, a headless raylib backend, or recorded routes** (`--full --download`).
10. **Toggles read once at car start** — cycle the ignition after changing them.
11. **Never install while driving or write radar NVM while moving**; keep a known-good branch.
12. **`./test` reports go to a new temp directory**; `./dev` caches live in `.host_runtime/`.

### Quick reference

| Task | Command |
| --- | --- |
| Clone upstream branch | `git clone --branch Honda-ATM-Testing --single-branch https://github.com/Biscuit-Labs/openpilot.git` |
| Fetch the owner's branch | `git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git && git fetch tweaks accord-downhill-taps` |
| Validate vendored deps | `python3 tools/vendor/check.py --revision HEAD` |
| Focused tests | `./test` |
| Full pre-deployment tests | `./test --full [--download]` |
| One test file | `./dev pytest <path> -q` |
| Rebuild Params lib | `./build --params` |
| Rebuild everything (device) | `./build [jobs]` |
| Check Params registry | `python3 tools/laptop_device_build/validate_params_registry.py .` |
| Refresh build receipt | `python3 openpilot/common/prebuilt_manifest.py .` then commit `prebuilt.json` |
| Validate build receipt | `python3 tools/ci/check_prebuilt_receipt.py --revision HEAD` |
| Install (repo named `openpilot`) | **Custom Software** → `installer.comma.ai/<github-user>/<branch>` |
| Switch branch over SSH | `cd /data/openpilot && git remote set-branches origin <b> && git fetch origin <b> && git checkout -B <b> origin/<b> && sudo reboot` |
| Desktop UI preview | `./c4`, `./c3`, `./onroad <route>`, `./dev galaxy` |
| XCP status (device, parked) | `python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py --status` |

---

## Glossary

- **openpilot** — comma.ai's open-source driver-assistance system; the bottom of the stack.
- **StarPilot** — community fork family (StarPilotHQ/StarPilot, "StarPilot 7.0 / Domathon") adding Galaxy, StarPort, Soloist, navigation, Enhanced Stops, custom controllers and models, JetLink.
- **Biscuit-Labs/openpilot** — Honda-focused StarPilot fork: Night Star EPS lateral, Honda-ATM work, Bosch-A XCP radar assist, the PTM release line. `Honda-ATM-Testing` is its Honda integration branch.
- **XCP Radar Assist (Bosch-A)** — upstream toggle `AlphaHondaXcpRadarAssist`: `xcpd` reads the radar's internal target bank at 20 Hz over a read-only XCP session; one-time parked unlock via Galaxy → Vehicle Settings → "Set up XCP automatically" (UDS DID `0xFD07`), revert via "Lock XCP (back to stock)".
- **Drive with Load** — the owner's Accord hybrid feature: capped powertrain load in a speed band with a zero-torque glide; flag file `/data/honda_drive_with_load`; code `bosch_dwl.py`, `bosch_lead_hold.py`, `drive_with_load_caller.py`, `bosch_a_upstream.py`.
- **Build receipt** — `prebuilt.json` + the empty `prebuilt` marker; a hash of the protected tree (`openpilot/common/prebuilt_manifest.py`); read by `openpilot/starpilot/software/fast_update.py`; checked by `tools/ci/check_prebuilt_receipt.py`.
- **`upstream-sync.json`** — provenance manifest for the commaai baseline and vendored folders; validated by `openpilot/common/vendor_manifest.py` and `tools/vendor/check.py`.
- **StarPort** — projects the onroad UI to an Android Auto head unit (`starportd`, `frame_source.py`, `encoder.py`/`hw_encoder.py`, `projection_layout.py`, `hud_status.py`).
- **Galaxy** — browser companion on port 8082 (`openpilot/starpilot/galaxy/`): settings, updates, diagnostics, XCP setup, layout editor.
- **Soloist** — headless Spotify Connect player and phone Bluetooth audio (`openpilot/starpilot/soloist/`, process `spotifyd`).
- **HUD** — here, the car's own windshield/instrument display, fed through the Android Auto turn-by-turn channel that StarPort already speaks.

---

## For an LLM working in this repository

A compact checklist for an AI assistant asked to implement, port, review or explain a change here.

**Repository facts**

- Default branch `main` = `LICENSE` + this README only. Code is in the branches; `accord-downhill-taps` is the tip, `next-20261228` one commit behind. The owner's branches are one linear chain (see [Branch map](#branch-map)).
- This repo is a backup of a clone of `Biscuit-Labs/openpilot`. Commit e-mails of the owner's commits were rewritten to `terry@localhost`, so **commit hashes here differ from the original working clone**; upstream commits (by `EdwardApollo`, `trung791997`, `JamesL787`, `Peter Nguyen`, `RiskyBiscuit-arc`) are unchanged.
- **Owner commits** = author `terry`, `Ubuntu`, or `Claude` with e-mail `terry@localhost`, dates 2026-12-12 → 2026-12-28 — **excluding** commits brought in by upstream merges. Caution: the e-mail rewrite also turned 33 earlier upstream `Claude <noreply@anthropic.com>` commits (2026-10-29 → 12-10) and 10 upstream "Honda XCP Anchor-Only" commits (2026-12-21, merged in with upstream `Honda-ATM-Testing`) into `Claude <terry@localhost>`, so author + date alone over-counts (125 on `accord-downhill-taps` instead of about 115: 107 on the main line + 8 on the `braking-steady-hold` side line). Anything from a "Merge pull request #NNN from Biscuit-Labs/…" or "Merge … (build receipt regenerated)" by an upstream author is upstream code, not the owner's.
- History is a **snapshot import**: Biscuit-Labs' root commit (2026-10-17) imports StarPilot 7.0; `upstream-sync.json` pins the commaai baseline commit `ad4c9cdf1857034bb06c12e4b0cfba093e6ae3d6` (not present as an object). Do not try to rebase onto commaai history.
- `prebuilt.json` is stale on the owner's branches (last refreshed by an upstream merge on 2026-12-26). `openpilot/common/libparams_c.so` does not contain the seven owner appearance keys; the owner's code reads/writes those Param files directly (`appearance_preferences.read_visibility`, `saved_document.commit_exact`).

**Rules you must not break**

1. **Never edit `opendbc_repo/opendbc/safety/` or `panda/`** for a feature; a fork that modifies safety loses the trademark and must pass the full safety suite (`docs/SAFETY.md`).
2. **Never weaken driver monitoring or the excessive-actuation checks** (`openpilot/selfdrive/selfdrived/helpers.py`); if a change does (the owner's `monitoring_sensitivity.py` scales timeouts ×3 — deliberate, owner-chosen), say so explicitly.
3. **Gate new behaviour to the car**: `accord_bosch_a(CP)` / `bosch_a_harness(cp)` / `bosch_a_accord_hybrid(cp)` (see [Where the Accord / Bosch-A gate lives](#where-the-accord--bosch-a-gate-lives)). Never add a brand branch to a shared planner; put vehicle policy in its own module.
4. **Treat the pinned upstream planner carefully**: `openpilot/starpilot/longitudinal/upstream/planner.py` and `upstream/mpc.py` are StarPilot's adapted copies of upstream's planner, with adapted sha256s pinned in `upstream/provenance.json` (checked by `test_planner_selection.py`). Put owner additions in the subclass `bosch_a_upstream.py`; if you must edit the pinned files directly, keep it minimal and update `upstream/provenance.json` in the same commit (as the owner did for the stopped-lead shift on 2026-12-21).
5. **Cereal messages**: only the reserved structs in `openpilot/cereal/custom.capnp` (`tools/ci/schema_policy.py` enforces it).
6. **No submodules/gitlinks**; dependencies are committed folders (`upstream-sync.json`, `tools/vendor/check.py`).
7. **Params**: add keys to `openpilot/common/params_keys.h` **and** rebuild `openpilot/common/libparams_c.so` (`./build --params`), or reading the key throws `UnknownKeyName`. If you cannot rebuild, follow the owner's pattern (direct Param-file read via `params.get_param_path(key)` and atomic write in `saved_document.commit_exact`).
8. **Finish with the receipt**: `python3 openpilot/common/prebuilt_manifest.py .`, commit only `prebuilt.json` as the last commit, and check `python3 tools/ci/check_prebuilt_receipt.py --revision HEAD`.
9. **Python 3.12 only**; no third-party packages beyond the locked `pyproject.toml`/`uv.lock`.
10. **Honest verification language**: say whether a change is static-only, replay-tested, simulated, or road-driven. Many owner commits are *simulated only*; `accord-downhill-taps` has not been driven.

**File map (where a change goes)**

| Area | Path |
| --- | --- |
| Honda car code — longitudinal, radar, controller | `opendbc_repo/opendbc/car/honda/` (`bosch_longitudinal.py`, `bosch_dwl.py`, `bosch_lead_hold.py`, `bosch_mild_brake.py`, `bosch_lane_change_dip.py`, `bosch_resume_window.py`, `bosch_creep_approach.py`, `bosch_low_speed_brake.py`, `brake_onset.py`, `set_speed.py`, `hill_preview.py`, `bosch_a_radar.py`, `carstate.py`, `carcontroller.py`, `interface.py`, `values.py`, `hondacan.py`, `meps/`). Tests: `opendbc_repo/opendbc/car/honda/tests/` (110 files). |
| StarPilot longitudinal planner + Bosch-A bridge | `openpilot/starpilot/longitudinal/` (`cruise_deadband.py`, `bosch_a_upstream.py`, `honda_bosch_a_long.py`, `human_following.py`, `traffic_personality.py`, `traffic_driving.py`, `chosen_gap.py`, `bosch_a_stop_gap.py`, `follow_distance.py`, `extension.py`, `enhanced_stop.py`, `upstream/force_stop_port.py`, `upstream/planner.py`, `upstream/mpc.py` (adapted copies, pinned in `provenance.json`), `planner_selection.py`). Tests: `…/tests/` (120+ files). |
| StarPilot Honda-side code (XCP radar, AOL, DWL caller, hill preview) | `openpilot/starpilot/car/honda/` (`radar.py`, `radar_lead_policy.py`, `xcpd.py`, `xcp_radar_logger.py`, `xcp_radar_assist.py`, `xcp_auto_setup.py`, `enable_bosch_a_xcp.py`, `longitudinal.py`, `drive_with_load_caller.py`, `hill_previewd.py`, `hill_map.py`, `hybrid_analysis/`). |
| StarPilot planner glue in the app | `openpilot/selfdrive/controls/lib/longitudinal_planner.py`, `…/longitudinal_mpc_lib/long_mpc.py`, `openpilot/selfdrive/car/card.py`, `openpilot/selfdrive/car/car_events.py`, `openpilot/selfdrive/selfdrived/selfdrived.py`, `openpilot/selfdrive/monitoring/policy.py`, `openpilot/system/manager/process_config.py`, `openpilot/common/params_keys.h`. |
| On-road UI widgets | `openpilot/starpilot/ui/` (`onroad.py`, `onroad_state.py`, `runtime_snapshot.py`, `onroad_accel_bar.py`, `onroad_accel_layout.py`, `onroad_confidence.py`, `onroad_compact_widgets.py`, `onroad_drive_notes.py`, `onroad_light_stop_timer.py`, `onroad_dm_score.py`, `onroad_bright_video.py`, `path_markers.py`, `camera_color.py`, `appearance_owner.py`, `appearance_preferences.py`, `onroad_map.py`, `navigation_state.py`). Tests: `…/tests/`. |
| StarPort (Android Auto projection, HUD) | `openpilot/starpilot/system/starport/` (`daemon.py`, `session.py`, `supervisor.py`, `auto_connect.py`, `usb_accessory.py`, `bluez_phone.py`, `head_unit_fixes.py`, `projection_onroad.py`, `projection_layout.py`, `projection_menu.py`, `projection_places.py`, `frame_source.py`, `encoder.py`, `hw_encoder.py`, `hud_status.py`, `hud_symbols.py`, `fuel.py`, `nav_status.py`, `media_audio.py`, `settings.py`). Tests: `…/tests/`. |
| Navigation | `openpilot/starpilot/navigation/` (`runtime.py`, `owner.py`, `route_engine.py`, `guidance_hold.py`, `mapbox_budget.py`, `google_places.py`, `intent.py`). |
| Soloist (Spotify / phone audio) | `openpilot/starpilot/soloist/` (`client.py`, `now_playing.py`, `phone_audio.py`, `supervisor.py`, `bluealsa/`, `pulseaudio/`). |
| Galaxy settings app support | `openpilot/starpilot/galaxy/` (Vue UI on port 8082, `setting_descriptions.py`, `spotify_setup.py`, `starport_setup.py`, …). |
| Software updater | `openpilot/starpilot/software/` (`fast_update.py`, `update_sources.py`, …). |

**How to verify a claim about this repo**

- Branch relationships: `git merge-base --is-ancestor A B`; `git log --first-parent <branch>`.
- Owner vs upstream commits: `git log --author=terry --author=Claude --author=Ubuntu --since=2026-12-12 <branch>`, then filter out commits that came in through an upstream merge (see the caution above).
- A feature's code: `git show <branch>:<path>` or `git log --oneline <branch> -- <path>`.
- Tests for a file: the matching `tests/test_<name>.py`; run `./dev pytest <path> -q` (needs `./tools/op.sh setup`).
- Receipt state: `python3 tools/ci/check_prebuilt_receipt.py --revision <branch>`.
- Do not invent file paths, Param names or Galaxy labels; every one cited in this README exists in the tree at `accord-downhill-taps`.

**If asked to build a custom build for a user's own car**: start from the gate — if it is not a 10th-gen Accord Hybrid on the Bosch-A harness with openpilot longitudinal, the owner's features are inert by design and the user gets upstream `Honda-ATM-Testing` behaviour; say so. If it is that car, branch from `accord-downhill-taps`, remove what they do not want (features are grouped in the files above), keep the gates, refresh `prebuilt.json`, run the tests, and install via [Install on the comma](#install-on-the-comma).

---

*Built from the repository's own git history, code and docs on 2026-12-28. If you change the branches, update this file in the same pull request.*
