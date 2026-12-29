# comma4tweaks

**Custom comma four builds for a 10th-generation Honda Accord Hybrid** — Bosch-A radar harness, openpilot longitudinal, on top of the Biscuit-Labs fork of StarPilot.

This repository is the public backup of one owner's custom openpilot branches. It is written so that **both a person and an LLM** can read it and build their own comma 4 custom build from these branches.

---

## TL;DR — how this changes openpilot

A custom comma 4 build for a **2018–22 Honda Accord Hybrid** (classic Bosch-A radar harness, openpilot longitudinal), on top of Biscuit-Labs' StarPilot-based openpilot. Start from **`next-20261228`**, the main line. (`accord-downhill-taps` adds one undriven brake change and is not recommended.) Compared with upstream openpilot, the owner's branches change it like this:

**Driving — gas, brakes and following (Accord Hybrid on the Bosch-A harness)**

- **Drive with Load** — holds a steady, efficient gas in a speed band and glides at zero torque instead of hunting the set speed; learns the hybrid's lockup load; off until the flag file `/data/honda_drive_with_load` exists.
- **Steady throttle behind a radar lead** — one slow gas instead of pulsing between coast and push; a slowing lead cuts the gas; no push after a hold releases.
- **Calmer following** — chosen gaps 0.9 / 1.2 / 1.5 s at highway speed; coast first for a far, slower car; the chosen gap wins over the model's mild request.
- **Coast instead of a light brake** — a brake request the brakes can't give softly becomes a zero-torque coast; one short brake dip during a lane change on an empty road.
- **Downhill brake taps become a coast; shallow brakes ramp in** (`accord-downhill-taps` only; **never installed or driven, not recommended**: the ramp could soften real braking) — a brake request needs a real decel plan; −0.40 to −1.05 m/s² ramps in like the regen paddle.
- **Stop safety** — stops about 5 m behind a stopped lead; an 8 s standstill auto-resume window; creep braking so the hybrid doesn't crawl into the car ahead; queue move-up keeps the stop line; a stop latch.
- **Hard-braking lead fixes** — uses the nearer of the model's and the radar's forecast; plans from the real speed while braking; brake-onset relief fades behind an urgent lead; an emergency brake builds at 10 m/s³ at most when there is time to spare.
- **Traffic personality** — a fourth distance-button personality: shorter low-speed gap, gap filling, quicker gas.
- **Set speed matches the dash** — the Accord's wheel speed reads ~2.5 % high, so the selected speed is scaled (tuned to the owner's tires).
- **Cruise dead zone** — the planner asks for nothing inside the speed band (in both the StarPilot and upstream planners).

**Display and alerts**

- **Acceleration bar** (green up, red down, cyan for zero-torque glide), **confidence as a 0–100 number**, unitless distances and brighter camera video — on the comma screen and the Android Auto screen.
- **Stoplight timer**, **gap meter**, **"why the car is slowing" notes**, lead/stop numbers above the lead line.
- **Head-up display** shows openpilot's state (seconds behind the lead, `LKAS`, `Off`, `Stop`, or the note words), engine rpm and a `*` lockup sign instead of the route (13 characters, right-justified, at most one update a second).
- **Engine widget** on the comma screen and the Android Auto screen (default on): instantaneous mpg and the lockup cog on top, then bars for engine speed, engine power and battery power (assist, or charge/regen), each with its value written inside; it sits directly above the turn-by-turn card.
- **Hybrid battery diagnostics** — a read-only UDS logger (Mode 22 DIDs on the HV battery ECU and PCM, plus OBD Mode 01 PIDs) behind a narrow panda safety allowlist; logs to `/data/hybrid_uds/`.
- **Driver monitoring alerts 3× slower**, with an attentiveness score.
- **Turn card and route line held through short GPS gaps**; standstill flicker fixes; the C4 settings screen stays open while parked.

**StarPort (Android Auto projection)**

- **Honda Accord head-unit fixes** — phone-style setup, focus re-requests, soft USB replug, phone Class of Device, "Waiting for the car to show Android Auto" status, transport at nice 10.
- **Car-screen menu** for destination entry and settings; radar dots on the projected map; navigation field and GPS-gap fixes.

**Tooling**

- Parked HUD symbol test, hybrid CAN analysis tools, intersection log, hill-preview daemon (grade ahead from a ground map), declutch learning, read-only hybrid UDS logger (`hybrid_uds_logger.py`), power-split calculation (`power.py`).

Everything is gated to the car: a non-Accord Bosch-A Honda gets only a small subset of the fixes, and other cars behave like upstream. Almost everything is pure Python plus tests; the one exception is the hybrid UDS logger's narrow, read-only allowlist in the Honda panda safety table (`opendbc_repo/opendbc/safety/modes/honda.h`) and pandad's XCP TX channel (C++) — see [Do you need to compile?](#do-you-need-to-compile). Many features are marked *simulated only*; the code of `next-20261228` was installed on the owner's comma on 2026-12-29; the extra brake change on `accord-downhill-taps` has never been installed or driven.

---

## Contents

- [Read this first](#read-this-first)
- [Fork lineage](#fork-lineage)
- [Branch map](#branch-map)
- [The active branches](#the-active-branches)
- [History: checkpoints and side branches](#history-checkpoints-and-side-branches)
- [Build your own](#build-your-own)
  - [Do you need to compile?](#do-you-need-to-compile)
  - [Prerequisites](#prerequisites)
  - [Where the Accord / Bosch-A gate lives](#where-the-accord--bosch-a-gate-lives)
  - [Get the code](#get-the-code)
  - [Install on the comma](#install-on-the-comma)
  - [Building and the build receipt](#building-and-the-build-receipt)
  - [Testing](#testing)
  - [Safety checklist](#safety-checklist)
  - [Recipe: create your own branch](#recipe-create-your-own-branch)
  - [Pulling in the owner's changes](#pulling-in-the-owners-changes)
  - [Pitfalls](#pitfalls)
  - [Quick reference](#quick-reference)
- [Glossary](#glossary)
- [For an LLM working in this repository](#for-an-llm-working-in-this-repository)

---

## Read this first

- **What it is.** Eighteen branches of custom work on top of [`Biscuit-Labs/openpilot`](https://github.com/Biscuit-Labs/openpilot) (branch `Honda-ATM-Testing`), mostly tuning for one car: a 2018–22 Honda Accord Hybrid on the classic Bosch-A radar harness with openpilot longitudinal. Most features are gated to that car; a few apply to any verified Bosch-A Honda; everything else behaves like upstream.
- **What it is not.** A supported release, or affiliated with comma.ai, StarPilot or Biscuit-Labs. It was tuned on one car to one driver's taste; many features are marked *simulated only*, the code of `next-20261228` was installed on the owner's comma on 2026-12-29; the extra brake change on `accord-downhill-taps` has never been installed or driven. You are the driver: openpilot is a Level 2 driver-assistance system and you stay responsible for the car.
- **What changed.** Mostly pure Python plus tests, Param keys in `openpilot/common/params_keys.h`, and the adapted-file pin in `openpilot/starpilot/longitudinal/upstream/provenance.json`. Nothing under `panda/`; the one safety change is a read-only UDS allowlist in `opendbc_repo/opendbc/safety/modes/honda.h` (with `openpilot/selfdrive/pandad/xcp_tx_channel.h`, C++) for the hybrid UDS logger — see [Safety code](#building-and-the-build-receipt).
- **Where the code is.** The default branch `main` holds only `LICENSE` and this README. The code is in the branches — start with `next-20261228`. `accord-downhill-taps` is the same code plus one undriven brake change; do not install it.
- **Commit IDs differ.** Before publishing, the owner's commit e-mails — and the `Claude <noreply@anthropic.com>` author on some upstream commits — were rewritten to `terry@localhost`. Almost every commit after 2026-10-28 therefore has a different hash here, upstream ones included; only the first 99 commits (2026-10-17 → 10-28) keep their upstream hashes. **Identify commits by branch, date, subject and path — never by a SHA copied from somewhere else.**

---

## Fork lineage

```
commaai/openpilot                    upstream openpilot (0.11.x)
        └── StarPilot                StarPilotHQ/StarPilot — "StarPilot 7.0 / Domathon"
                └── Biscuit-Labs/openpilot   Honda-focused fork: Honda-ATM-Testing, XCP radar, Night Star EPS
                        └── spotmaxdog/comma4tweaks   THIS REPO — the owner's branches
```

- **commaai/openpilot** — upstream. `upstream-sync.json` pins the commaai baseline commit (`ad4c9cdf1857034bb06c12e4b0cfba093e6ae3d6`) and each vendored folder (`opendbc_repo`, `panda`, `msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `tinygrad_repo`, `mapd_repo`, `jetlink_repo`).
- **StarPilot** (`StarPilotHQ/StarPilot`) — community fork family for comma 3 / 3X / 4. `RELEASES.md` calls it StarPilot 7.0 "Domathon" development with the openpilot 0.11.x rebase still in progress. Adds StarPort (Android Auto projection), Galaxy (browser companion, port 8082), Soloist (Spotify / phone audio), navigation, Enhanced Stops, custom controllers and models, JetLink.
- **Biscuit-Labs/openpilot** — a Honda-focused fork of StarPilot. Its history starts at a snapshot commit (2026-10-17, "StarPilot 7.0 snapshot: SecretGoodStarPilot @ 89430a70da"). It adds the Night Star Honda EPS lateral stack, the Honda-ATM work, the Bosch-A XCP radar pipeline (Galaxy → Vehicle Settings → "Set up XCP automatically" / "Lock XCP (back to stock)", parked only), and a separate `Honda-PTM-*` release line (`docs/BRANCH_WORKFLOW.md`). **`Honda-ATM-Testing`** is its Honda integration branch and the base of everything here. Upstream install: Custom Software → `installer.comma.ai/Biscuit-Labs/Honda-ATM-Testing`.
- **spotmaxdog/comma4tweaks** — this repository: about 122 owner commits (2026-12-12 → 2026-12-29; authors `terry`, `Ubuntu`, `Claude`, e-mail `terry@localhost`) on top of `Honda-ATM-Testing`, with upstream merged in several times. Upstream PRs by `EdwardApollo`, `trung791997`, `JamesL787`, `Peter Nguyen`, `RiskyBiscuit-arc` — and by `Claude` (e.g. the upstream "Honda XCP Anchor-Only" commits of 2026-12-21, which also show as `Claude <terry@localhost>` here) — came in through merges and are **not** the owner's work.

---

## Branch map

Newest and most useful first. "Build from it?" is the short answer; details follow.

| Branch | Tip date | Status | Base | What it is | Build from it? |
| --- | --- | --- | --- | --- | --- |
| **`accord-downhill-taps`** | 2026-12-29 | experimental — never driven | `next-20261228` + 1 commit | The same as `next-20261228` plus the downhill brake-tap / shallow brake ramp change. Never installed or driven; the ramp was later removed because it could soften real braking. | **No** — use `next-20261228`. |
| **`next-20261228`** | 2026-12-29 | **active — main line** | upstream `Honda-ATM-Testing` + merges up to 2026-12-27 | The main Accord line: Drive with Load, lead hold, stop safety, Traffic personality, UI widgets, engine widget, HUD, StarPort fixes, hybrid UDS logger. | **Yes — recommended.** |
| `next-20261227-noclose` | 2026-12-27 | checkpoint | `next-20261227` − close-up | Accord work + Traffic + FarCoast, without the Dec 28 changes. | Only for the pre-Dec-28 state. |
| `next-20261227` | 2026-12-27 | superseded | `nav-hold-20261227` | First Traffic + FarCoast, plus a dropped "close up to the gap" experiment. | No — use `noclose` or newer. |
| `nav-hold-20261227` | 2026-12-27 | checkpoint | `hud-mpg-20261227` | Turn card / route line held through GPS gaps; HUD fitted to 13 characters. | No — history. |
| `hud-mpg-20261227` | 2026-12-27 | checkpoint | `merge-testing-3b1bb549` | First HUD mpg readout from the car's fuel counter; parked HUD symbol test. | No — history. |
| `merge-testing-3b1bb549` | 2026-12-27 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-24 + Accord work | First big checkpoint of the main line. | No — reference patch set. |
| `braking-review-fixes` | 2026-12-24 | WIP, abandoned | `braking-steady-hold` + 4 | Two kept fixes and two unfinished "wip finding" experiments. | No. |
| `braking-steady-hold` | 2026-12-24 | merged | `merge-testing-d9e36de0` + 8 | Braking and lead-follow fixes; steady throttle behind a lead. | No — already in the active branches. |
| `merge-testing-d9e36de0` | 2026-12-22 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-21 + work to 12-22 | The "before" picture: first working form of Drive with Load, stop safety, UI widgets, StarPort fixes. | No — reference. |
| `merge-upstream-225165aa` | 2026-12-20 | checkpoint | upstream `Honda-ATM-Angle-v3only-xcp-radar` 2026-12-18 | The same features re-merged onto the XCP-radar branch. | No — history. |
| `aa-onroad-port` | 2026-12-16 | checkpoint | `stoplight-timer` | Accel bar and confidence number on the large (Android Auto) profile; radar dots. | No — history. |
| `stoplight-timer` | 2026-12-16 | checkpoint | `onroad-accel-bar` | Stoplight count-up timer refinements. | No — history. |
| `onroad-accel-bar` | 2026-12-15 | checkpoint | `starport-aa-fixes` | Compact-screen accel bar, confidence number, unitless distances, brighter video; Bluetooth phone-class fix. | No — history. |
| `starport-aa-fixes` | 2026-12-15 | checkpoint | `dwl-integrate` | First StarPort Honda head-unit ("tva") fixes; waiting-for-focus status; soft USB replug. | No — history. |
| `dwl-integrate` | 2026-12-14 | checkpoint | `drive-with-load` + upstream merge | Drive with Load + stop safety merged with upstream; DWL renamed to its own namespace. | No — history. |
| `drive-with-load` | 2026-12-14 | checkpoint | upstream `Honda-ATM-Testing` 2026-12-11 | The original Drive with Load, stop-safety P1/P2, 8 s resume window, CAN analysis tools. | No — history. |
| `Honda-ATM-Angle-v3only-xcp-radar` | 2026-12-11 | frozen upstream snapshot | upstream branch of the same name | An older upstream branch copy; **zero owner commits**; upstream retired it into `Honda-ATM-Testing`. | **No** — ignore. |
| tag `dom-a4e552c7a3-sync` | — | sync marker | — | "Dom a4e552c7a3 synced into Honda-PTM-Testing via #28". | No. |

The owner's branches are **one mostly linear chain** (each is an ancestor of the next unless noted):

```
drive-with-load (12-14) → dwl-integrate (12-14) → starport-aa-fixes (12-15) → onroad-accel-bar (12-15)
  → stoplight-timer (12-16) → aa-onroad-port (12-16) → merge-upstream-225165aa (12-20) → merge-testing-d9e36de0 (12-22)
       └── braking-steady-hold (12-24) → braking-review-fixes (12-24, 2 of 4 kept)   [merged into the main line 12-24]
  → merge-testing-3b1bb549 (12-27) → hud-mpg-20261227 (12-27) → nav-hold-20261227 (12-27)
  → next-20261227 (12-27) → next-20261227-noclose (12-27) → next-20261228 (12-29) → accord-downhill-taps (12-29)  ← tip
```

---

## The active branches

### `accord-downhill-taps` — one undriven brake change (not recommended)

`next-20261228` plus one commit: *"Accord: downhill brake taps are a coast, and shallow brake requests ramp in like the regen paddle"* (2026-12-28). **Never installed on the owner's comma and never driven.**

> **Warning.** This branch still contains the shallow brake ramp described below. The owner later removed that ramp from their own working copy, because it could make a real brake softer when an eased brake deepened again (up to 0.59 m/s² softer, for up to 1.5 s). That removal is not published here. Use [`next-20261228`](#next-20261228--the-main-accord-line), which never had the ramp.

- **Downhill brake taps become a coast.** A brake request used to add the brake bit, brake lights, a 1.5 s hold and a release gas ramp for the same decel the coast already gives — and on a descent the hill term alone was tripping it. Now the brake edge starts only when the planner asks for at least **0.02 m/s²** of decel (`BOSCH_A_BRAKE_PLAN_MIN`, `BoschABrakeEdge(plan_min=…)` in `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py`). Accord only; other Bosch-A cars keep the old rule.
- **Shallow brake requests ramp in like the regen paddle.** For a new brake onset with a request between **−1.05 and −0.40 m/s²** (above 3 m/s, not stopping, not a hard lead), `ShallowBrakeRamp` starts at `max(request, −0.45)` and ramps at **0.6 m/s²/s** toward the request; deeper, urgent or low-speed requests pass through in full. It only shapes `ACCEL_COMMAND` on the Accord.

**Files and tests:** `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py` and `opendbc_repo/opendbc/car/honda/tests/test_bosch_longitudinal.py`, `test_bosch_coast.py`, `test_bosch_joint_hold.py`. No new Params keys.

**How to use:** for reading only. Do not install it, and do not cherry-pick the commit as it stands. Inert on a non-Accord Bosch-A Honda.

**The 13 commits newest on both active branches** (2026-12-28 17:23 → 2026-12-29 07:57) are described once, under [`next-20261228`](#next-20261228--the-main-accord-line) below: the HUD engine speed and gear with a one-update-a-second cadence, the engine widget with its power split, and the read-only hybrid UDS logger with its panda safety allowlist.

---

### `next-20261228` — the main Accord line

The owner's daily-driver Accord Hybrid line as of 2026-12-29: upstream `Honda-ATM-Testing` (base tip 2026-12-24), upstream merged several times — ending with upstream's 2026-12-27 tip (PR #405: Accord angle mode, Quicker Unwind, XCP radar lead gate, card control settings, AOL late-source hold, Galaxy drives, XCP fixes) — plus about 122 owner commits (2026-12-12 → 2026-12-29).

**Car gate.** Most features need a **10th-gen Accord Hybrid on the classic Bosch-A radar harness with openpilot longitudinal** (`accord_bosch_a` / `bosch_a_accord_hybrid`, built on `bosch_a_harness`). A few apply to **any verified Bosch-A Honda with radar** (`long_tuning_active`): HighwayFollow, Set Speed Assist in bends, HardLeadPaths, BrakingStartSpeed, StoppedLeadShift, the 5 m stop gap, the Stock Brake Feel fixes. Everything else is upstream.

**Driving (Accord Hybrid)**

- **Drive with Load** (`opendbc_repo/opendbc/car/honda/bosch_dwl.py`) — holds a steady, efficient gas in a speed band and glides at zero torque (`GLIDE_GAS` 20) instead of chasing the set speed; recovers below the band; brakes only past **+10 %** over the set speed. Highway band **−5/+3 mph** (owner: slower would hold up traffic), optional wide; city band below a 55 mph set. Learns the hybrid's declutch load (`/data/honda_declutch_map.json`). **Off unless `/data/honda_drive_with_load` exists** (first word `narrow` / `wide` / `city`). `HighwayThrottle` / `CityHold` (from 25 mph) hold a steady gas with trim, grade and map-ahead terms, capped by the kickout-gas table (highway) or `CITY_MAX_GAS` 330 (city).
- **Cruise dead zone** (`cruise_deadband.py`, `bosch_dwl.deadband_cruise_request`) — the planner asks for nothing inside the band; small seek below it, gentle regen-only trim above; stands aside when a curve, speed limit or navigation ceiling lowers cruise. Wired into both planners.
- **Plan-source gating** (`drive_with_load_caller.py`, `card.py`) — the controller is told each frame what kind of plan is running (`cruise`, `cruise_shaped`, `cruise_stop`, `lead0`/`lead1`, `e2e`), plus closing radar leads, the driver's chosen gap, traffic, road-clear/empty and hill preview. Unknown is always the stock path.
- **Steady throttle behind a radar lead** (`bosch_lead_hold.py`) — one slow gas holds speed and gap from 21 mph instead of pulsing between coast and push; still-foot hysteresis; lets go for a plan under −0.06, TTC < 15 s, gap < 1.2 s, lead braking, or a missing lead; capped by Drive with Load's load cap; `hold_over` keeps the gas off after a hold releases. CALM by default (a full close-up variant is off).
- **Chosen gap** (`chosen_gap.py`) — distance-button following times **0.9 / 1.2 / 1.5 s** at highway speed, blended with the planner's own time below 35 mph.
- **Lead-following coast band and first-touch ramp** (`bosch_dwl.update_lead_follow`) — zero-torque glide from −0.30 up to 0.15, gas above; brake only below −0.30; a brake out of the coast ramps in over 0.5 s; skipped for a hard-braking radar lead (`aLeadK <= -1.5`, closing > 0.5 m/s).
- **Coast instead of a light brake** (`bosch_mild_brake.py`) — a light e2e request on a clear road becomes a coast, down to about −0.20 (`ALWAYS_BRAKE`); anything deeper brakes. `bosch_lane_change_dip.py`: one short dip per lane change on an empty road above 24 m/s. **Both simulated only.**
- **Brake-onset relief fades behind an urgent radar lead** (`brake_onset.py`, `LeadReliefFade`) — fades out as TTC drops 6→4 s or the lead brakes harder.
- **Set speed matches the dash** (`set_speed.py`) — wheel speed reads ~2.5 % high on the Accord, so the selected speed is scaled by **1.025** (owner's tires; ceilings are not raised).
- **Upstream planner subclass** (`openpilot/starpilot/longitudinal/bosch_a_upstream.py`) — used when `UseStarPilotLongitudinalPlanner = 0`. Adds: DWL dead zone and set-speed correction; start-speed floor for the hybrid crawl; `BrakingStartSpeed` (plan from the real speed while braking); `StoppedLeadShift` (take back the 0.6 m stopped-lead shift behind a hard-braking lead); **Set Speed Assist kept in moderate bends** (1.5–2.0 m/s²); **HighwayFollow** — 0.9 / 1.2 / 1.5 s behind a steady radar lead at highway speed (owner's choice 2026-12-27), blending 35→65 mph, restored while a lead brakes; **FarCoast** — coast first for a far, slower car (hybrid Accord only, never in normal following); `HardLeadPaths` (nearer of model and radar forecast). `upstream/planner.py` and `upstream/mpc.py` are adapted copies pinned in `upstream/provenance.json`; the stopped-lead shift is the one small direct hook (2026-12-21, pin updated in the same commit).
- **Stock Brake Feel fixes** (`honda_bosch_a_long.py`) — a standing radar lead counts as a stop need only when the camera's matched lead is also slow; an emergency latch builds the brake at most **10 m/s³** when there is time to spare.
- **Stop safety** — stop about **5 m** behind a stopped lead (`STOP_GAP_TARGET_M`); low-passed hold release; vision-lead hold; stop latch; hybrid creep braking (creep feedforward, `CreepApproachGate` armed while engaged); **8 s standstill auto-resume window** (`bosch_resume_window.py`: after a true standstill the car may pull away by itself only within 8 s, then it holds and shows `resumeRequired`; a launch called off at rest does not restart the window).
- **Enhanced Stop** (`enhanced_stop.py`, `upstream/force_stop_port.py`) — a light stop is believed only while the model itself plans to slow; queue move-up keeps the stop line and stops 1.5 m before it; a model-path sign approach brakes under the openpilot planner too.
- **Grade preview** (`hill_previewd.py`, `openpilot/starpilot/car/honda/hill_map.py`, `opendbc_repo/opendbc/car/honda/hill_preview.py`) — reads USGS 1/3 arc-second heights along the path and writes the grade ahead to `/dev/shm/honda_hill_preview`; off unless `/data/honda_hill_preview` and `/data/hill_map` exist. **Simulated only.**
- **Traffic personality** (`traffic_personality.py`, `traffic_driving.py`) — a fourth distance-button personality on the upstream planner, SafeMode off: short press cycles Relaxed → Standard → Aggressive → Traffic; long press toggles it. Shorter low-speed gap (0.75 s under 35 mph), gap fill behind a steady lead, quicker gas following. Memory only (restart returns to Aggressive). **Simulated only.**

**Screen and HUD**

- **Compact UI toggles (all default on):** `AccelBarWidget` "Acceleration bar" (green up, red down, **cyan for zero-torque glide**), `ConfidenceNumber` "Confidence as number" (0–100, colour-shaded), `DistanceNumbers` "Distance numbers (no units)", `BrightVideo` "Brighter driving video". Also on the large / Android Auto profile; radar dots when the layout's `radarPoints` is on.
- **Gap meter and slowdown notes** — `GapMeter` "Seconds behind the car ahead", `SlowdownNotes` "Why the car is slowing" ('Car ahead', 'Stop ahead', 'Curve', 'Speed limit', 'Set speed', 'Slowing').
- **Stoplight timer** (`StoplightTimer`, default on) — display-only M:SS count-up while stopped at a light or stop sign; amber after 30 s, red after 90 s; latched for the standstill.
- **Driver monitoring 3× slower, with an attentiveness score** (`monitoring_sensitivity.py`, `TIMEOUT_SCALE` 3.0; `onroad_dm_score.py`). This makes driver monitoring more lenient — deliberate, owner-chosen.
- **Lead and stop numbers** above the lead line and beside the stop line, drawn last.
- **Standstill flicker fixes** (`standstill.py`, `looks_stopped()` under 0.1 m/s for displays only; the C4 settings screen stays open while parked).
- **Turn card and route line held through short GPS gaps** (`guidance_hold.py`, up to 20 s; dropped 25 m past the turn).
- **Head-up display** (`hud_status.py`, `hud_symbols.py`, `fuel.py`) — the car's head unit turn-by-turn channel carries driving status instead of the route, **13 characters, right-justified**: the state in the first 4 columns (seconds alone while following, `1.2s` / `0.5s`; blank on the open road; `LKAS`, `Off`, `Stop`; the note words `Slow for car`, `Slowing`, `Stopping`, `Gas override`, `Paused` take the whole line), the mpg's place left empty (mpg moved to the engine widget), **engine rpm** right-aligned in 4 (nearest 10, capped at 9990) from `carState.engineRpm`, and `*` while the hybrid's lockup clutch is closed (0.5 s settle). Non-breaking spaces hold the empty places so the numbers do not move. `nav_status.py` sends at most one navigation update per channel interval (1 s on the Honda) — a changed line brings the distance along, otherwise the distance goes alone — which is the fix for the route-51 HUD flood (the old code sent four messages per 0.25 s text change). Parked symbol test: while `/data/honda_hud_symbols` exists and the car is in Park, the HUD steps through every symbol once.
- **Engine widget** (`onroad_engine_info.py`, `power.py`, `onroad_customization.py`, `projection_layout.py`) — an optional on-road widget, default on, large **340 × 190** at (1230, 155) directly above the turn-by-turn card (10 px gap, same stack on the Android Auto layout); compact 150 × 50. Top line: instantaneous mpg plus the lockup indicator — a green cog when the clutch is closed (direct drive), nothing on kickdown, `ENGINE OFF`, or a dash. Three bars with the value written inside each: **engine speed** (0–6000 rpm, purple, `2380 rpm`), **engine power** (0–60 kW, orange, `24 kW`) and **battery power** (blue right of centre when assisting, green left when charging or regening, `+8 kW` / `-6 kW` / `0 kW`). Customization document version 25; saved layouts at the old 116 px or 150 px stack heights re-stack automatically.
- **Power split from CAN** (`openpilot/starpilot/system/starport/power.py`) — display only, no OBD needed: wheel power from axle torque **T130** (0x130 bus 1, bytes 0–1, Nm) × 3.00 N/Nm × speed; engine power from the **0x324** trip fuel counter (0.1 mL a count) × 0.36 L/h per count/s × 2.9 kW per L/h (about 31 % efficiency); battery power = wheel − engine. Checked against the owner's route 51: +61 kW and −53 kW peaks at the wheels, an EV launch with the engine at 0, and a locked cruise with the engine charging.
- **Hybrid UDS logger** (`openpilot/starpilot/car/honda/hybrid_uds_logger.py`, `xcp_tx_channel.py`, `openpilot/selfdrive/pandad/xcp_tx_channel.h`, `opendbc_repo/opendbc/safety/modes/honda.h`) — a managed process (`hybrid_uds`) on Honda Bosch cars while on-road, **read-only**: polls a DID table on bus 1 through the local XCP/UDS TX channel (pandad now accepts four more addresses besides the XCP CTO), reassembles ISO-TP replies from raw `can` events and writes one JSON line per poll (raw hex + decoded values) to `/data/hybrid_uds/hybrid-<date>.jsonl`, keeping the newest 30 files. Jobs: Mode 22 reads of HV battery ECU DIDs (`0x202A` SOC / current / voltage, `0x2028` cell voltages, `0x202C` temperatures, `0x2012` / `0x2010` / `0x2001` power, current and generator speed, PCM `0x26xx` blocks logged raw) and OBD Mode 01 single PIDs (`0x5B` SOC, `0x9A` HV voltage / current, RPM, torques, temperatures …) functionally on `0x18DB33F1`. The default `auto` addressing mode cycles functional `0x18DB33F1` / `0x18DBEFF1` / physical per ECU and sticks to the path that last answered. **Why functional:** route 55 got zero replies on physical addresses while driving — the comma's OBD-C port shares a CAN controller with the camera bus, and the OBD multiplexer returns to the camera bus after openpilot's start-up fingerprint window (the PCM only answered during it, and answered a functional Mode 22 read on `0x18DB33F1`). Config `/data/hybrid_uds/config.json` (optional); an empty `/data/hybrid_uds/disabled` file or `"enabled": false` turns it off. **Panda safety:** a narrow allowlist on bus 1 for `0x18DA01F1` (HV battery ECU), `0x18DA0EF1` (PCM), `0x18DB33F1` and `0x18DBEFF1` — only Mode 22 single-frame reads (`03 22 …`), OBD Mode 01 single-PID reads (`02 01 …`), ISO-TP flow control CTS (`30 …`) and exact tester present (`02 3E 80`) pass; session/security/routine control, writes and resets are rejected. Tests: `test_honda.py`, `test_xcp_tx_parse.cc`, `test_xcp_tx_channel.py`, `test_hybrid_uds_logger.py`.

**StarPort (Android Auto projection) and Galaxy**

- **Car-screen menu** (`projection_menu.py`) — a button on the Android Auto screen opens saved/recent places and an on-screen keyboard with Google/Mapbox suggestions; standing still it also shows the comma's settings pages. A real radar alert hides the menu but keeps typed text.
- **Honda Accord ("tva") head-unit fixes** (`head_unit_fixes.py`, `supervisor.py`, `auto_connect.py`, `bluez_phone.py`) — phone-style setup before asking for the screen, focus re-requests when the car answers 'native', soft USB replug, phone Class of Device, "Waiting for the car to show Android Auto" status, transport at nice 10. **Draft: not validated on the real head unit.**
- **Tools** — hybrid CAN analysis (`openpilot/starpilot/car/honda/hybrid_analysis/`), a parked intersection log, the parked HUD symbol test.

**Settings and switches**

| Setting | Where | Default |
| --- | --- | --- |
| `AccelBarWidget`, `ConfidenceNumber`, `DistanceNumbers`, `BrightVideo`, `StoplightTimer`, `GapMeter`, `SlowdownNotes` | `params_keys.h` / Appearance settings | on |
| `UseStarPilotLongitudinalPlanner` | Params | 1 = StarPilot planner; **0 = upstream planner** (Traffic, FarCoast, HighwayFollow) |
| `/data/honda_drive_with_load` | flag file | absent = Drive with Load off; word `narrow` / `wide` / `city` |
| `/data/honda_declutch_map.json` | learned file | written by `DeclutchLearner` |
| `/data/honda_hill_preview` + `/data/hill_map/` | flag + tiles | hill preview off without both |
| `/data/honda_hud_symbols` | flag file | parked HUD symbol test; removed when done |
| Engine widget (`engine_info`) | Appearance / layout settings | on; large 340 × 190, compact 150 × 50 |
| `/data/hybrid_uds/` | config dir | absent = hybrid UDS logger on with default DIDs; empty `disabled` file or `"enabled": false` = off |
| `honda_tva_phone_services` / `usb_soft_replug` | StarPort config | `true` / `auto` |
| SafeMode | Galaxy | must be off for the Traffic button |

**Caveats**

- **Stale native Params library.** The committed `libparams_c.so` does not contain the seven owner appearance keys; the owner's code reads/writes those Param files directly (`appearance_preferences.read_visibility`, `saved_document.commit_exact`). If you add a key and use `Params.get/put`, rebuild `libparams_c.so` (`./build --params`) and commit it.
- **Stale build receipt on every owner branch.** On the active branches the last refresh was an upstream merge on 2026-12-26; older branches were refreshed 2026-12-11 → 12-24; owner commits after the refresh changed protected files. Refresh on yours; a stale receipt is slower, never unsafe.
- **Simulated-only features.** Most Drive with Load, lead-hold, far-coast, hill-preview, mild-brake, lane-change-dip, Traffic and stop-gap logic says *simulated only / replayed only* in the commit messages. The extra brake change on `accord-downhill-taps` has never been installed or driven.
- **Safety and C++ change, no binaries committed.** The 2026-12-28/29 hybrid UDS commits edit `opendbc_repo/opendbc/safety/modes/honda.h` (panda safety) and `openpilot/selfdrive/pandad/xcp_tx_channel.h` (pandad C++). The binaries are **not** committed on these branches; on the owner's comma only the two affected targets were built, with SCons on the device: `openpilot/selfdrive/pandad/pandad` and `panda/board/obj/panda_h7.bin.signed`. A fresh clone on a comma or a laptop build needs a full build before the logger can send anything — and a safety change means taking on the full safety qualification (`docs/SAFETY.md`).
- **Owner-specific numbers.** The 1.025 set-speed factor is for the owner's tires; the HUD width and texts fit a 2018 Accord; mpg is not compared with the dash; the `*` lockup sign is unverified; the power split uses a 0.333 m wheel radius, 3.00 N/Nm and an estimated 2.9 kW per L/h (about 31 % efficiency); the engine widget's 0–60 kW full bar matches the 61 kW peak seen on route 51.
- **Upstream code inside the branch** (angle mode, `HondaEpsQuickUnwind`, XCP/radar lead gate, card control settings, AOL late source hold, Galaxy drives) came through upstream merges.
- **Test reports in the newest commits:** `test_honda` 974 passed and MISRA passed; 55 hybrid UDS logger tests; an earlier version of the engine widget (before its bars) passed 240 related tests on the laptop and 99 on the comma; those counts do not cover the newest widget commits. The full suite last ran on 2026-12-28: 23,019 passed with one known pre-existing failure (`test_control_cycle_timing`) and 17 `projection_menu` AF_UNIX path-length errors that pass with a short results path.

**How to build from it:** branch from it; or cherry-pick the owner commits (author `terry`/`Ubuntu`/`Claude`, 2026-12-12 → 2026-12-29) onto a newer upstream `Honda-ATM-Testing`, taking the opendbc files first (`bosch_longitudinal.py`, `bosch_dwl.py`, `bosch_lead_hold.py`, `bosch_mild_brake.py`, `bosch_lane_change_dip.py`, `bosch_resume_window.py`, `bosch_creep_approach.py`, `bosch_low_speed_brake.py`, `brake_onset.py`, `set_speed.py`, `hill_preview.py`), then the planner files, then the card/selfdrived hooks, Params, and UI/StarPort. Run the tests listed in the [LLM file map](#for-an-llm-working-in-this-repository) and create the `/data` flag files you want.

---

## History: checkpoints and side branches

Every one is an ancestor of the active branches (or a side line whose kept parts are in them). They are for reading how a feature was first written, reproducing a past state, or cherry-picking onto an older base — **not build targets**.

- **`next-20261227-noclose`** — `next-20261227` minus the "close up to the chosen gap" experiment; the clean "Accord + Traffic + FarCoast" snapshot, five commits below `next-20261228`. Use only for the pre-Dec-28 state.
- **`next-20261227`** — first Traffic personality and FarCoast; a close-up experiment in the steady lead hold (aim up to 1 mph over the lead's speed) that was dropped in `noclose`; review fixes (FarCoast off in normal following, turn card ends 25 m past the turn, Safe Mode ends Traffic). *Simulated only.*
- **`nav-hold-20261227`** — GPS-gap hold for the turn card and route line; HUD fitted to 13 characters; gas-pump glyph for mpg, bolt for EV; nine-glyph symbol test. The hold and the 13-character fit survived; the pump glyph was dropped later and the bolt and NBSP padding survived.
- **`hud-mpg-20261227`** — first HUD mpg (`Car 1.2s 42 mpg`), `*` lockup sign, NBSP placeholder, parked symbol test. US units only; fuel scale assumed.
- **`merge-testing-3b1bb549`** — first big checkpoint of the combined line: everything up to 2026-12-27 midday (180 files). `git diff <upstream>..merge-testing-3b1bb549` is the Accord work as of then.
- **`braking-steady-hold`** — the response to a 2026-12-22 drive: hard-braking lead uses the nearer forecast; plan from real speed while braking; no 0.6 m shift behind a braking lead; brake-onset relief fades; standing lead counts as a stop need; steady throttle behind a lead (`bosch_lead_hold.py`); load cap behind a lead. All in the active branches; *simulation/replay only*.
- **`braking-review-fixes`** — two kept fixes (standing lead must also stand for the camera; emergency brake builds at ≤10 m/s³) and two unfinished `wip finding` commits that were never merged. Ignore.
- **`merge-testing-d9e36de0`** — "the before picture": Drive with Load, stop safety, the upstream-planner subclass, the coast band, brake-onset relief, StarPort fixes, UI widgets in first working form (113 files over upstream 2026-12-21).
- **`merge-upstream-225165aa`** — the same features re-merged onto upstream `Honda-ATM-Angle-v3only-xcp-radar` (2026-12-18), plus "Alt-radar exclusion belongs to the Accord start-speed-floor gate, not `bosch_a_harness`".
- **`aa-onroad-port`** — accel bar and confidence number on the large profile; radar dots on the projection.
- **`stoplight-timer`** — the stoplight count-up timer (`onroad_light_stop_timer.py`, `StoplightTimer`).
- **`onroad-accel-bar`** — the four compact-screen toggles and the Bluetooth phone-class fix.
- **`starport-aa-fixes`** — first Honda tva StarPort fixes: phone-style setup, focus re-request, soft USB replug, waiting status. *Draft.*
- **`dwl-integrate`** — `drive-with-load` + upstream 2026-12-14; renamed `bosch_coast.py` → `bosch_dwl.py`.
- **`drive-with-load`** — the original Drive with Load, stop-safety P1/P2 (the hybrid crawled to ~3 ft behind a stopped car at a stoplight), 8 s resume window, CAN analysis tools.
- **`Honda-ATM-Angle-v3only-xcp-radar`** — a frozen local copy of an older upstream branch: the Bosch-A XCP radar work (`xcpd`, `XcpRadarLogger`, `XcpRadarAssist`, parked-only `enable_bosch_a_xcp.py`, firmware table). **No owner commits.** Upstream retired it into `Honda-ATM-Testing`. Its `README.md` is still the best XCP manual: **parked, ignition fully ON, Drive Mode Offroad; cycle ignition off ≥ 5 s after Lock XCP.**

---

## Build your own

Checked against the 2026-12-29 branches. Anything from general openpilot practice rather than this repo is marked **(not in this repo)**.

### Do you need to compile?

The fork ships a `prebuilt` marker and committed ARM64 binaries, so the comma does not compile on install: *"A Python-only change needs no rebuild. A change to native code needs the binaries rebuilt and committed in the same pull request."* (`docs/BRANCH_WORKFLOW.md`)

| Your change touches… | Device build? | What else |
| --- | --- | --- |
| Python under `openpilot/starpilot/ui/**`, `starpilot/galaxy/**`, `starpilot/software/**`, `system/ui/**`, `selfdrive/ui/**` | No | Refresh `prebuilt.json` (these paths are excluded from its hash; refreshing is always safe) |
| Python anywhere else (`opendbc_repo/opendbc/car/honda/*.py`, `starpilot/longitudinal/*.py`, …) | No | Refresh `prebuilt.json` as the **last commit**: `python3 openpilot/common/prebuilt_manifest.py .`, commit only `prebuilt.json` |
| `openpilot/common/params_keys.h` (new key) | **Partially**: `./build --params` rebuilds `libparams_c.so`; commit it | `python3 tools/laptop_device_build/validate_params_registry.py .` |
| C/C++/SCons, `panda/`, `opendbc_repo/opendbc/safety/`, `selfdrive/pandad/*.h`, `.capnp`, models | **Full build** (`./build`, laptop ARM64 container or on the comma) and commit the binaries | Refresh `prebuilt.json` after; never weaken safety code (`docs/SAFETY.md`). The 2026-12-28/29 hybrid UDS commits are in this row and their binaries are **not** committed |

The owner's own commits are pure Python plus tests and test data, the `params_keys.h` keys and the `provenance.json` pin — **except the 2026-12-28/29 hybrid UDS commits**, which change `opendbc_repo/opendbc/safety/modes/honda.h` (compiled into the panda firmware) and `openpilot/selfdrive/pandad/xcp_tx_channel.h` (pandad C++). Those need a full build: `./build --panda` for the safety firmware and `./build` for pandad (the owner did not run `./build`; they built just the `pandad` and `panda_h7.bin.signed` SCons targets on the comma). The other native files that differ on the active branches arrived through upstream merges.

### Prerequisites

- **Car:** Accord / Accord Hybrid 2018–22 (`CAR.HONDA_ACCORD`), **classic Bosch-A radar harness** (`36802-*`; not radarless, not CAN-FD, not Nidec), **openpilot longitudinal on** (`AlphaLongitudinalEnabled`). Some features exclude alt-radar Bosch-A cars.
- **Device:** comma four (`mici`) or comma 3X (`tizi`) on AGNOS; `launch_env.sh` pins `AGNOS_VERSION="20.8.3"` (Fast Update refuses a branch needing another OS). Python 3.12 (`.python-version` 3.12.13). SSH: user `comma`, port 22, enable in device settings and enter your GitHub username (`docs/how-to/connect-to-comma.md`). **Galaxy** (port 8082) for settings, updates, XCP setup, layout editing.
- **Laptop (tests only; builds only if you change native code):** Linux or macOS, `git`, `uv`, a C/C++ compiler; `tools/setup_dependencies.sh`, then `./tools/op.sh setup`. Node 24 for Galaxy JS tests; Go 1.25.1 for the map provider; Docker/Podman with ARM64 for a full device build (`scripts/laptop_device_build.sh doctor`).

### Where the Accord / Bosch-A gate lives

Put the same gate on anything you add:

| Gate | File — symbol | Checks |
| --- | --- | --- |
| Radar harness | `opendbc_repo/opendbc/car/honda/bosch_longitudinal.py` — `bosch_a_harness(cp)` | car in `VERIFIED_BOSCH_A_CARS`, radar available, not radarless, not CAN-FD |
| Accord + Bosch-A + openpilot longitudinal (**main gate**) | `openpilot/starpilot/longitudinal/cruise_deadband.py` — `accord_bosch_a(CP)` | brand honda, `CAR.HONDA_ACCORD`, openpilot longitudinal, `bosch_a_harness` |
| Accord + Bosch-A (+ hybrid) | `openpilot/starpilot/longitudinal/extension.py` — `bosch_a_accord`, `bosch_a_accord_hybrid` | as above, optionally `HondaFlags.HYBRID` |
| Any Bosch-A Honda with radar | `openpilot/starpilot/longitudinal/bosch_a_toggles.py` — `long_tuning_active(CP)` | the subset listed under [Car gate](#the-active-branches) |
| Settings visibility | `openpilot/starpilot/ui/feature_settings_owner.py` | a toggle appears only for the right car |
| Drive with Load | flag file `/data/honda_drive_with_load` (`read_drive_with_load` in `openpilot/starpilot/car/honda/longitudinal.py`) | not a Param; read at start |

In tests, `CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)` builds a Bosch-A Accord `CarParams` with no car (see `opendbc_repo/opendbc/car/honda/tests/test_bosch_longitudinal.py`).

### Get the code

```bash
# Upstream base
git clone --branch Honda-ATM-Testing --single-branch https://github.com/Biscuit-Labs/openpilot.git
cd openpilot && git checkout -b my-build

# The owner's main line (second remote)
git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
git fetch tweaks next-20261228
git checkout -b my-build tweaks/next-20261228
```

Dependencies (`opendbc_repo`, `panda`, `msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `tinygrad_repo`, `mapd_repo`, `jetlink_repo`) are **vendored folders, not submodules** — no `--recursive`, and never add a gitlink (the updater and `tools/vendor/check.py` reject it). `upstream-sync.json` pins each one. A single-branch clone is what the device installer does; add a branch later with `git remote set-branches --add origin <branch> && git fetch origin <branch>`.

### Install on the comma

**A. Fresh install — Custom Software.** On a device with no software (or after uninstalling openpilot), choose **Custom Software** and enter `<github-user>/<branch>`; the setup code rewrites that to `https://installer.comma.ai/<github-user>/<branch>`, downloads the installer and runs it. Examples: `installer.comma.ai/Biscuit-Labs/Honda-ATM-Testing`, or `installer.comma.ai/<your-github-username>/master` for your own fork of openpilot (`docs/how-to/turn-the-speed-blue.md`).

> **Repo name caveat.** The documented URL is a two-part `<user>/<branch>` path and every example is a repo named `openpilot`. This repo is named `comma4tweaks`, so the two-part URL is unverified for it — rename your fork to `openpilot`, or use the SSH route. (Some forks use a three-part `installer.comma.ai/<user>/<repo>/<branch>` URL; outside this repo, unverified.)

**B. Switch over SSH (already on a Biscuit-Labs build).**

```bash
ssh comma@<device-ip>
cd /data/openpilot
git remote set-branches origin <branch>
git fetch origin <branch>
git checkout -B <branch> origin/<branch>
sudo reboot
```

The device is a **single-branch** clone (upstream README; whether it is shallow is unverified), hence `set-branches`. `git checkout -B` resets a local branch of that name — use a fresh name if you have local commits. To install from **this** repo instead, add it as a second remote:

```bash
cd /data/openpilot
git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
git fetch tweaks <branch>
git checkout -B <branch> FETCH_HEAD
sudo reboot
```

Cycle the ignition (or reboot) after switching: several toggles are read once at car start (`AlphaHondaXcpRadarAssist`, `HondaBoschCoast`, `HondaMepsAngleMode`, the Drive with Load flag). On the 2026-12-29 tips, run `./build` on the comma after switching (or let the installer build): the hybrid UDS commits change panda safety and pandad C++, and no binaries for them are committed.

**C. Galaxy → Software & Updates.** Moves between commits of your installed branch, **parked only**. Fast Update fetches shallowly and checks `upstream-sync.json`, the AGNOS version, the `prebuilt` marker and the **build receipt**; when it cannot, the updater falls back to the full validated update. Rollback uses `refs/starpilot/previous`.

**D. From a laptop (not in this repo).** The only helper is `tools/scripts/devsync.py <device-ip> [--remote /data/openpilot] [-i key]` (rsyncs tracked files). The owner-style workflow needs none of it: Python-only changes are committed, pushed, and installed via A or B.

### Building and the build receipt

You need a build for: SCons C/C++ sources; panda firmware (`./build --panda`); cereal schemas (`./build --cereal`; fork messages only in the reserved structs of `openpilot/cereal/custom.capnp`, enforced by `tools/ci/schema_policy.py`); `params_keys.h` (`./build --params`); the map provider (`./build --mapd`, Go 1.25.1).

```bash
scripts/laptop_device_build.sh doctor      # what is missing
scripts/laptop_device_build.sh setup       # venv + ARM64 container + AGNOS sysroot (network)
./build 8                                  # complete device-target build
./build --params                           # only openpilot/common/libparams_c.so
scripts/laptop_device_build.sh verify-artifacts
```

A complete build runs SCons in a Linux/ARM64 container against a matching AGNOS sysroot (Cap'n Proto 1.0.1), validates artifacts and the Params registry, writes `prebuilt.json`, then touches `prebuilt`. Shortcut targets leave `prebuilt`/`prebuilt.json` alone. **On the comma** `./build` runs SCons natively (`scripts/native_device_build.sh`). The build never connects to a device or flashes firmware.

**The build receipt** — `openpilot/common/prebuilt_manifest.py` hashes every tracked file **except** `prebuilt`, `prebuilt.json`, `*.py` under `openpilot/system/ui/`, `selfdrive/ui/`, `starpilot/ui/`, `starpilot/software/`, `starpilot/galaxy/`, and Galaxy static assets. The rest (all other Python, `params_keys.h`, binaries, DBCs, capnp, models) is "protected". The receipt is `{"schema_version": 1, "protected_inventory_sha256": "…"}`.

```bash
python3 openpilot/common/prebuilt_manifest.py .                  # regenerate
git add prebuilt.json && git commit -m "Refresh prebuilt.json"   # last commit of the change
python3 tools/ci/check_prebuilt_receipt.py --revision HEAD       # the CI check
```

Do it as the **last commit** and again after every merge; resolve conflicts by regenerating, never by picking a side. The device compares the receipt with the target commit; if it does not match, Fast Update refuses and the full update runs — *"a stale receipt makes an update slower, never unsafe."* **The owner's branches carry a stale receipt**, so refresh on yours.

**Params.** Keys live in `openpilot/common/params_keys.h`; the Python `Params` class loads `libparams_c.so` and raises `UnknownKeyName` for a missing key. Rebuild with `./build --params`, run `python3 tools/laptop_device_build/validate_params_registry.py .`, commit both files. (The owner's seven appearance keys bypass this by reading/writing the Param file directly — `appearance_preferences.read_visibility`, `saved_document.commit_exact`; don't copy that unless you mean to.)

**Safety code.** Do not modify `opendbc_repo/opendbc/safety/` or `panda/` unless you take on full safety qualification (`docs/SAFETY.md`: no openpilot trademark, full safety suite must pass, including new coverage; non-compliance gets you banned from comma.ai servers). The owner's branches leave `panda/` alone; the **one** safety change is the 2026-12-28 read-only UDS allowlist in `opendbc_repo/opendbc/safety/modes/honda.h` for the hybrid UDS logger (four bus-1 addresses; only Mode 22 reads, OBD Mode 01 single-PID reads, ISO-TP flow control and exact tester present pass; everything else is rejected; `test_honda.py` covers allowed and rejected payloads). If you carry it, the full safety suite must pass and you take on that qualification; if you drop the `honda.h` hunk (and the pandad `xcp_tx_channel.h` change), the UDS logger cannot transmit and the rest of the branch is unaffected.

### Testing

Tests live beside the code: `opendbc_repo/opendbc/car/honda/tests/`, `openpilot/starpilot/longitudinal/tests/`, `openpilot/starpilot/car/honda/tests/`, `openpilot/starpilot/ui/tests/`, `openpilot/starpilot/system/starport/tests/`, `openpilot/starpilot/galaxy/tests/`, `opendbc_repo/opendbc/safety/tests/test_honda*.py`.

```bash
tools/setup_dependencies.sh     # one-time system prerequisites
./tools/op.sh setup             # isolated Python 3.12 venv
./test                          # focused pre-push checks
./test --full                   # full pre-deployment suite (add --download for recordings)
./dev pytest opendbc_repo/opendbc/car/honda/tests/test_bosch_longitudinal.py -q
scripts/lint/lint.sh            # static analysis
```

Most tests are pure Python with synthetic inputs and need no car; some need native libs, Node 24 or Go 1.25.1. Previews without a car: `./c4`, `./c3`, `./onroad <route>`, `./dev galaxy`, `openpilot/tools/replay/replay --demo`. Tests cannot prove road feel, XCP unlock or radar surveys — say how your change was checked (*static, replay or road*, `docs/BRANCH_WORKFLOW.md`) and what remains unverified (`docs/CONTRIBUTING.md`).

### Safety checklist

1. Read `docs/SAFETY.md` and `docs/LIMITATIONS.md`. openpilot is a Level 2 system; you stay responsible. Do not disable or nerf driver monitoring or the excessive-actuation checks (`openpilot/selfdrive/selfdrived/helpers.py`).
2. **Never install while driving.** Keep a known-good branch (upstream `Honda-ATM-Testing` or your last good build) to fall back to.
3. **Radar writes are parked-only** (XCP unlock/lock: Park, ignition fully ON, Drive Mode Offroad; never `--enable/--disable/--restore` while moving; cycle ignition off ≥ 5 s after Lock XCP).
4. Check Params before a drive; toggles read once at car start need an ignition cycle.
5. Debug safety code on replays (`docs/DEBUGGING_SAFETY.md`); one change at a time, with a test.

### Recipe: create your own branch

1. **Fork** `Biscuit-Labs/openpilot` (clean base) or push to any GitHub repo you own. Base: `Honda-ATM-Testing` (upstream) or `next-20261228` (**recommended for an Accord Hybrid**).
2. **Clone and branch:**
   ```bash
   git clone https://github.com/<you>/openpilot.git && cd openpilot
   git remote add upstream https://github.com/Biscuit-Labs/openpilot.git
   git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git
   git fetch upstream Honda-ATM-Testing
   git fetch tweaks next-20261228
   git checkout -b my-feature tweaks/next-20261228     # or upstream/Honda-ATM-Testing
   ```
3. **Change the right files** (file map at the bottom), keep the car gate, prefer a new module or a subclass over editing a pinned upstream file.
4. **Add tests** next to the code; run `./dev pytest <file>` then `./test`.
5. **Refresh the receipt and push:**
   ```bash
   # if native code or params_keys.h changed:
   ./build --params     # or --cereal / --panda / ./build 8
   python3 tools/laptop_device_build/validate_params_registry.py .
   git add openpilot/common/params_keys.h openpilot/common/libparams_c.so

   python3 openpilot/common/prebuilt_manifest.py .
   git add prebuilt.json && git commit -m "Refresh prebuilt.json"
   ```
   Then `python3 tools/ci/check_prebuilt_receipt.py --revision HEAD`, `git push -u origin my-feature`, and install (A or B).
6. **After merging your base later:** merge, re-run `prebuilt_manifest.py`, commit `prebuilt.json` again.

### Pulling in the owner's changes

- **Whole branch:** `git merge tweaks/next-20261228` brings every owner feature and the upstream merges it contains. Expect conflicts in `params_keys.h`, `appearance_owner.py` and the longitudinal files.
- **One feature:** find commits by date, subject and path — `git log --oneline tweaks/next-20261228 -- <path>`, or `git log --author=terry --author=Claude --author=Ubuntu --since=2026-12-12 tweaks/next-20261228` — then `git cherry-pick <commit>`. **Never cherry-pick by a SHA copied from this GitHub repo into another clone** (the e-mail rewrite changed the hashes).
- After any merge or cherry-pick: resolve `params_keys.h` by hand, rebuild `libparams_c.so` if you added keys, refresh `prebuilt.json`, run `./test`.

### Pitfalls

1. The device is a **single-branch clone** — `set-branches` before `fetch`; `git checkout -B` discards local commits on that name.
2. **Stale build receipt** — refresh as the last commit; regenerate on conflict.
3. **A Param key without a rebuilt `libparams_c.so` throws `UnknownKeyName`.**
4. Upstream merge commits saying "build receipt regenerated" are upstream authors' commits, not the owner's edits.
5. Python 3.12 only; use `./dev`'s own venv. AGNOS version must match `launch_env.sh`.
6. No submodules or gitlinks; `tools/vendor/sync.py <dep> <commit>` updates a vendored dependency.
7. Cereal edits outside `custom.capnp` fail `tools/ci/schema_policy.py`.
8. Some tests need Node 24, Go 1.25.1, a headless raylib backend, or recorded routes (`--full --download`).
9. Toggles read once at car start need an ignition cycle; never install while driving or write radar NVM while moving.
10. The newest tips change panda safety (`honda.h`) and pandad C++ without committed binaries: run `./build` on the device after installing, or the old binaries keep running and the hybrid UDS logger sends nothing.

### Quick reference

| Task | Command |
| --- | --- |
| Clone upstream branch | `git clone --branch Honda-ATM-Testing --single-branch https://github.com/Biscuit-Labs/openpilot.git` |
| Fetch the owner's branch | `git remote add tweaks https://github.com/spotmaxdog/comma4tweaks.git && git fetch tweaks next-20261228` |
| Validate vendored deps | `python3 tools/vendor/check.py --revision HEAD` |
| Focused / full tests | `./test` / `./test --full [--download]` |
| One test file | `./dev pytest <path> -q` |
| Rebuild Params lib / everything | `./build --params` / `./build [jobs]` |
| Check Params registry | `python3 tools/laptop_device_build/validate_params_registry.py .` |
| Refresh / validate receipt | `python3 openpilot/common/prebuilt_manifest.py .` / `python3 tools/ci/check_prebuilt_receipt.py --revision HEAD` |
| Install (repo named `openpilot`) | **Custom Software** → `installer.comma.ai/<github-user>/<branch>` |
| Switch branch over SSH | `cd /data/openpilot && git remote set-branches origin <b> && git fetch origin <b> && git checkout -B <b> origin/<b> && sudo reboot` |
| Desktop previews | `./c4`, `./c3`, `./onroad <route>`, `./dev galaxy` |
| XCP status (device, parked) | `python3 /data/openpilot/openpilot/starpilot/car/honda/enable_bosch_a_xcp.py --status` |

---

## Glossary

- **StarPilot** — community fork family (StarPilotHQ/StarPilot) adding Galaxy, StarPort, Soloist, navigation, Enhanced Stops, custom controllers and models.
- **Biscuit-Labs/openpilot** — Honda-focused StarPilot fork; `Honda-ATM-Testing` is its Honda integration branch.
- **XCP Radar Assist (Bosch-A)** — upstream toggle `AlphaHondaXcpRadarAssist`: `xcpd` reads the radar's internal target bank at 20 Hz over a read-only XCP session; one-time parked unlock via Galaxy (UDS DID `0xFD07`), revert via "Lock XCP".
- **Drive with Load** — the owner's Accord hybrid feature: capped powertrain load in a speed band with a zero-torque glide; flag file `/data/honda_drive_with_load`.
- **Build receipt** — `prebuilt.json` + the empty `prebuilt` marker; hash of the protected tree (`openpilot/common/prebuilt_manifest.py`), read by `fast_update.py`, checked by `tools/ci/check_prebuilt_receipt.py`.
- **StarPort** — projects the onroad UI to an Android Auto head unit (`openpilot/starpilot/system/starport/`).
- **Galaxy** — browser companion on port 8082 (`openpilot/starpilot/galaxy/`).
- **Soloist** — headless Spotify Connect player and phone Bluetooth audio (`openpilot/starpilot/soloist/`).
- **HUD** — the car's own windshield/instrument display, fed through the Android Auto turn-by-turn channel.

---

## For an LLM working in this repository

A checklist for an AI assistant asked to implement, port, review or explain a change here.

**Facts**

- `main` = `LICENSE` + this README. Code is in the branches; `next-20261228` is the branch to build from; `accord-downhill-taps` is one commit ahead with an undriven brake change that is not recommended. The owner's branches are one linear chain ([Branch map](#branch-map)).
- This repo is a backup of a clone of `Biscuit-Labs/openpilot`; commit e-mails were rewritten to `terry@localhost`, so **hashes here differ from upstream and from the original clone** (almost every commit after 2026-10-28). Identify commits by branch, date, subject and path.
- **Owner commits** = author `terry`, `Ubuntu` or `Claude` with e-mail `terry@localhost`, dates 2026-12-12 → 2026-12-29, **not** brought in by an upstream merge. The rewrite also turned 33 earlier upstream `Claude <noreply@anthropic.com>` commits and 10 upstream "Honda XCP Anchor-Only" commits (2026-12-21) into `Claude <terry@localhost>`, so author + date alone over-counts (132 on `accord-downhill-taps` instead of about 122: 114 main line + 8 braking side line). "Merge pull request #NNN …" and "Merge … (build receipt regenerated)" by upstream authors are upstream code.
- History is a snapshot import: Biscuit-Labs' root commit (2026-10-17) imports StarPilot 7.0; `upstream-sync.json` pins the commaai baseline `ad4c9cdf1857034bb06c12e4b0cfba093e6ae3d6` (not an object here). Do not rebase onto commaai history.
- `prebuilt.json` is stale on the owner's branches; `libparams_c.so` lacks the seven owner appearance keys (their code reads/writes the Param files directly).

**Rules**

1. Never edit `opendbc_repo/opendbc/safety/` or `panda/` for a feature (`docs/SAFETY.md`). The single exception already on the branches is the read-only UDS allowlist in `opendbc_repo/opendbc/safety/modes/honda.h` (four bus-1 addresses, Mode 22 / OBD Mode 01 single-PID reads, flow control and tester present only) — do not widen it.
2. Never weaken driver monitoring or the excessive-actuation checks (`openpilot/selfdrive/selfdrived/helpers.py`); if a change does (the owner's `monitoring_sensitivity.py` scales timeouts ×3 — deliberate), say so.
3. Gate new behaviour to the car (`accord_bosch_a`, `bosch_a_harness`, `bosch_a_accord_hybrid`, `long_tuning_active`); put vehicle policy in its own module, not a brand branch of a shared planner.
4. `openpilot/starpilot/longitudinal/upstream/planner.py` and `upstream/mpc.py` are adapted copies with sha256s pinned in `upstream/provenance.json` (checked by `test_planner_selection.py`). Prefer the subclass `bosch_a_upstream.py`; if you edit the pinned files directly, keep it minimal and update `provenance.json` in the same commit.
5. Cereal messages only in the reserved structs of `openpilot/cereal/custom.capnp` (`tools/ci/schema_policy.py`).
6. No submodules or gitlinks; dependencies are committed folders (`tools/vendor/check.py`).
7. Params: add the key to `openpilot/common/params_keys.h` **and** rebuild `libparams_c.so` (`./build --params`), or reading it throws `UnknownKeyName`. Without a rebuild, follow the owner's pattern (`params.get_param_path(key)` + `saved_document.commit_exact`).
8. Finish with the receipt: `python3 openpilot/common/prebuilt_manifest.py .`, commit only `prebuilt.json` as the last commit, check `tools/ci/check_prebuilt_receipt.py --revision HEAD`.
9. Python 3.12 only; no packages beyond `pyproject.toml`/`uv.lock`.
10. Say whether a change is static-only, replay-tested, simulated or road-driven. Many owner commits are *simulated only*; the code of `next-20261228` was installed on the owner's comma on 2026-12-29; the extra brake change on `accord-downhill-taps` has never been installed or driven, and its shallow ramp could soften real braking.

**File map (where a change goes)**

| Area | Path |
| --- | --- |
| Honda car code | `opendbc_repo/opendbc/car/honda/` — (panda safety for the UDS logger: `opendbc_repo/opendbc/safety/modes/honda.h`; pandad channel: `openpilot/selfdrive/pandad/xcp_tx_channel.h`) `bosch_longitudinal.py`, `bosch_dwl.py`, `bosch_lead_hold.py`, `bosch_mild_brake.py`, `bosch_lane_change_dip.py`, `bosch_resume_window.py`, `bosch_creep_approach.py`, `bosch_low_speed_brake.py`, `brake_onset.py`, `set_speed.py`, `hill_preview.py`, `bosch_a_radar.py`, `carstate.py`, `carcontroller.py`, `interface.py`, `values.py`, `meps/`; tests in `…/tests/` (110 files) |
| StarPilot longitudinal + Bosch-A bridge | `openpilot/starpilot/longitudinal/` — `cruise_deadband.py`, `bosch_a_upstream.py`, `honda_bosch_a_long.py`, `human_following.py`, `traffic_personality.py`, `traffic_driving.py`, `chosen_gap.py`, `bosch_a_stop_gap.py`, `follow_distance.py`, `extension.py`, `enhanced_stop.py`, `upstream/force_stop_port.py`, `upstream/planner.py`, `upstream/mpc.py`, `planner_selection.py`; tests in `…/tests/` (120+ files) |
| StarPilot Honda-side code | `openpilot/starpilot/car/honda/` — `radar.py`, `radar_lead_policy.py`, `xcpd.py`, `xcp_radar_logger.py`, `xcp_radar_assist.py`, `xcp_auto_setup.py`, `enable_bosch_a_xcp.py`, `xcp_tx_channel.py`, `hybrid_uds_logger.py`, `longitudinal.py`, `drive_with_load_caller.py`, `hill_previewd.py`, `hill_map.py`, `hybrid_analysis/` |
| Planner glue in the app | `openpilot/selfdrive/controls/lib/longitudinal_planner.py`, `…/longitudinal_mpc_lib/long_mpc.py`, `openpilot/selfdrive/car/card.py`, `car_events.py`, `openpilot/selfdrive/selfdrived/selfdrived.py`, `openpilot/selfdrive/monitoring/policy.py`, `openpilot/system/manager/process_config.py`, `openpilot/common/params_keys.h` |
| On-road UI widgets | `openpilot/starpilot/ui/` — `onroad.py`, `onroad_state.py`, `runtime_snapshot.py`, `onroad_accel_bar.py`, `onroad_accel_layout.py`, `onroad_confidence.py`, `onroad_compact_widgets.py`, `onroad_drive_notes.py`, `onroad_light_stop_timer.py`, `onroad_dm_score.py`, `onroad_bright_video.py`, `onroad_engine_info.py`, `path_markers.py`, `camera_color.py`, `appearance_owner.py`, `appearance_preferences.py`, `onroad_map.py`, `navigation_state.py` |
| StarPort (Android Auto, HUD) | `openpilot/starpilot/system/starport/` — `daemon.py`, `session.py`, `supervisor.py`, `auto_connect.py`, `usb_accessory.py`, `bluez_phone.py`, `head_unit_fixes.py`, `projection_onroad.py`, `projection_layout.py`, `projection_menu.py`, `projection_places.py`, `frame_source.py`, `encoder.py`, `hw_encoder.py`, `hud_status.py`, `hud_symbols.py`, `fuel.py`, `power.py`, `nav_status.py`, `media_audio.py`, `settings.py` |
| Navigation / Soloist / Galaxy / updater | `openpilot/starpilot/navigation/` (`runtime.py`, `owner.py`, `guidance_hold.py`, `mapbox_budget.py`), `…/soloist/`, `…/galaxy/`, `…/software/` (`fast_update.py`) |

**How to verify a claim here**

- Ancestry: `git merge-base --is-ancestor A B`; `git log --first-parent <branch>`.
- Owner vs upstream: `git log --author=terry --author=Claude --author=Ubuntu --since=2026-12-12 <branch>`, then drop commits that came in through an upstream merge.
- A feature's code: `git show <branch>:<path>` or `git log --oneline <branch> -- <path>`.
- Tests: the matching `tests/test_<name>.py`; run `./dev pytest <path> -q` (needs `./tools/op.sh setup`).
- Receipt state: `python3 tools/ci/check_prebuilt_receipt.py --revision <branch>`.
- Do not invent file paths, Param names or Galaxy labels; everything cited here exists at `next-20261228`, except the brake change described under `accord-downhill-taps`.

**Building for someone else's car:** check the gate first. If it is not a 10th-gen Accord Hybrid on the Bosch-A harness with openpilot longitudinal, the Accord features are inert by design — say so (a non-Accord Bosch-A Honda gets only the subset above). If it is that car, branch from `next-20261228`, remove what they don't want (features are grouped by file), keep the gates, refresh `prebuilt.json`, run the tests, install via [Install on the comma](#install-on-the-comma).

---

*Built from the repository's git history, code and docs on 2026-12-29. If you change the branches, update this file in the same pull request.*
