# Accord hybrid CAN analysis (10th gen, two-motor)

Offline tools and findings from routes `00000003`–`00000005` (one day, ~20 min of driving, all under 47 mph,
10 engine starts, 11 stops). Each finding below was reproduced by two independent checks; treat the numbers as
brackets from a small sample, not fitted curves.

## Tools

| File | Runs on | Does |
|---|---|---|
| `extract_can.py` | device | every route → `/data/backups/ev/<route>.npz` (10 Hz, last-seen raw byte of every frequent message, buses 0–2) |
| `inventory_29bit.py` | device | every 29-bit ID per route (body-bus traffic forwarded by the gateway shows up here) |
| `load_dataset.py` | anywhere | loads a dataset, decodes rpm, wheel torque, motor torque, regen. `HYBRID_DATA=<dir with .npz>` |

Device: `cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python <tool>`

## Decoded signals (bus 1, powertrain)

| Signal | Where | Notes | Confidence |
|---|---|---|---|
| Wheel torque (Nm-like) | 0x130 bytes 0–1 = bytes 2–3, s16 BE | `ENGINE_TORQUE_ESTIMATE` and `_REQUEST` are the same value (100 % of samples); r = 0.92 with accel | high |
| Traction motor torque | 0x94 byte 4, int8 (sign mirrored in byte 3 bit 0) | negative = drive, positive = regen; ~26 torque units per count; r = −0.97…−0.98 on every route, EV and engine-on alike | high |
| Regen magnitude | 0x183 bytes 0–1, u16 BE (byte 1 even) | ~0.1 Nm per count; 0 at standstill and with gas pressed; soft deadband around −100…−150 Nm | high |
| Brake-pedal brake demand | 0x183 bytes 2–3, 12-bit BE | non-zero only with brake pressed (99.6–99.9 %); ~2100 held at standstill | medium |
| Coolant-like temperature | 0x324 byte 0 | rises with engine on, falls in EV and parked | medium |
| Engine-on time | 0x324 byte 2 | ~2 counts per minute of engine running, resets each drive | medium |
| Warm-up value | 0x221 byte 0 | falls one count every 1–10 s after an engine start to a floor of 30 | medium |

Not found on buses 0–2: battery state of charge, battery current, power or voltage, a drive-mode
(EV / series / direct) field, any bit that changes before an engine start. Likely on a private hybrid CAN or
diagnostic-only.

Drive mode from rpm alone: rpm 0 = EV; rpm / v ≈ 79.3 rpm per m/s (±0.3, two episodes) = direct drive
(`bosch_coast.LOCKUP_RPM_PER_MPS` = 77.5 ± 4.0 covers it); otherwise series.

## Engine start / stop

- **Start on wheel power, not torque:** demand starts once torque × speed holds above ~19–21 kNm·kph (≈ 17 kW at
  the wheel if torque is wheel Nm, unverified) for ~0.5–1 s; the engine lights 0.4–1.3 s after the crossing.
  Brackets: ~1000–1200 Nm near 11 mph, 630–900 near 20 mph, 495–530 near 28 mph, > 366 near 35 mph.
  The threshold rises slightly with speed (one hard low-speed tip-in started at ~19.6k); battery charge may
  also matter but could not be tested.
- **Stop with hysteresis:** every stop followed a 3 s mean ≤ ~12k, but 60–80 % of warm low-demand engine-on time
  did not stop (likely charge or minimum run time).
- **Non-demand starts (4 of 10):** two at standstill before a launch, one in regen after 47 s of EV (charge?),
  one at ~42 mph under light load (EV speed limit ≈ 42 mph).
- **Warm-up:** engine ran continuously for the first ~5 min of the drive (one cold start observed).
- rpm reporting: 0 until lit, then 317–922 in one sample; at a stop it holds 363–573 for 0.2–1.0 s before 0.

## Body bus / navigation

No body-bus traffic in any route: the only 29-bit IDs are diagnostics (0x18DAxxxx / 0x18DBxxxx) and harness
messages (0x07FE7A00, 0x1BFE7A36/37, 0x1EC00x79); the BSI radar ID 0x12F8BFA7 never appears. Android Auto turn-by-turn
to the cluster/HUD is expected on B-CAN, so it needs the gateway forwarding (or a listen-only tap) before it can be
found with `inventory_29bit.py`.

## Next data that would help

A long drive with EV stretches at 20–40 mph, gentle climbs, a highway segment (declutch learning, lockup ratio), and
a phone video of the cluster battery gauge for a ground-truth state of charge.
