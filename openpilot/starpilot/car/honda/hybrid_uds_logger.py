"""Read-only UDS Mode 22 logger for the 10th-gen Accord Hybrid (HV battery ECU + PCM), for driving.

Sends Mode 22 (read data by identifier) single-frame requests on CAN bus 1 through the local XCP/UDS TX
channel (xcp_tx_channel.py -> pandad), reassembles the ISO-TP replies from raw `can` events and writes one
JSON line per poll to /data/hybrid_uds/hybrid-<date>.jsonl: the raw reply plus the values decoded from the
published OBDb/Pelican layouts (HV battery ECU, 0x18DA01F1 -> 0x18DAF101). The PCM 26xx blocks have no
verified layouts yet; their raw bytes are logged so they can be decoded offline.

Requests go either physically (to the ECU's own request address) or functionally (0x18DB33F1, answered by
whichever ECU on the powertrain bus owns the DID; the responder's address is logged as "from"). The default
"auto" mode alternates between the two so one drive tests both paths.

Only Mode 22 reads and ISO-TP flow control (CTS) are ever sent; the panda safety hook
(opendbc/safety/modes/honda.h) rejects anything else to these addresses. The logger never opens a
non-default session and never touches security access.

Config: /data/hybrid_uds/config.json (optional)
  {"enabled": true, "dids": [{"ecu": "batt"|"pcm", "did": "202a", "period_s": 2.0, "via": "auto"|"func"|"phys"}, ...]}
Missing file = defaults below, enabled. An empty /data/hybrid_uds/disabled file or "enabled": false turns the
daemon off.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import signal
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.car.honda.xcp_tx_channel import UDS_BUS, UDS_TX_BATT, UDS_TX_FUNC, UDS_TX_PCM, XcpTxSender

ECU_BATT = "batt"
ECU_PCM = "pcm"
# ecu -> (request address, response address)
TARGETS: dict[str, tuple[int, int]] = {
  ECU_BATT: (UDS_TX_BATT, 0x18DAF101),
  ECU_PCM: (UDS_TX_PCM, 0x18DAF10E),
}

DEFAULT_LOG_DIR = Path("/data/hybrid_uds")
CONFIG_NAME = "config.json"
DISABLED_NAME = "disabled"
MAX_LOG_FILES = 30

REQUEST_TIMEOUT_S = 0.5      # single-frame reply, or first frame of a multi-frame reply
CF_TIMEOUT_S = 1.0           # full multi-frame transfer after the first frame
PENDING_TIMEOUT_S = 3.0      # extra wait after a 0x78 response pending
IDLE_SLEEP_S = 0.05
RX_SLEEP_S = 0.002
SUMMARY_EVERY_S = 60.0
FAIL_BACKOFF_S = 2.0         # minimum spacing for a DID that timed out / could not be sent

FLOW_CONTROL_CTS = b"\x30\x00\x00\x00\x00\x00\x00\x00"
REQUEST_PAD = b"\x00\x00\x00\x00"


VIA_MODES = ("auto", "func", "phys")


@dataclass(frozen=True)
class Job:
  ecu: str
  did: int
  period_s: float
  via: str = "auto"  # "auto" alternates physical and functional requests; "func" = 0x18DB33F1; "phys" = ECU address


# HV battery ECU: validated on a 2018 Accord Hybrid (OBDb/Honda-Accord-Hybrid test cases).
# PCM: the hybrid 26xx blocks; layouts unverified, raw replies are logged.
DEFAULT_DIDS: tuple[Job, ...] = (
  Job(ECU_BATT, 0x2012, 0.5),   # SOC, cell max SOC, usable capacity
  Job(ECU_BATT, 0x2010, 0.5),   # HV battery current, DC-DC converter temperature
  Job(ECU_BATT, 0x2001, 0.5),   # battery module power, motor inverter current, coolant temp, fan, generator speed
  Job(ECU_BATT, 0x202A, 2.0),   # 246 B: SOC, HVB current/voltage, cell SOCs, capacity, air temps
  Job(ECU_BATT, 0x2028, 10.0),  # 72 cell voltages
  Job(ECU_BATT, 0x202C, 5.0),   # HV battery module temperatures
  Job(ECU_PCM, 0x2614, 1.0),    # IMA/motor torque block (NinePfive names only)
  Job(ECU_PCM, 0x2624, 1.0),
  Job(ECU_PCM, 0x2692, 1.0),    # battery power, motor/generator torque orders
  Job(ECU_PCM, 0x2681, 2.0),    # 12 V battery sensor
  Job(ECU_PCM, 0x2691, 2.0),    # HEV start-up / status
  Job(ECU_PCM, 0x268C, 2.0),    # battery / DC-DC block
  Job(ECU_PCM, 0x2667, 2.0),    # resolver learning / hybrid readiness
  Job(ECU_PCM, 0x2610, 5.0),
  Job(ECU_PCM, 0x2611, 5.0),
  Job(ECU_PCM, 0x2612, 5.0),
  Job(ECU_PCM, 0x2620, 5.0),
  Job(ECU_PCM, 0x2621, 5.0),
  # Control DIDs the 2018 PCM is documented to answer (OBDb 2018 command support); they tell physical and
  # functional addressing apart when the 26xx blocks stay silent.
  Job(ECU_PCM, 0xF181, 10.0),  # application software identification
  Job(ECU_PCM, 0x2240, 10.0),  # battery distance
  Job(ECU_PCM, 0x2613, 10.0),  # A/C power
)


# ---------------------------------------------------------------------------------------------------------------------
# Bit fields and decoders. Bit 0 is the MSB of the first data byte AFTER the 3-byte `62 <DID>` response header, as in
# the OBDb/Pelican signal definitions (e.g. 202A SOC = bits 400..407 = data byte 50).
# ---------------------------------------------------------------------------------------------------------------------
class ShortPayload(ValueError):
  pass


def bits(data: bytes, lo: int, hi: int) -> int:
  """Unsigned big-endian bit field, bits lo..hi inclusive (MSB-first numbering from data[0] bit 7)."""
  if lo < 0 or hi < lo or (hi >> 3) >= len(data):
    raise ShortPayload(f"need bit {hi}, have {len(data)} bytes")
  v = 0
  for b in range(lo, hi + 1):
    v = (v << 1) | ((data[b >> 3] >> (7 - (b & 7))) & 1)
  return v


def sbits(data: bytes, lo: int, hi: int) -> int:
  """Two's-complement signed big-endian bit field."""
  v = bits(data, lo, hi)
  width = hi - lo + 1
  return v - (1 << width) if v & (1 << (width - 1)) else v


def decode_202a(d: bytes) -> dict:
  return {
    "soc_pct": bits(d, 400, 407),
    "hvb_current_a": round(sbits(d, 456, 471) / 50.0, 2),
    "hvb_voltage_v": round(bits(d, 488, 503) / 20.0, 2),
    "cell_max_soc": round(bits(d, 584, 599) / 100.0, 2),
    "cell_min_soc": round(bits(d, 600, 615) / 100.0, 2),
    "hvb_capacity_ah": round(bits(d, 1336, 1351) / 100.0, 2),
    "aat_cab_raw": bits(d, 832, 839),
    "aat_out_raw": bits(d, 840, 847),
  }


def decode_2012(d: bytes) -> dict:
  return {
    "soc_pct": bits(d, 40, 47),
    "cell_max_soc": round(sbits(d, 208, 223) / 100.0, 2),
    "usable_capacity_pct": bits(d, 32, 39),
  }


def decode_2010(d: bytes) -> dict:
  return {
    "hv_battery_current_a": round(sbits(d, 32, 47) / 100.0, 2),
    "dc_dc_converter_temp_c": round(sbits(d, 104, 119) / 10.0, 1),
  }


def decode_2001(d: bytes) -> dict:
  return {
    "battery_module_power_kw": round(sbits(d, 168, 183) * 0.016, 3),
    "motor_inverter_current_a": round(sbits(d, 48, 63) / 100.0, 2),
    "battery_coolant_temp_c": bits(d, 88, 95) - 40,
    "fan_speed_rpm": bits(d, 288, 295) * 100,
    "generator_motor_speed_rpm": bits(d, 184, 191) * 64,
  }


def decode_2028(d: bytes) -> dict:
  # 72 cell voltages A1..A72, 16 bits each from bit 216, 0.2 mV/count
  return {"cell_v": [round(bits(d, 216 + 16 * i, 231 + 16 * i) / 5000.0, 3) for i in range(72)]}


def decode_202c(d: bytes) -> dict:
  return {
    "hvb_mod_1a_temp_c": round(sbits(d, 472, 487) / 10.0, 1),
    "hvb_mod_3a_temp_c": round(sbits(d, 504, 519) / 10.0, 1),
  }


def decode_2610(d: bytes) -> dict:
  return {"generator_pct": round(bits(d, 184, 191) * 100.0 / 255.0, 1)}


def decode_2614_hyp(d: bytes) -> dict:
  # CR-V Hybrid 0x2614 hypothesis (unverified on the Accord Hybrid): raw SOC count, IMA battery temperature byte
  return {"hyp_soc_raw_cnt": bits(d, 144, 159), "hyp_ima_bat_t_raw": bits(d, 176, 183)}


DECODERS = {
  0x202A: decode_202a,
  0x2012: decode_2012,
  0x2010: decode_2010,
  0x2001: decode_2001,
  0x2028: decode_2028,
  0x202C: decode_202c,
  0x2610: decode_2610,
  0x2614: decode_2614_hyp,
}


def decode_payload(did: int, payload: bytes | None) -> dict:
  fn = DECODERS.get(did)
  if fn is None or payload is None or len(payload) < 3 or payload[0] != 0x62:
    return {}
  try:
    return fn(payload[3:])
  except ShortPayload:
    return {}


# ---------------------------------------------------------------------------------------------------------------------
# ISO-TP reassembly (responses) and Mode 22 request/reply
# ---------------------------------------------------------------------------------------------------------------------
class IsoTpError(RuntimeError):
  pass


class IsoTpReassembler:
  """Reassembles one ECU's ISO-TP response stream: single frames and 12-bit-length multi-frame replies."""

  def __init__(self) -> None:
    self._buf: bytearray | None = None
    self._total = 0
    self._seq = 0

  def reset(self) -> None:
    self._buf = None
    self._total = 0
    self._seq = 0

  @property
  def in_progress(self) -> bool:
    return self._buf is not None

  def feed(self, frame: bytes) -> bytes | None:
    """Feed one CAN frame payload; returns the complete ISO-TP message when the last frame arrives."""
    if not frame:
      return None
    pci = frame[0] >> 4
    if pci == 0:  # single frame
      n = frame[0] & 0x0F
      self.reset()
      if n == 0 or n > len(frame) - 1:
        return None
      return bytes(frame[1:1 + n])
    if pci == 1:  # first frame
      self.reset()
      if len(frame) < 8:
        return None
      total = ((frame[0] & 0x0F) << 8) | frame[1]
      if total < 8:
        return None
      self._buf = bytearray(frame[2:8])
      self._total = total
      self._seq = 1
      return None
    if pci == 2:  # consecutive frame
      if self._buf is None:
        return None
      if (frame[0] & 0x0F) != (self._seq & 0x0F):
        expected = self._seq & 0x0F
        self.reset()
        raise IsoTpError(f"consecutive frame sequence {frame[0] & 0x0F}, expected {expected}")
      take = min(7, self._total - len(self._buf))
      self._buf.extend(frame[1:1 + take])
      self._seq = (self._seq + 1) & 0x0F
      if len(self._buf) >= self._total:
        msg = bytes(self._buf[:self._total])
        self.reset()
        return msg
      return None
    return None  # flow control and reserved PCI types are not part of a response stream


def build_request(did: int) -> bytes:
  return bytes([0x03, 0x22, (did >> 8) & 0xFF, did & 0xFF]) + REQUEST_PAD


def _is_uds_response_addr(addr: int) -> bool:
  return 0x18DAF100 <= addr <= 0x18DAF1FF


def _physical_request_addr(rx_addr: int) -> int:
  """ISO 15765-4 normal fixed addressing: response 0x18DAF1<SA> -> request 0x18DA<SA>F1."""
  return 0x18DA00F1 + ((rx_addr << 8) & 0xFF00)


def _classify(msg: bytes, did: int) -> tuple[str, str | None]:
  if len(msg) >= 3 and msg[0] == 0x7F:
    if msg[2] == 0x78:
      return "pending", None
    return "nrc", f"nrc_0x{msg[2]:02x}"
  hi, lo = (did >> 8) & 0xFF, did & 0xFF
  if len(msg) >= 3 and msg[0] == 0x62 and msg[1] == hi and msg[2] == lo:
    return "ok", None
  return "other", None


def poll_once(*, ecu: str, did: int, sender, recv_frames, via: str = "phys", clock=time.monotonic, sleep=time.sleep,
              request_timeout_s: float = REQUEST_TIMEOUT_S, cf_timeout_s: float = CF_TIMEOUT_S,
              pending_timeout_s: float = PENDING_TIMEOUT_S) -> dict:
  """One Mode 22 request and its reply. Returns {"ok", "ms", "payload", "err", "from"}.

  recv_frames() returns a list of (address, src, data) raw CAN frames; frames are consumed until the reply is
  complete, a negative reply arrives, or the deadline passes. via="phys" sends to the ECU's own request
  address and only accepts its reply; via="func" broadcasts to 0x18DB33F1 and accepts any 0x18DAF1xx
  responder (the expected ECU's reply wins; another ECU's reply is kept only as a fallback at the deadline).
  """
  expected_rx = TARGETS[ecu][1]
  if via == "func":
    tx_addr = UDS_TX_FUNC
  elif via == "phys":
    tx_addr = TARGETS[ecu][0]
  else:
    raise ValueError(f"unknown via {via!r}")
  rxs: dict[int, IsoTpReassembler] = {}
  fc_sent: set[int] = set()
  recv_frames()  # drop anything stale from an earlier poll
  start = clock()
  if not sender.send(tx_addr, build_request(did), UDS_BUS):
    return {"ok": False, "ms": 0.0, "payload": None, "err": "send_failed", "from": None}
  deadline = start + request_timeout_s
  foreign: dict | None = None
  while True:
    for addr, src, data in recv_frames():
      if src != UDS_BUS or not data:
        continue
      if via == "phys":
        if addr != expected_rx:
          continue
      elif not _is_uds_response_addr(addr):
        continue
      if (data[0] >> 4) == 1 and addr not in fc_sent:  # first frame: send flow control (CTS) at once
        fc_addr = _physical_request_addr(addr) if via == "func" else tx_addr
        sender.send(fc_addr, FLOW_CONTROL_CTS, UDS_BUS)
        fc_sent.add(addr)
        deadline = max(deadline, clock() + cf_timeout_s)
      rx = rxs.setdefault(addr, IsoTpReassembler())
      try:
        msg = rx.feed(data)
      except IsoTpError as e:
        if addr == expected_rx:
          return {"ok": False, "ms": round((clock() - start) * 1000.0, 1), "payload": None, "err": f"isotp: {e}", "from": addr}
        continue
      if msg is None:
        continue
      ms = round((clock() - start) * 1000.0, 1)
      kind, err = _classify(msg, did)
      if kind == "pending":  # response pending: keep waiting
        deadline = clock() + pending_timeout_s
        rx.reset()
        continue
      if kind == "other":  # reply for some other request; keep waiting for ours
        rx.reset()
        continue
      result = {"ok": kind == "ok", "ms": ms, "payload": msg, "err": err, "from": addr}
      if addr == expected_rx:
        return result
      if foreign is None:
        foreign = result
    if clock() >= deadline:
      if foreign is not None:
        return foreign
      return {"ok": False, "ms": round((clock() - start) * 1000.0, 1), "payload": None, "err": "timeout", "from": None}
    sleep(RX_SLEEP_S)


# ---------------------------------------------------------------------------------------------------------------------
# Scheduling, config, log file
# ---------------------------------------------------------------------------------------------------------------------
class UdsScheduler:
  """Round-robin over jobs, each with its own period; next_due returns the most overdue due job."""

  def __init__(self, jobs, start_s: float = 0.0, stagger_s: float = 0.05):
    self.jobs = tuple(jobs)
    self._next = [start_s + i * stagger_s for i in range(len(self.jobs))]

  def next_due(self, now_s: float) -> int | None:
    best: int | None = None
    for i, due in enumerate(self._next):
      if due <= now_s and (best is None or due < self._next[best]):
        best = i
    return best

  def mark(self, idx: int, now_s: float, min_period_s: float = 0.0) -> None:
    self._next[idx] = now_s + max(self.jobs[idx].period_s, min_period_s)

  def wait_s(self, now_s: float) -> float:
    return max(0.0, min(self._next) - now_s) if self._next else IDLE_SLEEP_S


def default_config_path() -> Path:
  return DEFAULT_LOG_DIR / CONFIG_NAME


def _read_config(path: Path) -> dict:
  try:
    cfg = json.loads(Path(path).read_text())
    return cfg if isinstance(cfg, dict) else {}
  except FileNotFoundError:
    return {}
  except Exception as e:
    cloudlog.warning(f"hybrid_uds: ignoring unreadable config {path}: {e}")
    return {}


def is_enabled(path: Path | None = None) -> bool:
  path = default_config_path() if path is None else Path(path)
  try:
    if (path.parent / DISABLED_NAME).exists():
      return False
  except OSError:
    pass
  return _read_config(path).get("enabled", True) is not False


def load_jobs(path: Path | None = None) -> tuple[Job, ...]:
  path = default_config_path() if path is None else Path(path)
  raw = _read_config(path).get("dids")
  if not isinstance(raw, list):
    return DEFAULT_DIDS
  jobs: list[Job] = []
  for entry in raw:
    try:
      ecu = str(entry["ecu"])
      did = int(str(entry["did"]), 16) if isinstance(entry["did"], str) else int(entry["did"])
      period = float(entry.get("period_s", 1.0))
      via = str(entry.get("via", "auto"))
    except Exception:
      continue
    if ecu not in TARGETS or not 0 <= did <= 0xFFFF or via not in VIA_MODES:
      continue
    jobs.append(Job(ecu, did, max(period, 0.1), via))
  if not jobs:
    cloudlog.warning(f"hybrid_uds: no valid DIDs in {path}, using defaults")
    return DEFAULT_DIDS
  return tuple(jobs)


class JsonlLog:
  """One JSON line per poll in hybrid-<date>.jsonl; keeps at most max_files files, deleting the oldest."""

  def __init__(self, log_dir: Path | str, max_files: int = MAX_LOG_FILES, wall_clock=time.time):
    self.dir = Path(log_dir)
    self.max_files = max_files
    self._wall_clock = wall_clock
    self._fh = None

  def open(self) -> None:
    self.dir.mkdir(parents=True, exist_ok=True)
    self._rotate()
    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(self._wall_clock()))
    self._fh = open(self.dir / f"hybrid-{stamp}.jsonl", "a", encoding="utf-8")

  def _rotate(self) -> None:
    try:
      files = sorted(p for p in self.dir.glob("hybrid-*.jsonl") if p.is_file())
    except OSError:
      return
    for old in files[: max(0, len(files) - (self.max_files - 1))]:
      try:
        old.unlink()
      except OSError:
        pass

  def write(self, rec: dict) -> None:
    if self._fh is None:
      return
    try:
      self._fh.write(json.dumps(rec, separators=(",", ":")) + "\n")
      self._fh.flush()
    except OSError as e:
      cloudlog.error(f"hybrid_uds: log write failed: {e}")

  def close(self) -> None:
    fh, self._fh = self._fh, None
    if fh is not None:
      try:
        fh.close()
      except OSError:
        pass


def make_record(now_s: float, job: Job, res: dict, via: str | None = None) -> dict:
  rec: dict = {"t": round(now_s, 3), "ecu": job.ecu, "did": f"{job.did:04x}", "ok": bool(res["ok"]), "ms": res["ms"]}
  if via is not None:
    rec["via"] = via
  if res.get("from") is not None:
    rec["from"] = f"{res['from']:08x}"
  payload = res.get("payload")
  if payload is not None:
    rec["raw"] = bytes(payload).hex()
  if res.get("err"):
    rec["err"] = res["err"]
  if res["ok"]:
    dec = decode_payload(job.did, payload)
    if dec:
      rec["dec"] = dec
  return rec


def _make_can_reader(messaging_mod, sock):
  def recv_frames() -> list[tuple[int, int, bytes]]:
    out: list[tuple[int, int, bytes]] = []
    for raw in messaging_mod.drain_sock_raw(sock):
      ev = messaging_mod.log_from_bytes(raw)
      for f in ev.can:
        out.append((int(f.address), int(f.src), bytes(f.dat)))
    return out
  return recv_frames


def run(*, messaging_mod=None, stop_event: threading.Event | None = None, sender=None,
        log_dir: Path | str | None = None, config_path: Path | str | None = None,
        clock=time.monotonic, sleep=time.sleep, summary_every_s: float = SUMMARY_EVERY_S) -> None:
  if messaging_mod is None:
    import openpilot.cereal.messaging as messaging_mod
  stop_event = stop_event if stop_event is not None else threading.Event()
  jobs = load_jobs(None if config_path is None else Path(config_path))
  sched = UdsScheduler(jobs, start_s=clock())
  own_sender = sender is None
  sender = XcpTxSender() if sender is None else sender
  log = JsonlLog(DEFAULT_LOG_DIR if log_dir is None else log_dir)
  log.open()
  sock = messaging_mod.sub_sock("can")
  recv_frames = _make_can_reader(messaging_mod, sock)
  stats: dict[tuple[str, str], list[int]] = {}
  attempts: dict[int, int] = {}
  next_summary = clock() + summary_every_s
  cloudlog.info(f"hybrid_uds: logging {len(jobs)} DIDs on bus {UDS_BUS}")
  try:
    while not stop_event.is_set():
      now = clock()
      idx = sched.next_due(now)
      if idx is None:
        recv_frames()  # keep the socket fresh and drop frames while idle
        sleep(min(IDLE_SLEEP_S, sched.wait_s(now)))
        continue
      job = jobs[idx]
      n = attempts.get(idx, 0)
      attempts[idx] = n + 1
      via = job.via if job.via != "auto" else ("func" if n % 2 == 0 else "phys")
      res = poll_once(ecu=job.ecu, did=job.did, sender=sender, recv_frames=recv_frames, via=via, clock=clock, sleep=sleep)
      log.write(make_record(clock(), job, res, via=via))
      failed = res["err"] in ("timeout", "send_failed")
      sched.mark(idx, clock(), min_period_s=FAIL_BACKOFF_S if failed else 0.0)
      st = stats.setdefault((job.ecu, f"{job.did:04x}"), [0, 0])
      st[0 if res["ok"] else 1] += 1
      if clock() >= next_summary:
        next_summary = clock() + summary_every_s
        cloudlog.info("hybrid_uds: " + " ".join(f"{e}/{d}:{ok}+{fail}-" for (e, d), (ok, fail) in sorted(stats.items())))
  finally:
    log.close()
    if own_sender:
      sender.close()


def main() -> None:
  stop_event = threading.Event()

  def _handle_sig(_signum, _frame) -> None:
    stop_event.set()

  signal.signal(signal.SIGINT, _handle_sig)
  signal.signal(signal.SIGTERM, _handle_sig)
  run(stop_event=stop_event)


if __name__ == "__main__":
  main()
