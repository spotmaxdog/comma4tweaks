"""Tests for the read-only hybrid UDS Mode 22 / OBD Mode 01 logger (hybrid_uds_logger.py)."""
from __future__ import annotations

import json
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.starpilot.car.honda import hybrid_uds_logger as hl
from openpilot.starpilot.car.honda.xcp_tx_channel import UDS_BUS, UDS_TX_BATT, UDS_TX_FUNC, UDS_TX_FUNC_EF, UDS_TX_PCM


def _set_bits(data: bytearray, lo: int, hi: int, value: int) -> None:
  """Write value into the MSB-first bit field lo..hi (inverse of hl.bits)."""
  width = hi - lo + 1
  v = value & ((1 << width) - 1)
  for b in range(hi, lo - 1, -1):
    idx, shift = b >> 3, 7 - (b & 7)
    if v & 1:
      data[idx] |= 1 << shift
    else:
      data[idx] &= ~(1 << shift) & 0xFF
    v >>= 1


def _isotp_frames(payload: bytes) -> list[bytes]:
  """ISO-TP frames (FF + CFs, or a single SF) for one UDS payload, zero-padded to 8 bytes."""
  if len(payload) <= 7:
    return [(bytes([len(payload)]) + payload).ljust(8, b"\x00")]
  total = len(payload)
  frames = [bytes([0x10 | ((total >> 8) & 0x0F), total & 0xFF]) + payload[:6]]
  pos, seq = 6, 1
  while pos < total:
    chunk = payload[pos:pos + 7]
    frames.append((bytes([0x20 | (seq & 0x0F)]) + chunk).ljust(8, b"\x00"))
    pos += 7
    seq = (seq + 1) & 0x0F
  return frames


class _FakeClock:
  def __init__(self, t: float = 0.0) -> None:
    self.t = t

  def __call__(self) -> float:
    return self.t

  def sleep(self, dt: float) -> None:
    self.t += dt


class _FakeSender:
  """Records sent frames; answers each Mode 22 request with scripted reply frames."""

  def __init__(self, replies: dict[int, bytes | None] | None = None, *, fail: bool = False) -> None:
    self.sent: list[tuple[int, bytes, int]] = []
    self.replies = replies or {}
    self.fail = fail
    self.out: list[tuple[int, int, bytes]] = []
    self.requests: list[int] = []

  def send(self, addr: int, data: bytes, bus: int) -> bool:
    if self.fail:
      return False
    data = bytes(data)
    self.sent.append((addr, data, bus))
    if data[0] == 0x03 and data[1] == 0x22:
      did = (data[2] << 8) | data[3]
      self.requests.append(did)
      reply = self.replies.get(did, b"\x03\x7f\x22\x31")
      if reply is not None:
        batt = addr == UDS_TX_BATT or (addr in (UDS_TX_FUNC, UDS_TX_FUNC_EF) and (did >> 8) == 0x20)
        rx = hl.TARGETS[hl.ECU_BATT][1] if batt else hl.TARGETS[hl.ECU_PCM][1]
        self.out.extend((rx, bus, f) for f in _isotp_frames(reply))
    elif data[0] == 0x02 and data[1] == 0x01:
      pid = data[2]
      self.requests.append(pid)
      reply = self.replies.get(pid, b"\x03\x7f\x01\x11")
      if reply is not None:
        rx = hl.TARGETS[hl.ECU_PCM][1]
        self.out.extend((rx, bus, f) for f in _isotp_frames(reply))
    return True

  def recv_frames(self) -> list[tuple[int, int, bytes]]:
    out, self.out = self.out, []
    return out

  def close(self) -> None:
    pass


def _reply(did: int, data: bytes) -> bytes:
  return bytes([0x62, (did >> 8) & 0xFF, did & 0xFF]) + data


# ---------------------------------------------------------------------------------------------------------------------
# decoders
# ---------------------------------------------------------------------------------------------------------------------
def test_bits_and_sbits():
  assert hl.bits(b"\x80\x01", 0, 0) == 1
  assert hl.bits(b"\x0f\xf0", 4, 11) == 0xFF
  assert hl.bits(b"\xab\xcd", 0, 15) == 0xABCD
  assert hl.sbits(b"\xff\xfe", 0, 15) == -2
  assert hl.sbits(b"\x7f\xff", 0, 15) == 32767
  assert hl.sbits(b"\x80\x00", 0, 15) == -32768
  with pytest.raises(hl.ShortPayload):
    hl.bits(b"\x00", 0, 8)


def test_decode_202a():
  d = bytearray(243)
  _set_bits(d, 400, 407, 55)          # SOC %
  _set_bits(d, 456, 471, -625)        # HVB_C_TOTAL /50 A -> -12.5 A
  _set_bits(d, 488, 503, 4600)        # HVB_V /20 -> 230.0 V
  _set_bits(d, 584, 599, 6650)        # cell max SOC /100
  _set_bits(d, 600, 615, 6425)        # cell min SOC /100
  _set_bits(d, 1336, 1351, 12050)     # capacity /100 Ah
  _set_bits(d, 832, 839, 22)          # AAT_CAB raw
  _set_bits(d, 840, 847, 18)          # AAT_OUT raw
  dec = hl.decode_payload(0x202A, _reply(0x202A, bytes(d)))
  assert dec == {
    "soc_pct": 55,
    "hvb_current_a": -12.5,
    "hvb_voltage_v": 230.0,
    "cell_max_soc": 66.5,
    "cell_min_soc": 64.25,
    "hvb_capacity_ah": 120.5,
    "aat_cab_raw": 22,
    "aat_out_raw": 18,
  }


def test_decode_2012_2010_2001():
  d = bytearray(36)
  _set_bits(d, 32, 39, 88)            # usable capacity %
  _set_bits(d, 40, 47, 61)            # SOC %
  _set_bits(d, 208, 223, 6650)        # cell max SOC /100
  assert hl.decode_payload(0x2012, _reply(0x2012, bytes(d))) == {"soc_pct": 61, "cell_max_soc": 66.5, "usable_capacity_pct": 88}

  d = bytearray(36)
  _set_bits(d, 32, 47, -1234)         # HV battery current /100 A
  _set_bits(d, 104, 119, 250)         # DC-DC converter temp /10 C
  assert hl.decode_payload(0x2010, _reply(0x2010, bytes(d))) == {"hv_battery_current_a": -12.34, "dc_dc_converter_temp_c": 25.0}

  d = bytearray(37)
  _set_bits(d, 48, 63, 850)           # motor inverter current /100 A
  _set_bits(d, 88, 95, 65)            # coolant temp - 40
  _set_bits(d, 168, 183, -250)        # module power * 0.016 kW
  _set_bits(d, 184, 191, 100)         # generator speed * 64 rpm
  _set_bits(d, 288, 295, 40)          # fan speed * 100 rpm
  assert hl.decode_payload(0x2001, _reply(0x2001, bytes(d))) == {
    "battery_module_power_kw": -4.0,
    "motor_inverter_current_a": 8.5,
    "battery_coolant_temp_c": 25,
    "fan_speed_rpm": 4000,
    "generator_motor_speed_rpm": 6400,
  }


def test_decode_2028_202c_2610_2614_and_short():
  d = bytearray(171)
  _set_bits(d, 216, 231, 18500)        # cell 1: 3.700 V (0.2 mV/count)
  _set_bits(d, 216 + 16 * 71, 231 + 16 * 71, 18250)  # cell 72: 3.650 V
  cells = hl.decode_payload(0x2028, _reply(0x2028, bytes(d)))["cell_v"]
  assert len(cells) == 72 and cells[0] == 3.7 and cells[71] == 3.65 and cells[1] == 0.0

  d = bytearray(70)
  _set_bits(d, 472, 487, -150)         # mod 1A temp /10 C
  _set_bits(d, 504, 519, 320)          # mod 3A temp /10 C
  assert hl.decode_payload(0x202C, _reply(0x202C, bytes(d))) == {"hvb_mod_1a_temp_c": -15.0, "hvb_mod_3a_temp_c": 32.0}

  d = bytearray(32)
  _set_bits(d, 184, 191, 128)
  assert hl.decode_payload(0x2610, _reply(0x2610, bytes(d))) == {"generator_pct": 50.2}

  d = bytearray(30)
  _set_bits(d, 144, 159, 12345)
  _set_bits(d, 176, 183, 77)
  assert hl.decode_payload(0x2614, _reply(0x2614, bytes(d))) == {"hyp_soc_raw_cnt": 12345, "hyp_ima_bat_t_raw": 77}

  # unknown DID, short payload, negative reply: no decoded values
  assert hl.decode_payload(0x2692, _reply(0x2692, bytes(20))) == {}
  assert hl.decode_payload(0x202A, _reply(0x202A, bytes(10))) == {}
  assert hl.decode_payload(0x2012, b"\x7f\x22\x31") == {}


# ---------------------------------------------------------------------------------------------------------------------
# ISO-TP reassembly
# ---------------------------------------------------------------------------------------------------------------------
def test_reassembler_single_frame():
  rx = hl.IsoTpReassembler()
  assert rx.feed(b"\x03\x7f\x22\x31\x00\x00\x00\x00") == b"\x7f\x22\x31"
  assert not rx.in_progress
  assert rx.feed(b"\x00\x00\x00\x00\x00\x00\x00\x00") is None  # zero-length SF ignored
  assert rx.feed(b"\x08\x01\x02\x03\x04\x05\x06\x07") is None  # SF longer than the frame ignored


def test_reassembler_multi_frame_and_wrap():
  payload = bytes(range(256))[:246]
  frames = _isotp_frames(payload)
  assert len(frames) == 1 + 35  # 6 bytes in the FF, then 7 per CF
  rx = hl.IsoTpReassembler()
  out = None
  for f in frames:
    out = rx.feed(f)
  assert out == payload
  assert not rx.in_progress
  # a new FF restarts; a stray CF without FF is ignored
  assert rx.feed(frames[0]) is None and rx.in_progress
  rx.reset()
  assert rx.feed(frames[1]) is None and not rx.in_progress


def test_reassembler_sequence_error_raises():
  payload = bytes(range(246))
  frames = _isotp_frames(payload)
  rx = hl.IsoTpReassembler()
  rx.feed(frames[0])
  rx.feed(frames[1])
  with pytest.raises(hl.IsoTpError):
    rx.feed(frames[3])  # skipped one
  assert not rx.in_progress


def test_obd_decoders():
  d = bytearray(8)
  _set_bits(d, 0, 7, 128)
  assert hl.decode_obd_5b(bytes(d))["bat_soc_pct"] == pytest.approx(50.2)
  assert hl.decode_obd_0c(b"\x1f\x40") == {"rpm": 2000.0}
  assert hl.decode_obd_62(b"\x7d") == {"tq_act_pct": 0}
  assert hl.decode_obd_63(b"\x01\x2c") == {"tq_ref_nm": 300}
  assert hl.decode_obd_8e(b"\x85") == {"tq_fr_pct": 8}
  assert hl.decode_obd_61(b"\x00") == {"tq_dd_pct": -125}
  assert hl.decode_obd_11(b"\xff")["tp_pct"] == 100.0
  assert hl.decode_obd_49(b"\x00")["app_d_pct"] == 0.0
  assert hl.decode_obd_47(b"\x80")["tp_b_pct"] == pytest.approx(50.2)
  assert hl.decode_obd_05(b"\x7b") == {"ect_c": 83}
  assert hl.decode_obd_67(b"\x00\x7b\x5a") == {"ect_1_c": 83, "ect_2_c": 50}
  assert hl.decode_obd_67(b"\x00\x7b") == {"ect_1_c": 83}
  assert hl.decode_obd_68(b"\x00\x50\x46") == {"iat_11_c": 40, "iat_12_c": 30}
  assert hl.decode_obd_04(b"\x80")["load_pct"] == pytest.approx(50.2)
  assert hl.decode_obd_0b(b"\x65") == {"map_kpa": 101}
  assert hl.decode_obd_0e(b"\x80") == {"spark_adv_deg": 0.0}
  assert hl.decode_obd_42(b"\x34\xbc") == {"vpwr_v": 13.5}
  assert hl.decode_obd_66(b"\x00\x00\x40") == {"maf_a_gps": 2.0}
  assert hl.decode_obd_66(b"\x00\x00\x40\x00\x20") == {"maf_a_gps": 2.0, "maf_b_gps": 1.0}
  assert hl.decode_obd_6c(b"\x00\x80\x40") == {"tac_a_cmd_pct": pytest.approx(50.2), "tp_a_rel_pct": pytest.approx(25.1)}
  assert hl.decode_obd_0d(b"\x32") == {"vss_kph": 50}
  assert hl.decode_obd_5e(b"\x00\x64") == {"fuel_rate_lph": 5.0}
  assert hl.decode_obd_9d(b"\x00\x64\x00\x32") == {"fuel_rate_gps": 2.0, "vfuel_rate_gps": 1.0}
  assert hl.decode_obd_9e(b"\x00\x64") == {"exh_rate_kgh": 20.0}
  assert hl.decode_obd_43(b"\x00\x80")["load_abs_pct"] == pytest.approx(50.2)
  assert hl.decode_obd_2f(b"\x80")["fuel_level_pct"] == pytest.approx(50.2)
  assert hl.decode_obd_46(b"\x50") == {"ambient_c": 40}
  assert hl.decode_obd_33(b"\x65") == {"baro_kpa": 101}
  assert hl.decode_obd_1f(b"\x01\x00") == {"runtime_s": 256}
  assert hl.decode_obd_3c(b"\x01\x90") == {"cat_temp_c": 0.0}
  # 9A: voltage bits 16..31 (1/64 V), current bits 32..47 signed (0.1 A)
  d = bytearray(6)
  _set_bits(d, 16, 31, int(240.0 * 64))
  _set_bits(d, 32, 47, int(-50.5 * 10) & 0xFFFF)
  _set_bits(d, 15, 15, 1)
  dec = hl.decode_obd_9a(bytes(d))
  assert dec["hev_batt_v"] == 240.0 and dec["hev_batt_a"] == -50.5 and dec["hev_mode"] == 1
  assert hl.decode_payload(0x5B, b"\x41\x5b\x80", hl.SERVICE_MODE01)["bat_soc_pct"] == pytest.approx(50.2)
  assert hl.decode_payload(0x5B, b"\x41\x5c\x80", hl.SERVICE_MODE01) == {}  # wrong PID
  assert hl.decode_payload(0x5B, b"\x03\x62\x00\x5b", hl.SERVICE_MODE22) == {}  # Mode 22 decoder set has no 5B


def test_build_request_modes():
  assert hl.build_request(0x202A) == b"\x03\x22\x20\x2a\x00\x00\x00\x00"
  assert hl.build_request(0x5B, hl.SERVICE_MODE01) == b"\x02\x01\x5b\x00\x00\x00\x00\x00"
  with pytest.raises(ValueError):
    hl.build_request(0x5B, 0x10)


def test_auto_cycles():
  assert hl.AUTO_CYCLES[(hl.ECU_BATT, hl.SERVICE_MODE22)] == ("func_ef", "func", "phys")
  assert hl.AUTO_CYCLES[(hl.ECU_PCM, hl.SERVICE_MODE22)] == ("func", "func_ef", "phys")
  assert hl.AUTO_CYCLES[(hl.ECU_PCM, hl.SERVICE_MODE01)] == ("func",)


# ---------------------------------------------------------------------------------------------------------------------
# poll_once
# ---------------------------------------------------------------------------------------------------------------------
def test_poll_once_single_frame():
  clock = _FakeClock()
  sender = _FakeSender({0x9999: b"\x62\x99\x99\x2a\x00"})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x9999, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["payload"] == b"\x62\x99\x99\x2a\x00" and res["err"] is None
  assert sender.sent == [(UDS_TX_BATT, b"\x03\x22\x99\x99\x00\x00\x00\x00", UDS_BUS)]


def test_poll_once_multi_frame_sends_flow_control_and_times():
  clock = _FakeClock()
  data = bytearray(243)
  _set_bits(data, 400, 407, 42)
  sender = _FakeSender({0x202A: _reply(0x202A, bytes(data))})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x202A, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert res["ok"] and len(res["payload"]) == 246
  assert hl.decode_payload(0x202A, res["payload"])["soc_pct"] == 42
  assert sender.sent[1] == (UDS_TX_BATT, hl.FLOW_CONTROL_CTS, UDS_BUS)


def test_poll_once_pcm_target():
  clock = _FakeClock()
  sender = _FakeSender({0x2614: b"\x62\x26\x14" + bytes(20)})
  res = hl.poll_once(ecu=hl.ECU_PCM, did=0x2614, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert res["ok"] and len(res["payload"]) == 23
  assert sender.sent[0][0] == UDS_TX_PCM


def test_poll_once_nrc():
  clock = _FakeClock()
  sender = _FakeSender({0x2681: b"\x7f\x22\x31"})
  res = hl.poll_once(ecu=hl.ECU_PCM, did=0x2681, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "nrc_0x31" and res["payload"] == b"\x7f\x22\x31"


def test_poll_once_response_pending_then_reply():
  clock = _FakeClock()

  class _Sender(_FakeSender):
    def send(self, addr, data, bus):
      ok = super().send(addr, data, bus)
      if len(self.requests) == 1 and data[1] == 0x22:
        rx = hl.TARGETS[hl.ECU_BATT][1]
        self.out = [(rx, bus, f) for f in _isotp_frames(b"\x7f\x22\x78")] + self.out
      return ok

  sender = _Sender({0x2010: b"\x62\x20\x10" + bytes(36)})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2010, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["payload"][:3] == b"\x62\x20\x10"


def test_poll_once_timeout_and_send_failure():
  clock = _FakeClock()
  sender = _FakeSender({0x2012: None})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2012, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "timeout"
  assert clock.t == pytest.approx(hl.REQUEST_TIMEOUT_S, abs=0.01)

  clock = _FakeClock()
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2012, sender=_FakeSender(fail=True), recv_frames=lambda: [], clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "send_failed"


def test_poll_once_ignores_other_dids_and_buses():
  clock = _FakeClock()

  class _Sender(_FakeSender):
    def send(self, addr, data, bus):
      ok = super().send(addr, data, bus)
      if data[1] == 0x22:
        rx = hl.TARGETS[hl.ECU_BATT][1]
        stale_other_did = _isotp_frames(b"\x62\x20\x10" + bytes(36))  # reply to a different DID
        on_other_bus = _isotp_frames(b"\x62\x20\x12" + bytes(36))     # same DID, wrong bus
        self.out = [(rx, bus, f) for f in stale_other_did] + [(rx, 0, f) for f in on_other_bus] + self.out
      return ok

  sender = _Sender({0x2012: b"\x62\x20\x12" + bytes(36)})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2012, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["payload"][:3] == b"\x62\x20\x12"


def test_poll_once_sequence_error():
  clock = _FakeClock()

  class _Sender(_FakeSender):
    def send(self, addr, data, bus):
      ok = super().send(addr, data, bus)
      if data[1] == 0x22:
        rx = hl.TARGETS[hl.ECU_BATT][1]
        frames = _isotp_frames(b"\x62\x20\x2a" + bytes(243))
        self.out = [(rx, bus, f) for f in [frames[0], frames[1], frames[3]]]
      return ok

  sender = _Sender({})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x202A, sender=sender, recv_frames=sender.recv_frames, clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"].startswith("isotp:")


def test_poll_once_functional_multi_frame_fc_goes_to_responder_physical_address():
  clock = _FakeClock()
  data = bytearray(243)
  _set_bits(data, 400, 407, 77)
  sender = _FakeSender({0x202A: _reply(0x202A, bytes(data))})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x202A, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["from"] == 0x18DAF101 and len(res["payload"]) == 246
  assert sender.sent[0] == (UDS_TX_FUNC, b"\x03\x22\x20\x2a\x00\x00\x00\x00", UDS_BUS)
  assert sender.sent[1] == (UDS_TX_BATT, hl.FLOW_CONTROL_CTS, UDS_BUS)


def test_poll_once_functional_prefers_expected_responder_over_foreign():
  clock = _FakeClock()

  class _Sender(_FakeSender):
    def send(self, addr, data, bus):
      ok = super().send(addr, data, bus)
      if data[0] == 0x03 and data[1] == 0x22:
        self.out = [(0x18DAF1EF, bus, f) for f in _isotp_frames(b"\x7f\x22\x31")] + self.out
      return ok

  sender = _Sender({0x2012: _reply(0x2012, bytes(36))})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2012, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["from"] == 0x18DAF101


def test_poll_once_functional_foreign_only_reply_returned_at_deadline():
  clock = _FakeClock()

  class _Sender(_FakeSender):
    def send(self, addr, data, bus):
      ok = super().send(addr, data, bus)
      if data[0] == 0x03 and data[1] == 0x22:
        self.out = [(0x18DAF1EF, bus, f) for f in _isotp_frames(b"\x7f\x22\x31")]
      return ok

  sender = _Sender({})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x2012, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "nrc_0x31" and res["from"] == 0x18DAF1EF


def test_poll_once_mode01_functional():
  clock = _FakeClock()
  sender = _FakeSender({0x5B: b"\x41\x5b\x80"})
  res = hl.poll_once(ecu=hl.ECU_PCM, did=0x5B, service=hl.SERVICE_MODE01, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["from"] == 0x18DAF10E and res["payload"] == b"\x41\x5b\x80"
  assert sender.sent == [(UDS_TX_FUNC, b"\x02\x01\x5b\x00\x00\x00\x00\x00", UDS_BUS)]
  assert hl.decode_payload(0x5B, res["payload"], hl.SERVICE_MODE01)["bat_soc_pct"] == pytest.approx(50.2)


def test_poll_once_mode01_nrc_and_other():
  clock = _FakeClock()
  sender = _FakeSender({0x5B: b"\x7f\x01\x12"})
  res = hl.poll_once(ecu=hl.ECU_PCM, did=0x5B, service=hl.SERVICE_MODE01, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "nrc_0x12"
  # a Mode 22 positive reply to a Mode 01 request is not our reply
  clock = _FakeClock()
  sender = _FakeSender({0x5B: b"\x62\x00\x5b\x80"})
  res = hl.poll_once(ecu=hl.ECU_PCM, did=0x5B, service=hl.SERVICE_MODE01, sender=sender, recv_frames=sender.recv_frames, via="func", clock=clock, sleep=clock.sleep)
  assert not res["ok"] and res["err"] == "timeout"


def test_poll_once_func_ef_multi_frame_fc_goes_to_responder_physical_address():
  clock = _FakeClock()
  data = bytearray(243)
  _set_bits(data, 400, 407, 55)
  sender = _FakeSender({0x202A: _reply(0x202A, bytes(data))})
  res = hl.poll_once(ecu=hl.ECU_BATT, did=0x202A, sender=sender, recv_frames=sender.recv_frames, via="func_ef", clock=clock, sleep=clock.sleep)
  assert res["ok"] and res["from"] == 0x18DAF101 and len(res["payload"]) == 246
  assert sender.sent[0] == (UDS_TX_FUNC_EF, b"\x03\x22\x20\x2a\x00\x00\x00\x00", UDS_BUS)
  assert sender.sent[1] == (UDS_TX_BATT, hl.FLOW_CONTROL_CTS, UDS_BUS)


def test_physical_request_addr_maps_response_to_request():
  assert hl._physical_request_addr(0x18DAF101) == 0x18DA01F1
  assert hl._physical_request_addr(0x18DAF10E) == 0x18DA0EF1
  assert hl._physical_request_addr(0x18DAF1EF) == 0x18DAEFF1


# ---------------------------------------------------------------------------------------------------------------------
# scheduler, config, log file
# ---------------------------------------------------------------------------------------------------------------------
def test_scheduler_orders_by_due_time_and_marks_period():
  jobs = (hl.Job("batt", 0x2012, 0.5), hl.Job("pcm", 0x2614, 1.0))
  s = hl.UdsScheduler(jobs, start_s=10.0, stagger_s=0.1)
  assert s.next_due(10.0) == 0
  assert s.next_due(10.05) == 0  # still overdue, not yet marked
  s.mark(0, 10.0)
  assert s.next_due(10.05) is None
  assert s.next_due(10.1) == 1
  s.mark(1, 10.1)
  assert s.next_due(10.5) == 0
  assert s.wait_s(10.6) == 0.0  # overdue and not yet marked
  s.mark(0, 10.5, min_period_s=2.0)  # backoff: due 12.5
  assert s.wait_s(10.6) == pytest.approx(0.5)  # job 1 due at 10.1 + 1.0
  assert s.next_due(11.0) is None
  assert s.next_due(11.1) == 1  # job 1 was marked at 10.1 with a 1.0 s period
  s.mark(1, 12.2)  # due 13.2
  assert s.next_due(12.5) == 0


def test_config_enable_disable_and_jobs(tmp_path):
  cfg = tmp_path / "config.json"
  assert hl.is_enabled(cfg) is True
  assert hl.load_jobs(cfg) == hl.DEFAULT_DIDS

  cfg.write_text(json.dumps({"enabled": False}))
  assert hl.is_enabled(cfg) is False
  cfg.write_text(json.dumps({"enabled": True, "dids": [
    {"ecu": "batt", "did": "202a", "period_s": 1.5, "via": "func"},
    {"ecu": "pcm", "did": 0x2614, "period_s": 0.5},
    {"ecu": "pcm", "did": "2614", "period_s": 0.01},  # clamped to 0.1 s
    {"ecu": "pcm", "did": "2613", "period_s": 1.0, "via": "phys"},
    {"ecu": "nope", "did": "202a", "period_s": 1.0},  # unknown ECU skipped
    {"ecu": "batt", "did": "zzzz", "period_s": 1.0},  # bad DID skipped
    {"ecu": "batt", "did": "2012", "period_s": 1.0, "via": "bogus"},  # bad via skipped
    {"ecu": "pcm", "did": "5b", "period_s": 1.0, "service": 1},       # OBD Mode 01 PID
    {"ecu": "pcm", "did": "0c", "period_s": 1.0, "service": "01"},    # string service, hex
    {"ecu": "pcm", "did": "100", "period_s": 1.0, "service": 1},      # Mode 01 PID out of range skipped
    {"ecu": "batt", "did": "2012", "period_s": 1.0, "service": 2},    # bad service skipped
    {"ecu": "batt", "did": "5b", "period_s": 1.0, "service": 1},      # Mode 01 only for the PCM
    {"ecu": "pcm", "did": "5b", "period_s": 1.0, "service": 1, "via": "phys"},  # Mode 01 only via auto/func
    {"ecu": "batt", "did": "202a", "period_s": 1.0, "via": "func_ef"},
  ]}))
  assert hl.is_enabled(cfg) is True
  assert hl.load_jobs(cfg) == (
    hl.Job("batt", 0x202A, 1.5, "func"), hl.Job("pcm", 0x2614, 0.5), hl.Job("pcm", 0x2614, 0.1), hl.Job("pcm", 0x2613, 1.0, "phys"),
    hl.Job("pcm", 0x5B, 1.0, service=hl.SERVICE_MODE01), hl.Job("pcm", 0x0C, 1.0, service=hl.SERVICE_MODE01),
    hl.Job("batt", 0x202A, 1.0, "func_ef"),
  )

  (tmp_path / "disabled").write_text("")
  assert hl.is_enabled(cfg) is False
  (tmp_path / "disabled").unlink()
  cfg.write_text("{not json")
  assert hl.is_enabled(cfg) is True
  assert hl.load_jobs(cfg) == hl.DEFAULT_DIDS


def test_jsonl_log_rotates_and_writes(tmp_path):
  for i in range(5):
    (tmp_path / f"hybrid-2026010{i}-000000.jsonl").write_text("{}\n")
  log = hl.JsonlLog(tmp_path, max_files=3, wall_clock=lambda: 4102444800.0)  # 2100-01-01
  log.open()
  files = sorted(p.name for p in tmp_path.glob("hybrid-*.jsonl"))
  assert len(files) == 3 and files[0].startswith("hybrid-20260103") and files[-1].startswith("hybrid-2099")
  log.write({"t": 1.0, "ok": True})
  log.write({"t": 2.0, "ok": False})
  log.close()
  lines = (tmp_path / files[-1]).read_text().splitlines()
  assert [json.loads(x) for x in lines] == [{"t": 1.0, "ok": True}, {"t": 2.0, "ok": False}]
  log.write({"t": 3.0})  # after close: ignored
  assert len((tmp_path / files[-1]).read_text().splitlines()) == 2


def test_make_record():
  job = hl.Job(hl.ECU_BATT, 0x2012, 0.5)
  ok = hl.make_record(12.3456, job, {"ok": True, "ms": 12.5, "payload": b"\x62\x20\x12" + bytes(36), "err": None, "from": 0x18DAF101}, via="func")
  assert ok["t"] == 12.346 and ok["ecu"] == "batt" and ok["did"] == "2012" and ok["ok"] is True
  assert ok["via"] == "func" and ok["from"] == "18daf101"
  assert ok["raw"] == ("622012" + "00" * 36) and ok["dec"]["soc_pct"] == 0
  bad = hl.make_record(1.0, job, {"ok": False, "ms": 500.0, "payload": None, "err": "timeout"})
  assert bad == {"t": 1.0, "ecu": "batt", "svc": "22", "did": "2012", "ok": False, "ms": 500.0, "err": "timeout"}
  obd_job = hl.Job(hl.ECU_PCM, 0x5B, 1.0, service=hl.SERVICE_MODE01)
  rec = hl.make_record(2.0, obd_job, {"ok": True, "ms": 8.0, "payload": b"\x41\x5b\x80", "err": None, "from": 0x18DAF10E}, via="func")
  assert rec["svc"] == "01" and rec["did"] == "005b" and rec["dec"]["bat_soc_pct"] == pytest.approx(50.2)


def test_can_reader_unpacks_frames():
  frame = SimpleNamespace(address=0x18DAF101, src=1, dat=b"\x03\x7f\x22\x31")
  ev = SimpleNamespace(can=[frame])
  mod = SimpleNamespace(
    drain_sock_raw=lambda sock: [b"raw1", b"raw2"],
    log_from_bytes=lambda raw: ev,
  )
  recv = hl._make_can_reader(mod, object())
  assert recv() == [(0x18DAF101, 1, b"\x03\x7f\x22\x31")] * 2


# ---------------------------------------------------------------------------------------------------------------------
# run() loop with a fake transport
# ---------------------------------------------------------------------------------------------------------------------
def test_run_logs_ok_and_failed_polls(tmp_path):
  cfg = tmp_path / "config.json"
  cfg.write_text(json.dumps({"dids": [
    {"ecu": "batt", "did": "2012", "period_s": 0.1},
    {"ecu": "batt", "did": "202a", "period_s": 0.1},
    {"ecu": "pcm", "did": "2681", "period_s": 0.1},
  ]}))
  data = bytearray(243)
  _set_bits(data, 400, 407, 33)
  sender = _FakeSender({0x2012: _reply(0x2012, bytes(36)), 0x202A: _reply(0x202A, bytes(data)), 0x2681: b"\x7f\x22\x31"})
  clock = _FakeClock()
  stop = threading.Event()

  class _Messaging:
    def sub_sock(self, name):
      assert name == "can"
      return object()

    def drain_sock_raw(self, sock):
      frames, sender.out = sender.out, []  # the fake ECU's reply frames arrive through the raw CAN socket
      return [("raw", f) for f in frames]

    def log_from_bytes(self, raw):
      addr, src, dat = raw[1]
      return SimpleNamespace(can=[SimpleNamespace(address=addr, src=src, dat=dat)])

  def sleep(dt):
    clock.sleep(dt)
    if clock.t >= 1.0:
      stop.set()

  log_dir = tmp_path / "logs"
  hl.run(messaging_mod=_Messaging(), stop_event=stop, sender=sender, log_dir=log_dir, config_path=cfg,
         clock=clock, sleep=sleep, summary_every_s=100.0)

  files = list(log_dir.glob("hybrid-*.jsonl"))
  assert len(files) == 1
  recs = [json.loads(x) for x in files[0].read_text().splitlines()]
  by_did = {d: [r for r in recs if r["did"] == d] for d in ("2012", "202a", "2681")}
  assert all(r["ok"] and r["dec"]["soc_pct"] == 0 for r in by_did["2012"])
  assert all(r["ok"] and r["dec"]["soc_pct"] == 33 for r in by_did["202a"])
  assert all(not r["ok"] and r["err"] == "nrc_0x31" and r["raw"] == "7f2231" for r in by_did["2681"])
  assert all(len(v) >= 3 for v in by_did.values())
  # "auto" cycles through the addressing paths per ECU until one answers, then sticks to it; the responder is logged
  assert {r["via"] for r in by_did["2012"]} == {"func_ef"}
  assert {r["via"] for r in by_did["202a"]} == {"func_ef"}
  assert {r["via"] for r in by_did["2681"]} == {"func", "func_ef", "phys"}  # NRC replies do not stick
  assert all(r["from"] == ("18daf101" if r["ecu"] == "batt" else "18daf10e") for r in recs if r["ok"])
  assert any(s[0] == UDS_TX_FUNC for s in sender.sent)
  assert any(s[0] == UDS_TX_FUNC_EF for s in sender.sent)
  assert any(s[0] in (UDS_TX_BATT, UDS_TX_PCM) for s in sender.sent)
  # flow control was sent for the multi-frame 202A replies, on the HV battery ECU address, bus 1 only
  fcs = [s for s in sender.sent if s[1] == hl.FLOW_CONTROL_CTS]
  assert fcs and all(s == (UDS_TX_BATT, hl.FLOW_CONTROL_CTS, UDS_BUS) for s in fcs)
  assert all(bus == UDS_BUS for _, _, bus in sender.sent)
