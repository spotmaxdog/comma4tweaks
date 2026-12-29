#pragma once

// Decoder for the datagrams xcpd and the hybrid UDS logger send to pandad
// (openpilot/starpilot/car/honda/xcp_tx_channel.py).
// msgq allows one publisher per endpoint and card owns `sendcan`, so XCP request frames travel over a
// local AF_UNIX datagram socket instead of a cereal service. pandad sends each accepted frame to the
// panda as soon as it arrives, so the XCP round trip is not tied to card's 100 Hz loop.
// Besides the XCP CTO on bus 1, the same channel carries read-only Mode 22 / OBD Mode 01 UDS requests and
// ISO-TP flow control to the HV battery ECU, the PCM and the functional addresses on bus 1 (the panda safety
// hook in opendbc/safety/modes/honda.h only lets Mode 22 reads, Mode 01 single-PID reads, flow control and
// exact tester present through).
//
// Wire format, little-endian, 26 bytes ('<4sQIBB8s'): magic "XTX1", mono_ns (CLOCK_MONOTONIC, the
// clock Python's time.monotonic_ns() reads), addr u32, bus u8, len u8, data[8] zero-padded.
// No cereal/capnp includes: the decoder is unit-tested standalone.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include <sys/stat.h>

constexpr uint32_t XCP_TX_CTO = 0x1EC00079;    // must equal XCP_CTO in xcp_radar_logger.py
constexpr uint32_t UDS_TX_BATT = 0x18DA01F1;  // HV battery ECU, must equal UDS_TX_BATT in xcp_tx_channel.py
constexpr uint32_t UDS_TX_PCM = 0x18DA0EF1;   // PCM, must equal UDS_TX_PCM in xcp_tx_channel.py
constexpr uint32_t UDS_TX_FUNC = 0x18DB33F1;  // functional Mode 22 / Mode 01 reads, must equal UDS_TX_FUNC in xcp_tx_channel.py
constexpr uint32_t UDS_TX_FUNC_EF = 0x18DBEFF1;  // functional Mode 22 reads, HV battery path, must equal UDS_TX_FUNC_EF in xcp_tx_channel.py
constexpr uint8_t XCP_TX_BUS = 1;             // must equal XCP_BUS in xcp_radar_logger.py
constexpr size_t XCP_TX_SIZE = 26;
constexpr uint64_t XCP_TX_STALE_NS = 1000000000ULL;  // same 1 s cutoff the sendcan path uses
constexpr uint64_t XCP_TX_FUTURE_NS = 100000000ULL;

struct XcpTxFrame {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  uint8_t data[8];
};

inline bool xcp_tx_addr_allowed(uint32_t addr) {
  return (addr == XCP_TX_CTO) || (addr == UDS_TX_BATT) || (addr == UDS_TX_PCM) || (addr == UDS_TX_FUNC) || (addr == UDS_TX_FUNC_EF);
}

inline bool parse_xcp_tx(const uint8_t *buf, size_t n, uint64_t now_mono_ns, XcpTxFrame *out) {
  if (buf == nullptr || out == nullptr || n != XCP_TX_SIZE) return false;
  if (std::memcmp(buf, "XTX1", 4) != 0) return false;
  uint64_t mono_ns = 0;
  uint32_t addr = 0;
  for (int i = 7; i >= 0; i--) mono_ns = (mono_ns << 8) | buf[4 + i];
  for (int i = 3; i >= 0; i--) addr = (addr << 8) | buf[12 + i];
  const uint8_t bus = buf[16];
  const uint8_t len = buf[17];
  if (len > 8) return false;
  if (!xcp_tx_addr_allowed(addr) || bus != XCP_TX_BUS) return false;
  if (now_mono_ns > mono_ns && now_mono_ns - mono_ns > XCP_TX_STALE_NS) return false;
  if (mono_ns > now_mono_ns && mono_ns - now_mono_ns > XCP_TX_FUTURE_NS) return false;
  out->addr = addr;
  out->bus = bus;
  out->len = len;
  std::memcpy(out->data, buf + 18, 8);
  return true;
}

inline const char *xcp_tx_default_path() {
  struct stat st;
  if (stat("/dev/shm", &st) == 0 && S_ISDIR(st.st_mode)) return "/dev/shm/honda_xcp_tx.sock";
  return "/tmp/honda_xcp_tx.sock";
}
