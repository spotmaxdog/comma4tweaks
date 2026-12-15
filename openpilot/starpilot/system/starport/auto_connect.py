"""When to start and stop projection without anyone pressing Start.

The car is "present" while the comma is onroad (ignition) or has a Bluetooth
link to the chosen car (the car reached the comma's hands-free gateway, as it
does with a phone when it powers on). Pure decision logic; the supervisor feeds
it observations from its housekeeping tick and carries out the result.

* Start when the car is present, a car is chosen, Bluetooth is up, and the user
  has not stopped projection during this drive.
* Stop a session once the car has been gone for ``STOP_AFTER`` seconds, so a
  switched-off car does not leave the comma retrying and parked on its Wi-Fi.
  Sessions that never saw the car (a manual Start with the car off) are left to
  the user, as before.
* A manual Stop while a session runs holds auto-connect off until the next drive
  (the next time the comma goes onroad) or a manual Start.
"""

from __future__ import annotations

STOP_AFTER = 60.0            # car gone this long -> end the session
START_REFUSED_WAIT = 30.0    # Start refused (e.g. identity missing): wait before asking again


class AutoConnectPolicy:
  def __init__(self):
    self.suppressed = False
    self._was_onroad = False
    self._seen_present = False
    self._absent_since: float | None = None
    self._not_before = 0.0

  def manual_start(self) -> None:
    self.suppressed = False

  def manual_stop(self, running: bool) -> None:
    if running:
      self.suppressed = True

  def hold(self) -> None:
    self.suppressed = True

  def start_refused(self, now: float) -> None:
    self._not_before = now + START_REFUSED_WAIT

  def decide(self, now: float, *, enabled: bool, onroad: bool, car_link: bool, ready: bool, running: bool, linked: bool = False) -> str | None:
    """Return "start", "stop" or None."""
    if onroad and not self._was_onroad:
      self.suppressed = False  # a new drive
    self._was_onroad = onroad
    present = onroad or car_link or (running and linked)

    if running:
      if present:
        self._seen_present, self._absent_since = True, None
      elif self._seen_present:
        if self._absent_since is None:
          self._absent_since = now
        elif now - self._absent_since >= STOP_AFTER:
          return "stop"
      return None

    self._seen_present, self._absent_since = False, None
    if enabled and present and ready and not self.suppressed and now >= self._not_before:
      self._seen_present = True  # even if the car goes away before the session is seen running
      return "start"
    return None


# --- soft replug -----------------------------------------------------------
# Wired only. After the head unit dropped the cable mid-session and then never enumerates the comma again,
# cycle the gadget (detach, hold, re-attach) so the head unit sees a fresh plug-in.

REPLUG_DELAYS = (10.0, 30.0, 90.0, 90.0)   # silence needed before the 1st, 2nd, ... replug of a drive
REPLUG_FIRST_UNARMED = 45.0                # "on" without a prior failed session: stay out of the initial enumeration window
REPLUG_CAP = len(REPLUG_DELAYS)            # per drive
REPLUG_MODES = ("off", "auto", "on")
REPLUG_BLOCK_STATES = ("default", "addressed", "configured")
HEARTBEAT_EVERY = 60.0
HEARTBEAT_CAP = 20                         # per wait, so a long wait cannot grow the log without bound


AUTO_IDENTITIES = (("Honda", "tva"),)      # "auto" arms only for these (car_make, car_model); "on" is the explicit opt-in for any other


def auto_identity(labels) -> bool:
  labels = labels or {}
  return any(labels.get("car_make", "").strip().casefold() == make.casefold() and labels.get("car_model", "").strip().casefold() == model.casefold()
             for make, model in AUTO_IDENTITIES)


def replug_mode(value) -> str:
  return value if value in REPLUG_MODES else "auto"


class SoftReplugPolicy:
  """Pure decisions for the wired wait. "off": never. "auto" (default): only after a session in this drive reached
  streaming and lost the head unit without a single acknowledged frame. "on": any silent wait, after a longer first delay."""

  def __init__(self):
    self.armed = False
    self.count = 0
    self.begin_wait(0.0)

  def new_drive(self) -> None:
    self.armed, self.count = False, 0

  def arm(self) -> None:
    self.armed = True

  def disarm(self) -> None:
    """A session in this drive streamed video: the head unit works, so silence after it is just the car going away."""
    self.armed = False

  def begin_wait(self, now: float) -> None:
    self.wait_started = self.idle_since = now
    self.last_state = ""
    self._beats = 0
    self._next_beat = now + HEARTBEAT_EVERY

  def note_state(self, now: float, state: str) -> None:
    """Any USB activity restarts the silence clock."""
    self.idle_since = now
    self.last_state = state

  def poll(self, now: float, *, mode: str, onroad: bool, gadget_state: str, raw_state: str | None = None) -> tuple[str, dict] | None:
    """("heartbeat", fields), ("replug", fields) or None."""
    fired = self._replug_due(now, mode, onroad, gadget_state, raw_state)
    if fired is not None:
      return fired
    if now >= self._next_beat and self._beats < HEARTBEAT_CAP:
      self._beats += 1
      self._next_beat = now + HEARTBEAT_EVERY
      return "heartbeat", {"waited_s": round(now - self.wait_started, 1), "last_usb_state": self.last_state,
                           "gadget_state": gadget_state, "raw_state": raw_state or "", "replugs": self.count, "onroad": onroad, "armed": self.armed}
    return None

  def _replug_due(self, now, mode, onroad, gadget_state, raw_state=None):
    mode = replug_mode(mode)
    if mode == "off" or not onroad or self.count >= REPLUG_CAP:
      return None
    if raw_state is None:   # only the coarse state is known: any attached state may be an enumeration in progress
      if gadget_state in ("CONNECTED", "CONFIGURED"):
        return None
    elif gadget_state == "CONFIGURED" or raw_state in REPLUG_BLOCK_STATES:
      return None   # a live link, or the host mid-enumeration. "powered" (VBUS, the host never resets us) is the stuck case and may be cycled
    if mode == "auto" and not self.armed:
      return None
    delay = REPLUG_DELAYS[self.count]
    if self.count == 0 and not self.armed:
      delay = REPLUG_FIRST_UNARMED
    silent = now - self.idle_since
    if silent < delay:
      return None
    self.count += 1
    self.idle_since = now
    return "replug", {"attempt": self.count, "of": REPLUG_CAP, "reason": "armed_after_streaming_loss" if self.armed else "silent_wait",
                      "waited_s": round(now - self.wait_started, 1), "silent_s": round(silent, 1), "last_usb_state": self.last_state}
