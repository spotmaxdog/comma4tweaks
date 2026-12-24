"""Smoothed model confidence for the large (Android Auto) number."""
import time
from collections.abc import Callable

UNAVAILABLE = -0.5
SMOOTHING_S = 0.5
HOLD_S = 1.0      # the last number stays this long without fresh model data: the projection renderer is the first to wait for the CPU
MAX_STEP_S = 1.0  # model data this far apart is not smoothed over: go straight to the new value


class ConfidenceTracker:
  """Never starts from the bottom: a late frame used to reset the filter, and the number then climbed back from 0."""

  def __init__(self, clock: Callable[[], float] = time.monotonic):
    self._clock = clock
    self._drive_frame: int | None = None
    self._clear()

  def _clear(self) -> None:
    self._stamp_ns: int | None = None
    self._seen_s = 0.0
    self._last = (UNAVAILABLE, False, False, False)

  def update(self, state) -> tuple[float, bool, bool, bool]:
    """(smoothed confidence, engaged, overriding, has_value); unavailable is -0.5."""
    if state.stock_confidence_drive_frame != self._drive_frame:
      self._clear()
      self._drive_frame = state.stock_confidence_drive_frame
    now = self._clock()
    stamp = state.stock_confidence_source_stamp_ns if state.stock_confidence_source_fresh else None
    value = state.model_confidence if stamp is not None else None
    if value is None or stamp is None:
      if now - self._seen_s > HOLD_S:
        self._clear()
      return self._last
    engaged = state.model_confidence_engaged or state.lateral_active
    overriding = state.model_confidence_overriding
    shown = self._last[0]
    step = None if self._stamp_ns is None else (stamp - self._stamp_ns) / 1e9
    if not (engaged or overriding):
      shown = UNAVAILABLE
    elif shown < 0 or step is None or not 0 <= step <= MAX_STEP_S:
      shown = value
    else:
      # by the time between model frames, not drawn ones, so a slow renderer is as quick as the comma's screen
      shown += (value - shown) * step / (SMOOTHING_S + step)
    self._stamp_ns, self._seen_s = stamp, now
    self._last = (shown, engaged, overriding, True)
    return self._last
