"""Smoothed model confidence shared by the compact ball/number and the large number."""
from openpilot.common.filter_simple import FirstOrderFilter


class ConfidenceTracker:
  def __init__(self, fps: float):
    self.filter = FirstOrderFilter(-0.5, 0.5, 1 / fps)
    self._drive_frame: int | None = None
    self._stamp_ns: int | None = None

  def update(self, state) -> tuple[float, bool, bool, bool]:
    """(filtered confidence, engaged, overriding, has_value). Unavailable or stale sources decay to -0.5."""
    stamp = state.stock_confidence_source_stamp_ns if state.stock_confidence_source_fresh else None
    value = state.model_confidence if stamp is not None else None
    if (value is None or state.stock_confidence_drive_frame != self._drive_frame or
        self._stamp_ns is not None and stamp is not None and
        (stamp < self._stamp_ns or stamp - self._stamp_ns > 200_000_000)):
      self.filter.x = -0.5
    self._drive_frame = state.stock_confidence_drive_frame
    self._stamp_ns = stamp
    engaged = state.model_confidence_engaged or state.lateral_active
    overriding = state.model_confidence_overriding
    target = value if value is not None and (engaged or overriding) else -0.5
    return self.filter.update(target), engaged, overriding, value is not None
