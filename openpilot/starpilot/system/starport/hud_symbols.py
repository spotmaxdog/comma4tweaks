"""Parked only: steps the car's head-up display through every turn symbol, to see which pictures the car draws.

Runs while FLAG exists and the car stands in park, once; then FLAG is removed. Leaving park ends it at once and the next
time in park starts it over. The text is the symbol's name and the distance its number.
"""
from __future__ import annotations

import os

from openpilot.starpilot.system.starport import nav_status as ns

FLAG = "/data/honda_hud_symbols"
EACH_S = 3.0
_L, _R, _N = ns.SIDE_LEFT, ns.SIDE_RIGHT, ns.SIDE_UNSPECIFIED
_BOTH = ((_L, " L"), (_R, " R"))
# signs that could stand for a gear (A, D-I), mpg (B) or the battery (C): does the car's font have them? The letter tells which one stayed empty
SIGNS = "\u2699\u26fd\u26a1\u263c\u00a4\u25ce\u203b\u25cf*"
_SIGNS = tuple((f"Sign {letter} {sign}", ns.EVENT_STRAIGHT, _N) for letter, sign in zip("ABCDEFGHI", SIGNS, strict=True))
SYMBOLS = (
  *_SIGNS,
  ("Straight", ns.EVENT_STRAIGHT, _N),
  *((name + end, event, side) for name, event in (
    ("Slight", ns.EVENT_SLIGHT_TURN), ("Turn", ns.EVENT_TURN), ("Sharp", ns.EVENT_SHARP_TURN), ("U-turn", ns.EVENT_U_TURN),
    ("On ramp", ns.EVENT_ON_RAMP), ("Off ramp", ns.EVENT_OFF_RAMP), ("Fork", ns.EVENT_FORK), ("Merge", ns.EVENT_MERGE),
    ("Roundabout", ns.EVENT_ROUNDABOUT_ENTER_AND_EXIT), ("Destination", ns.EVENT_DESTINATION)) for side, end in _BOTH),
  ("Merge", ns.EVENT_MERGE, _N), ("Round enter", ns.EVENT_ROUNDABOUT_ENTER, _N), ("Round exit", ns.EVENT_ROUNDABOUT_EXIT, _N),
  ("Destination", ns.EVENT_DESTINATION, _N), ("Depart", ns.EVENT_DEPART, _N), ("Name change", ns.EVENT_NAME_CHANGE, _N),
  ("Ferry boat", 16, _N), ("Ferry train", 17, _N), ("Unknown", 0, _N),
  *_SIGNS,  # again, for whoever missed the start
)


class SymbolTest:
  def __init__(self, flag: str = FLAG):
    self.flag, self.start_s, self.done = flag, None, False

  def update(self, now_s: float, parked: bool) -> dict | None:
    """The symbol to show now, or None for the usual display."""
    if self.done or not parked or not os.path.exists(self.flag):
      self.start_s = None
      return None
    if self.start_s is None:
      self.start_s = now_s
    index = int((now_s - self.start_s) / EACH_S)
    if not 0 <= index < len(SYMBOLS):
      self.done = True
      try:
        os.remove(self.flag)
      except OSError:
        pass
      return None
    name, event, side = SYMBOLS[index]
    return {'state': 'guiding', 'road': name, 'type': 'continue', 'modifier': 'straight', 'distance': index + 1.0, 'metric': False,
            'display': ((index + 1) * 1000, ns.UNIT_FEET), 'symbol': (event, side)}
