from types import SimpleNamespace as NS

from openpilot.starpilot.ui import onroad_engine_info as ei


def test_engine_lines_show_speed_mpg_and_lock():
  state = NS(engine_rpm=2384.0, engine_mpg="42", engine_lock="locked")
  assert ei.engine_lines(state) == ("2380 rpm", "42 mpg  \u2699")  # locked is the gear icon
  assert ei.engine_lines(NS(engine_rpm=0.0, engine_mpg="\u26a1", engine_lock="off")) == ("0 rpm", "EV  ENGINE OFF")
  assert ei.engine_lines(NS(engine_rpm=3300.0, engine_mpg="", engine_lock="kickdown")) == ("3300 rpm", "\u2014 mpg")  # kickdown shows nothing
  assert ei.engine_lines(NS(engine_rpm=None, engine_mpg="", engine_lock="unknown")) == ("\u2014 rpm", "\u2014 mpg  \u2014")
  assert ei.engine_lines(NS(engine_rpm=float("nan"), engine_mpg="5", engine_lock="unknown")) == ("\u2014 rpm", "5 mpg  \u2014")
  assert ei.rpm_text(12345.0) == "9990 rpm"


def test_engine_parts_name_the_lockup_state_and_the_gear():
  assert ei.engine_parts(NS(engine_rpm=2384.0, engine_mpg="42", engine_lock="locked")) == ("2380 rpm", "42 mpg", "LOCKED")
  assert ei.engine_parts(NS(engine_rpm=0.0, engine_mpg="\u26a1", engine_lock="off")) == ("0 rpm", "EV", "ENGINE OFF")
  assert ei.engine_parts(NS(engine_rpm=3300.0, engine_mpg="", engine_lock="kickdown")) == ("3300 rpm", "\u2014 mpg", "")
  assert ei.GEAR == "\u2699" and ei.LOCK_COLOR["locked"] == (159, 240, 196, 255) and "kickdown" not in ei.LOCK_COLOR
