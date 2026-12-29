from types import SimpleNamespace as NS

from openpilot.starpilot.ui import onroad_engine_info as ei


def test_engine_line_shows_mpg_and_the_lockup_indicator():
  assert ei.engine_line(NS(engine_rpm=2384.0, engine_mpg="42", engine_lock="locked")) == "42 mpg  \u2699"  # locked is the gear icon
  assert ei.engine_line(NS(engine_rpm=0.0, engine_mpg="\u26a1", engine_lock="off")) == "EV  ENGINE OFF"
  assert ei.engine_line(NS(engine_rpm=3300.0, engine_mpg="", engine_lock="kickdown")) == "\u2014 mpg"  # kickdown shows nothing
  assert ei.engine_line(NS(engine_rpm=None, engine_mpg="", engine_lock="unknown")) == "\u2014 mpg  \u2014"
  assert ei.engine_line(NS(engine_rpm=float("nan"), engine_mpg="5", engine_lock="unknown")) == "5 mpg  \u2014"


def test_engine_parts_name_the_lockup_indicator_and_the_gear():
  assert ei.engine_parts(NS(engine_rpm=2384.0, engine_mpg="42", engine_lock="locked")) == ("42 mpg", "\u2699")
  assert ei.engine_parts(NS(engine_rpm=0.0, engine_mpg="\u26a1", engine_lock="off")) == ("EV", "ENGINE OFF")
  assert ei.engine_parts(NS(engine_rpm=3300.0, engine_mpg="", engine_lock="kickdown")) == ("\u2014 mpg", "")
  assert ei.GEAR == "\u2699" and ei.LOCK_COLOR["locked"] == (159, 240, 196, 255) and "kickdown" not in ei.LOCK_COLOR
  assert ei.RPM_FULL == 6000.0 and ei.RPM_COLOR == (199, 174, 247, 255)


def test_bar_values_are_written_with_their_units():
  assert ei.rpm_text(2384.0) == "2380 rpm" and ei.rpm_text(None) == "\u2014 rpm" and ei.rpm_text(12345.0) == "9990 rpm"
  assert ei.kw_text(24.4) == "24 kW" and ei.kw_text(0.2) == "0 kW" and ei.kw_text(None) == "\u2014 kW"
  assert ei.kw_text(-6.4, signed=True) == "-6 kW" and ei.kw_text(8.0, signed=True) == "+8 kW" and ei.kw_text(-0.2, signed=True) == "0 kW"
