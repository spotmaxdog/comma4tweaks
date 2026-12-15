import numpy as np
import pytest

from openpilot.starpilot.ui import camera_color
from openpilot.starpilot.ui.camera_color import camera_color_curve
from openpilot.starpilot.ui.onroad_bright_video import fade_alpha_at


def legacy(strength):
  rgb = np.clip((np.arange(1280) - 512) / 255, 0.0, 1.0)
  rgb *= 1.0 + 0.12 * (rgb * rgb * (3.0 - 2.0 * rgb) - 1.0)
  return np.rint(rgb * 255).astype(np.uint8)


@pytest.mark.parametrize('strength', [0.45, 0.7, 1.0])
def test_default_unchanged(strength):
  lut, sat = camera_color_curve(strength)
  assert np.array_equal(lut, legacy(strength)) and sat == strength
  assert np.array_equal(lut, camera_color_curve(strength, bright=False)[0])


@pytest.mark.parametrize('strength', [0.45, 1.0])
def test_bright_lifts_shadows_and_midtones(strength):
  dark, sat_d = camera_color_curve(strength)
  bright, sat_b = camera_color_curve(strength, bright=True)
  assert sat_d == sat_b
  assert (bright >= dark).all() and (bright > dark).any()
  assert bright[512 + 128] > dark[512 + 128]
  assert bright[512] == dark[512] and bright[512 + 255] == 255


@pytest.mark.parametrize('kwargs', [{'strength': 0.2}, {'strength': 0.0}, {'strength': None},
                                    {'strength': 1.0, 'cabin_engaged': True}, {'strength': None, 'cabin_engaged': False}])
def test_bright_ignored_outside_engaged_branch(kwargs):
  a, sa = camera_color_curve(**kwargs)
  b, sb = camera_color_curve(**kwargs, bright=True)
  assert np.array_equal(a, b) and sa == sb


def test_shader_variants():
  base = camera_color.ROAD_COLOR_SHADER
  assert "0.12 * (high" in base
  assert "0.12 * (high" not in camera_color.ROAD_COLOR_SHADER_BRIGHT
  assert "bright_video" in camera_color.ROAD_COLOR_SHADER_BRIGHTABLE and "0.12 * (high" in camera_color.ROAD_COLOR_SHADER_BRIGHTABLE


def test_fade_alpha():
  fracs = np.linspace(0, 1, 241)
  alphas = [fade_alpha_at(f) for f in fracs]
  assert all(b >= a for a, b in zip(alphas, alphas[1:]))
  assert all(fade_alpha_at(y / 240) == 0 for y in range(0, 141))
  assert fade_alpha_at(1.0) == pytest.approx(0.84)
  assert fade_alpha_at(180 / 240) == pytest.approx(0.33)
  assert fade_alpha_at(-1) == 0 and fade_alpha_at(2) == pytest.approx(0.84)
