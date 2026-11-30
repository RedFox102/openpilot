"""i-ELOOP widget: when it shows, what it draws, and its default placement."""
import math
from dataclasses import replace
from unittest.mock import patch

import numpy as np
import pytest

from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.large_speed_geometry import WIDTH, sources_extent
from openpilot.starpilot.ui.onroad_customization import (CEM_GAUGE_WIDGET, DEFAULT_WIDGET_ORDER, GEAR_WIDGET, IELOOP_WIDGET, OPTIONAL_WIDGETS,
                                                         PROFILES, default_document, widget_size)
from openpilot.starpilot.ui.onroad_ieloop import IDLE_FLOOR_PERCENT, IeloopWidget, discharging, shear_steps, visible
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert
from openpilot.starpilot.ui.presentation import BitmapFonts, Profile, default_font_directory


def test_shear_steps_compose_an_x_shear():
  a, sx, sy, b = shear_steps(.2)
  def rot(deg):
    r = math.radians(deg)
    return np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
  np.testing.assert_allclose(rot(a) @ np.diag([sx, sy]) @ rot(b), [[1, -.2], [0, 1]], atol=1e-9)


@pytest.mark.parametrize('available,percent,regen,shown,cue', [
  (False, 80, True, False, False),  # no i-ELOOP data
  (True, 39, False, False, False),  # idle charge
  (True, IDLE_FLOOR_PERCENT, False, False, False),
  (True, IDLE_FLOOR_PERCENT + 1, False, True, True),  # draining into 12 V
  (True, 39, True, True, False),  # regen from the idle level
  (True, 90, True, True, False),
])
def test_visibility(available, percent, regen, shown, cue):
  from types import SimpleNamespace as NS
  state = NS(ieloop_available=available, ieloop_charge_percent=percent, ieloop_regen=regen)
  assert visible(state) == shown
  assert discharging(state) == cue


def test_registered_optional_and_disabled():
  for profile in PROFILES:
    assert IELOOP_WIDGET in PROFILES[profile]['widgets'] and IELOOP_WIDGET in DEFAULT_WIDGET_ORDER[profile]
    assert default_document()['layouts'][profile][IELOOP_WIDGET]['enabled'] is False
  assert IELOOP_WIDGET in OPTIONAL_WIDGETS


def test_large_default_sits_under_the_cruise_card_clear_of_neighbours():
  document = default_document()
  layout = document['layouts']['large']
  def rect(key):
    w, h = widget_size(document, 'large', key)
    return layout[key]['x'], layout[key]['y'], layout[key]['x'] + w, layout[key]['y'] + h
  ie = rect(IELOOP_WIDGET)
  card = layout['cruise_limits']
  card_bottom = card['y'] + widget_size(document, 'large', 'cruise_limits')[1] - sources_extent(document)
  assert ie[0] == card['x'] and ie[1] >= card_bottom and ie[2] <= card['x'] + WIDTH
  for other in (CEM_GAUGE_WIDGET, GEAR_WIDGET):
    o = rect(other)
    assert ie[2] <= o[0] or o[2] <= ie[0] or ie[3] <= o[1] or o[3] <= ie[1], other


@pytest.fixture
def window():
  owns_context = not rl.is_window_ready()
  if owns_context:
    rl.init_window(128, 128, 'i-ELOOP fixture')
  try:
    yield
  finally:
    if owns_context:
      rl.close_window()


def _state(**changes):
  from openpilot.starpilot.ui.layout_preview_renderer import sample_state
  document = default_document()
  for layout in document['layouts'].values():
    layout[IELOOP_WIDGET]['enabled'] = True
  return replace(sample_state('engaged', document), ieloop_available=True, **changes)


def _texts(fonts, state):
  calls = []
  with patch.object(fonts, 'draw', lambda *args: calls.append(args)):
    IeloopWidget().render(fonts, state)
  return [call[0] for call in calls if call[-1].a > 170]


@pytest.mark.parametrize('profile', [Profile.LARGE, Profile.COMPACT])
def test_draws_regen_and_drain(window, profile):
  with BitmapFonts(profile, default_font_directory()) as fonts:
    regen = _texts(fonts, _state(ieloop_charge_percent=78, ieloop_charge_level=4, ieloop_regen=True, ieloop_regen_level=8))
    assert {'i-ELOOP', '78%', 'Regen'} <= set(regen) and '12V' not in regen
    drain = _texts(fonts, _state(ieloop_charge_percent=60, ieloop_charge_level=3))
    assert {'i-ELOOP', '60%', '12V'} <= set(drain) and 'Regen' not in drain


def test_hidden_cases(window):
  with BitmapFonts(Profile.LARGE, default_font_directory()) as fonts:
    shown = _state(ieloop_charge_percent=78, ieloop_charge_level=4, ieloop_regen=True)
    disabled = replace(shown, customization=default_document())
    for state in (disabled, replace(shown, ieloop_available=False), replace(shown, ieloop_regen=False, ieloop_charge_percent=39),
                  replace(shown, alert=OnroadAlert(size=AlertSize.SMALL)), replace(shown, reverse_driver_camera=True)):
      assert _texts(fonts, state) == []
