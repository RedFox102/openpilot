"""Gear indicator: the selector position, with the engaged gear where the car publishes one (D⁴, M³)."""
from openpilot.starpilot.ui.raylib import rl

from openpilot.starpilot.ui.appearance_preferences import CameraViewChoice
from openpilot.starpilot.ui.onroad_customization import GEAR_WIDGET, placement, rgba, widget_size
from openpilot.starpilot.ui.onroad_state import AlertSize, slc_action_occludes
from openpilot.starpilot.ui.onroad_widget_style import draw_widget_frame
from openpilot.starpilot.ui.presentation import FontRole, Profile

LETTERS = {"park": "P", "reverse": "R", "neutral": "N", "drive": "D", "sport": "S", "low": "L",
           "brake": "B", "eco": "E", "manumatic": "M"}
# Positions that drive forward through numbered gears; P, R and N show the letter alone.
NUMBERED = frozenset("DSM")
MANUAL_COLOR = (250, 199, 117)
REVERSE_COLOR = (240, 149, 149)
LETTER_INK = .6  # letter cap height as a fraction of the widget height
NUMBER_SCALE = .55
GAP = .05


def gear_text(gear_shifter: str, gear_number: int = 0, manual: bool = False) -> tuple[str, str] | None:
  """(letter, number) to show, or None when the gear is unknown."""
  letter = LETTERS.get(gear_shifter)
  if letter is None:
    return None
  if letter == "D" and manual:
    letter = "M"
  number = str(gear_number) if letter in NUMBERED and type(gear_number) is int and 1 <= gear_number <= 9 else ""
  return letter, number


def render_gear(fonts, state, center_shift: float = 0) -> None:
  profile = fonts.profile
  position = placement(state.customization, profile, GEAR_WIDGET)
  if (not position["enabled"] or state.alert.size != AlertSize.NONE or
      state.appearance.camera_view == CameraViewChoice.DRIVER or state.reverse_driver_camera):
    return
  text = gear_text(state.gear_shifter, state.gear_number, state.gear_manual)
  if text is None:
    return
  width, height = widget_size(state.customization, profile, GEAR_WIDGET)
  x, y = position["x"] + center_shift, position["y"]
  if slc_action_occludes(profile, state, (x, y, x + width, y + height)):
    return
  draw_widget_frame(rl.Rectangle(x, y, width, height), state.customization, profile, GEAR_WIDGET)

  letter, number = text
  role = FontRole.BOLD
  top, bottom = fonts.vertical_ink(letter, role, 100)
  letter_size = 100 * LETTER_INK * height / max(bottom - top, 1)
  number_size = letter_size * NUMBER_SCALE
  letter_top, letter_bottom = fonts.vertical_ink(letter, role, letter_size)
  letter_left, letter_right = fonts.horizontal_ink(letter, role, letter_size)
  if number:
    number_top, _ = fonts.vertical_ink(number, role, number_size)
    number_left, number_right = fonts.horizontal_ink(number, role, number_size)
    gap = GAP * height
  else:
    number_top = number_left = number_right = gap = 0
  # Center the letter's ink in the card and line the number's ink top up with the letter's.
  ink_top = y + (height - (letter_bottom - letter_top)) / 2
  ink_left = x + (width - (letter_right - letter_left) - gap - (number_right - number_left)) / 2
  base = rl.Color(*rgba(state.customization, "text", profile, GEAR_WIDGET))
  accent = MANUAL_COLOR if letter == "M" else REVERSE_COLOR if letter == "R" else None
  color = rl.Color(*accent, base.a) if accent else base
  shadow = rl.Color(0, 0, 0, min(color.a, 170))
  offset = 2 if profile == Profile.LARGE else 1
  pieces = [(letter, letter_size, ink_left - letter_left, ink_top - letter_top)]
  if number:
    pieces.append((number, number_size, ink_left + (letter_right - letter_left) + gap - number_left, ink_top - number_top))
  for piece, size, px, py in pieces:
    fonts.draw(piece, role, size, px + offset, py + offset, shadow)
    fonts.draw(piece, role, size, px, py, color)
