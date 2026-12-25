"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(angle-steer): the two settings as the comma 4 (mici) rows show them. Pure: no raylib, no Params, no messaging, so
tests/test_angle_steer_settings.py imports it as is. The sunnylink items (settings_ui_src/pages/vehicle.yaml) carry the
same two descriptions; the test pins them equal.
- Both settings are latched at the car start, so a row shows the stored switch and, when the car's last start latched
  something else, that the change waits for the next start.
- The rows write their own key and nothing else. Nothing here writes OnroadCycleRequested.
"""
PARAM = "ToyotaAngleSteering"
PARAM_TORQUE_FEEL = "ToyotaAngleSteeringTorqueFeel"

# the sunnylink titles
TITLE = "Angle Steering"
TITLE_TORQUE_FEEL = "Torque-Like Feel"
# the comma 4 rows: lower case and on two lines, like the other rows of the device page
ROW_TITLE = "angle\nsteering"
ROW_TITLE_TORQUE_FEEL = "torque-like\nfeel"

DESCRIPTION = "Steer by wheel-angle commands instead of steering force. Test feature. Applies at the next start."
DESCRIPTION_TORQUE_FEEL = ("With Angle Steering: the assist stays on under your hand, like today. Off: it fades at a firm push. " +
                           "Applies at the next start.")


def row_value(switch_on: bool, latched: bool) -> str:
  """The row's value line: "on" or "off", and "at next start" while the car's last start latched the other one (a change
  made since, or the first start after an update, which always runs on torque steering)."""
  word = "on" if switch_on else "off"
  return word if bool(switch_on) == bool(latched) else f"{word} at next start"


def sub_row_value(switch_on: bool, latched: bool, parent_on: bool) -> str:
  """The sub-setting's value line. With Angle Steering off it decides nothing at the next start, so the line is only what
  is stored."""
  return row_value(switch_on, latched if parent_on else switch_on)
