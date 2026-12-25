"""
HL-FEAT(weather-caution): "the gap is locked" outside the planner (weather_caution/gap_lock.py).

  the rule      gap_locked / shown_gap / gap_press / caution_label on their truth tables, and on a longitudinalPlanSP the
                real engine filled
  the readers   controlsd's dash bars, selfdrived's distance button and the screen's gap bars use those functions, and
                the saved setting is written in one place only: the button's not-locked branch (source-text checks:
                selfdrived cannot be imported on a plain checkout)
  the alerts    the "... / Driving Cautiously" announcements and "Following Distance Locked"
  frozen        caution_frozen: the level comes from the road weather and is held without a verdict
unittest.TestCase with setUp only (runs under the on-device shim too); nothing here touches Params.
"""
import ast
import os
import sys
import types
import unittest
from types import SimpleNamespace as NS

try:  # on-device / CI the compiled libparams_c exists; locally, stub params before importing
  from openpilot.common.params import Params  # noqa: F401
except (ImportError, OSError):  # OSError: ctypes dlopen of libparams_c fails on an unbuilt tree
  def _stub_native(name):
    mod = types.ModuleType(name)
    mod.__getattr__ = lambda attr: type(attr, (), {"__init__": lambda self, *a, **k: None})  # ty: ignore[invalid-assignment]
    sys.modules[name] = mod
    return mod

  params_stub = _stub_native("openpilot.common.params")
  params_stub.Params = type("Params", (), {"get": lambda *a, **k: None, "get_bool": lambda *a, **k: False})
  params_stub.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
  _stub_native("msgq.ipc_pyx")
  _stub_native("msgq._ipc")

import openpilot
from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import gap_lock as G
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution import road_input as RI
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.weather_caution import Level, Reason
from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.tests.helpers import Rig
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
CONTROLSD = os.path.join(OPENPILOT, "selfdrive", "controls", "controlsd.py")
CONTROLSD_EXT = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")
SELFDRIVED = os.path.join(OPENPILOT, "selfdrive", "selfdrived", "selfdrived.py")
LONG_INDICATOR = os.path.join(OPENPILOT, "selfdrive", "ui", "mici", "onroad", "long_indicator.py")
GAP_LOCK = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "controls", "lib", "weather_caution", "gap_lock.py")
SERVICE = "longitudinalPlanSP"
AGGRESSIVE, STANDARD, RELAXED = 0, 1, 2
EventNameSP = custom.OnroadEventSP.EventName
ET = ev_sp.ET


def _read(path):
  with open(path) as f:
    return f.read()


class FakeSM(dict):
  def __init__(self, alive=True, **weather):
    super().__init__()
    self.alive = {SERVICE: alive}
    msg = custom.LongitudinalPlanSP.new_message()
    for k, v in weather.items():
      setattr(msg.weatherCaution, k, v)
    self[SERVICE] = msg.as_reader()


class TestRule(unittest.TestCase):
  def test_the_numbers(self):
    self.assertEqual(G.RELAXED, int(log.LongitudinalPersonality.relaxed))
    self.assertEqual(G.SETTINGS, len(log.LongitudinalPersonality.schema.enumerants))
    self.assertEqual(G.SERVICE, SERVICE)
    self.assertEqual(set(G.LABELS), {Level.WET, Level.ICY, Level.SLIP, Level.HEAVY_WATER})
    self.assertEqual((G.REASON_ROAD_WEATHER, G.ROAD_FROZEN), (Reason.ROAD_WEATHER, RI.FROZEN))

  def test_a_message_counts_as_live_for_half_a_second(self):
    # the message hub calls a service alive while its last message is younger than 10 periods
    self.assertEqual(SERVICE_LIST[SERVICE].frequency, 20.0)

  def test_locked_needs_the_flag_in_a_live_message(self):
    self.assertTrue(G.gap_locked(FakeSM(gapLocked=True)))
    self.assertFalse(G.gap_locked(FakeSM(gapLocked=False)))
    self.assertFalse(G.gap_locked(FakeSM(alive=False, gapLocked=True)))
    self.assertFalse(G.gap_locked(FakeSM()))

  def test_anything_unreadable_is_not_locked(self):
    no_service = FakeSM(gapLocked=True)
    del no_service[SERVICE]
    no_alive = FakeSM(gapLocked=True)
    no_alive.alive = {}
    for sm in (None, {}, object(), no_service, no_alive, NS(alive={SERVICE: True})):
      self.assertFalse(G.gap_locked(sm))
      self.assertEqual(G.shown_gap(sm, AGGRESSIVE), AGGRESSIVE)
      self.assertEqual(G.gap_press(sm, STANDARD), (AGGRESSIVE, False))
      self.assertEqual(G.caution_label(sm), "")

  def test_shown_gap(self):
    for setting in (AGGRESSIVE, STANDARD, RELAXED):
      self.assertEqual(G.shown_gap(FakeSM(gapLocked=True), setting), RELAXED)
      self.assertEqual(G.shown_gap(FakeSM(gapLocked=False), setting), setting)
      self.assertEqual(G.shown_gap(FakeSM(alive=False, gapLocked=True), setting), setting)

  def test_a_press_while_not_locked_steps_down_as_before(self):
    sm = FakeSM(gapLocked=False)
    self.assertEqual([G.gap_press(sm, p) for p in (RELAXED, STANDARD, AGGRESSIVE)],
                     [(STANDARD, False), (AGGRESSIVE, False), (RELAXED, False)])

  def test_a_press_while_locked_changes_nothing(self):
    sm = FakeSM(gapLocked=True)
    for setting in (AGGRESSIVE, STANDARD, RELAXED):
      self.assertEqual(G.gap_press(sm, setting), (setting, True))

  def test_labels(self):
    for level, text in (("wet", "Wet Roads"), ("icy", "Icy Roads"), ("slip", "Slippery Roads"), ("heavyWater", "Heavy Rain"),
                        ("normal", "")):
      self.assertEqual(G.caution_label(FakeSM(level=level)), text)
    self.assertEqual(G.caution_label(FakeSM(alive=False, level="slip")), "")

  def test_the_module_imports_nothing(self):
    tree = ast.parse(_read(GAP_LOCK))
    self.assertEqual([n for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))], [])

  def test_frozen_needs_the_road_weather_as_the_reason_and_the_held_state(self):
    self.assertTrue(G.caution_frozen(FakeSM(level="icy", reason="roadWeather", roadState="frozen")))
    self.assertFalse(G.caution_frozen(FakeSM(level="icy", reason="roadWeather", roadState="fresh")))
    self.assertFalse(G.caution_frozen(FakeSM(level="slip", reason="slip", roadState="frozen")))     # the slip level is the car's own
    self.assertFalse(G.caution_frozen(FakeSM(level="icy", reason="forced", roadState="frozen")))
    self.assertFalse(G.caution_frozen(FakeSM(alive=False, level="icy", reason="roadWeather", roadState="frozen")))
    for state in ("off", "noMessage", "noVerdict", "fault"):
      self.assertFalse(G.caution_frozen(FakeSM(level="icy", reason="roadWeather", roadState=state)), state)

  def test_frozen_on_anything_unreadable_is_false(self):
    no_alive = FakeSM(reason="roadWeather", roadState="frozen")
    no_alive.alive = {}
    for sm in (None, {}, object(), no_alive, NS(alive={SERVICE: True})):
      self.assertFalse(G.caution_frozen(sm))


class TestOnTheEnginesOwnMessage(unittest.TestCase):
  """The planner's real fill(), through bytes, read by the three functions."""

  def _sm(self, rig):
    msg = custom.LongitudinalPlanSP.new_message()
    rig.wc.fill(msg)
    sm = FakeSM()
    sm[SERVICE] = custom.LongitudinalPlanSP.from_bytes(msg.to_bytes()).__enter__()
    return sm

  def test_a_slip_locks_and_ten_minutes_later_unlocks(self):
    rig = Rig()
    rig.step()
    sm = self._sm(rig)
    self.assertEqual((G.gap_locked(sm), G.shown_gap(sm, AGGRESSIVE), G.caution_label(sm)), (False, AGGRESSIVE, ""))
    rig.slip()
    sm = self._sm(rig)
    self.assertEqual((G.gap_locked(sm), G.shown_gap(sm, AGGRESSIVE), G.caution_label(sm)), (True, RELAXED, "Slippery Roads"))
    self.assertEqual(G.gap_press(sm, AGGRESSIVE), (AGGRESSIVE, True))
    rig.seconds(600.0)
    sm = self._sm(rig)
    self.assertEqual((G.gap_locked(sm), G.shown_gap(sm, AGGRESSIVE), G.caution_label(sm)), (False, AGGRESSIVE, ""))
    self.assertEqual(G.gap_press(sm, AGGRESSIVE), (RELAXED, False))

  def test_forced_levels_carry_their_own_words(self):
    for forced, text, locked in ((Level.WET, "Wet Roads", False), (Level.HEAVY_WATER, "Heavy Rain", True),
                                 (Level.ICY, "Icy Roads", True), (Level.SLIP, "Slippery Roads", True)):
      rig = Rig(forced=forced)
      rig.step()
      sm = self._sm(rig)
      self.assertEqual((G.gap_locked(sm), G.caution_label(sm), G.caution_level(sm)), (locked, text, forced))
      self.assertFalse(G.caution_frozen(sm))

  def test_at_the_wet_level_the_button_works_as_always(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_WET)
    rig.step()
    sm = self._sm(rig)
    self.assertEqual((G.gap_locked(sm), G.caution_level(sm)), (False, Level.WET))
    self.assertEqual([G.gap_press(sm, p) for p in (RELAXED, STANDARD, AGGRESSIVE)],
                     [(STANDARD, False), (AGGRESSIVE, False), (RELAXED, False)])
    for setting in (AGGRESSIVE, STANDARD, RELAXED):
      self.assertEqual(G.shown_gap(sm, setting), setting)

  def test_heavy_rain_and_an_icy_road_lock_it(self):
    for theirs, text in ((R.LEVEL_HEAVY_WATER, "Heavy Rain"), (R.LEVEL_ICY, "Icy Roads")):
      rig = Rig(road=True)
      rig.answer(theirs)
      rig.step()
      sm = self._sm(rig)
      self.assertEqual((G.gap_locked(sm), G.shown_gap(sm, AGGRESSIVE), G.caution_label(sm)), (True, RELAXED, text))
      self.assertEqual(G.gap_press(sm, AGGRESSIVE), (AGGRESSIVE, True))
      self.assertFalse(G.caution_frozen(sm))

  def test_a_held_road_level_reads_frozen_and_stays_locked(self):
    rig = Rig(road=True)
    rig.answer(R.LEVEL_ICY)
    rig.step()
    rig.silence()
    rig.seconds(30.0)
    sm = self._sm(rig)
    self.assertEqual((G.gap_locked(sm), G.caution_label(sm), G.caution_frozen(sm)), (True, "Icy Roads", True))
    rig.slip()                                    # a slip on top of it: the level shown is the car's own, at full strength
    self.assertFalse(G.caution_frozen(self._sm(rig)))

  def test_switch_off_never_locks(self):
    rig = Rig(on=False)
    rig.step(lamp=1)
    self.assertFalse(G.gap_locked(self._sm(rig)))


class TestReaders(unittest.TestCase):
  def test_controlsd_shows_the_locked_gap_on_the_dash(self):
    src = _read(CONTROLSD)
    line = "hudControl.leadDistanceBars = shown_gap(self.sm, self.sm['selfdriveState'].personality.raw) + 1"
    self.assertEqual(src.count(line), 1)
    self.assertEqual(src.count("leadDistanceBars"), 1)
    self.assertIn("from openpilot.sunnypilot.selfdrive.controls.lib.weather_caution.gap_lock import shown_gap  # HL-FEAT(weather-caution)", src)
    for ln in src.splitlines():
      if "shown_gap" in ln or "weather-caution" in ln:
        self.assertIn("HL-FEAT(weather-caution)", ln)

  def test_controlsd_subscribes_only_where_openpilot_controls_the_speed(self):
    tree = ast.parse(_read(CONTROLSD_EXT))
    adds = [n for n in ast.walk(tree) if isinstance(n, ast.If) and "'longitudinalPlanSP'" in ast.unparse(n)]
    self.assertEqual(len(adds), 1)
    self.assertEqual(ast.unparse(adds[0].test), "CP.openpilotLongitudinalControl")
    self.assertEqual([ast.unparse(s) for s in adds[0].body], ["self.sm_services_ext.append('longitudinalPlanSP')"])
    self.assertEqual(_read(CONTROLSD_EXT).count("longitudinalPlanSP'"), 1)

  def test_the_screen_bars_follow_the_lock(self):
    src = _read(LONG_INDICATOR)
    self.assertEqual(src.count("personality = shown_gap(ui_state.sm, personality)  # HL-FEAT(weather-caution)"), 1)
    i = src.index("personality = ui_state.sm['selfdriveState'].personality.raw if live else ui_state.personality_param")
    j = src.index("personality = shown_gap(ui_state.sm, personality)")
    k = src.index("i <= personality + 1")
    self.assertTrue(i < j < k)

  def test_selfdrived_ignores_a_press_while_locked_and_never_writes_the_setting_then(self):
    src = _read(SELFDRIVED)
    tree = ast.parse(src)
    press = [n for n in ast.walk(tree) if isinstance(n, ast.If) and "gapAdjustCruise" in ast.unparse(n.test)]
    self.assertEqual(len(press), 1)
    body = press[0].body
    first = ast.unparse(body[0]).replace("(self.personality, gap_refused)", "self.personality, gap_refused")
    self.assertEqual(first, "self.personality, gap_refused = gap_press(self.sm, self.personality)")
    self.assertEqual(len(body), 2)
    branch = body[1]
    self.assertIsInstance(branch, ast.If)
    self.assertEqual(ast.unparse(branch.test), "gap_refused")
    self.assertEqual([ast.unparse(s) for s in branch.body], ["self.events_sp.add(custom.OnroadEventSP.EventName.weatherCautionGapLocked)"])
    self.assertEqual([ast.unparse(s) for s in branch.orelse],
                     ["self.params.put('LongitudinalPersonality', self.personality)", "self.events.add(EventName.personalityChanged)"])

  def test_the_saved_gap_is_written_in_that_one_place(self):
    src = _read(SELFDRIVED)
    self.assertEqual(src.count("put('LongitudinalPersonality'"), 1)
    self.assertEqual(src.count("LongitudinalPersonality'") + src.count('LongitudinalPersonality"'), 3)   # the load, the write, the poll
    self.assertEqual(src.count("gap_press("), 1)
    self.assertNotIn("(self.personality - 1) % 3", src)   # the step is gap_lock.gap_press's

  def test_selfdrived_reads_the_planners_message(self):
    self.assertIn("'longitudinalPlanSP'", _read(SELFDRIVED))


class TestAlerts(unittest.TestCase):
  def _alert(self, name):
    entry = ev_sp.EVENTS_SP[name]
    self.assertEqual(list(entry), [ET.PERMANENT])   # shown whatever the engagement state, and it blocks nothing
    return entry[ET.PERMANENT]

  def test_the_four_announcements(self):
    for name, title in ((EventNameSP.weatherCautionWet, "Wet Roads"), (EventNameSP.weatherCautionIcy, "Icy Roads"),
                        (EventNameSP.weatherCautionSlip, "Slippery Roads"), (EventNameSP.weatherCautionHeavyWater, "Heavy Rain")):
      a = self._alert(name)
      self.assertEqual((a.alert_text_1, a.alert_text_2), (title, "Driving Cautiously"))
      self.assertEqual((a.alert_status, a.alert_size), (ev_sp.AlertStatus.userPrompt, ev_sp.AlertSize.mid))
      self.assertEqual((a.audible_alert, a.visual_alert), (ev_sp.AudibleAlert.prompt, ev_sp.VisualAlert.none))
      self.assertEqual(a.duration, int(0.2 / 0.01))   # up for as long as the planner raises the event (5 s), no longer
      self.assertEqual(a.priority, ev_sp.Priority.LOW)

  def test_the_slip_pause_alerts_stay_on_top(self):
    ours = self._alert(EventNameSP.weatherCautionSlip).priority
    for name in (EventNameSP.slipSteeringPaused, EventNameSP.slipCruiseCanceled):
      self.assertGreater(ev_sp.EVENTS_SP[name][ET.PERMANENT].priority, ours)

  def test_the_locked_alert_names_the_level(self):
    make = self._alert(EventNameSP.weatherCautionGapLocked)
    a = make(None, None, FakeSM(gapLocked=True, level="slip"), False, 0, "relaxed")
    self.assertEqual((a.alert_text_1, a.alert_text_2), ("Following Distance Locked", "Slippery Roads"))
    self.assertEqual(a.audible_alert, ev_sp.AudibleAlert.none)
    self.assertEqual(a.duration, int(2.0 / 0.01))
    a = make(None, None, FakeSM(gapLocked=True, level="heavyWater"), False, 0, "relaxed")
    self.assertEqual((a.alert_text_1, a.alert_text_2), ("Following Distance Locked", "Heavy Rain"))
    a = make(None, None, FakeSM(gapLocked=True, level="icy"), False, 0, "relaxed")
    self.assertEqual(a.alert_text_2, "Icy Roads")

  def test_the_heavy_rain_alert_through_the_alert_manager_for_its_five_seconds(self):
    # the planner raises the event on 100 model frames in a row; the alert is up for exactly as long, with one chime
    import copy
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    am = AlertManager()
    alert = copy.copy(self._alert(EventNameSP.weatherCautionHeavyWater))
    alert.alert_type, alert.event_type = f"weatherCautionHeavyWater/{ET.PERMANENT}", ET.PERMANENT   # as Events.create_alerts does
    shown = []
    frame = 0
    for step in range(700):               # 100 Hz: the event for 5 s, then 2 s without it
      if step < 500:
        am.add_many(frame, [alert])
      am.process_alerts(frame, set())
      shown.append((am.current_alert.alert_text_1, am.current_alert.alert_text_2))
      frame += 1
    up = [i for i, texts in enumerate(shown) if texts == ("Heavy Rain", "Driving Cautiously")]
    self.assertEqual(up[0], 0)
    self.assertTrue(500 <= len(up) <= 500 + int(0.2 / 0.01) + 1, len(up))
    self.assertEqual(up, list(range(len(up))))
    self.assertEqual(shown[-1], ("", ""))

  def test_the_locked_alert_without_a_readable_level_still_shows(self):
    make = self._alert(EventNameSP.weatherCautionGapLocked)
    a = make(None, None, None, False, 0, "relaxed")
    self.assertEqual((a.alert_text_1, a.alert_text_2), ("Following Distance Locked", ""))

  def test_the_events_are_in_the_schema(self):
    names = dict(EventNameSP.schema.enumerants)
    self.assertEqual([names[n] for n in ("weatherCautionWet", "weatherCautionIcy", "weatherCautionSlip", "weatherCautionGapLocked")],
                     [40, 41, 42, 43])
    self.assertEqual(names["weatherCautionHeavyWater"], 49)


if __name__ == "__main__":
  unittest.main()
