"""HL-FEAT(road-weather): what the driver is shown (the start-of-drive notice and the drum item), the message itself and
the real alert path. Plain unittest; the alert manager and the event table are the real ones, nothing is sent."""
import ast
import os
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.sunnypilot.road_weather import notice as N
from openpilot.sunnypilot.road_weather import road_weatherd as D
from openpilot.sunnypilot.road_weather import rules as R
from openpilot.sunnypilot.road_weather.tests.test_daemon import Rig
from openpilot.sunnypilot.selfdrive.selfdrived import events as ev_sp
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, Priority

EVENT = custom.OnroadEventSP.EventName.roadWeatherAllowance
AlertStatus = log.SelfdriveState.AlertStatus
AlertSize = log.SelfdriveState.AlertSize


class Sm:
  """What the notice reads of a SubMaster: recv_frame, alive and the message."""

  def __init__(self, notice=False, paused=False, left=2960, received=True, alive=True):
    self.msg = NS(allowanceNotice=notice, allowancePaused=paused, accessesLeft=left)
    self.recv_frame = {N.SERVICE: 5 if received else 0}
    self.alive = {N.SERVICE: alive}

  def __getitem__(self, name):
    return {N.SERVICE: self.msg}[name]


class TestNotice(unittest.TestCase):
  def test_wanted_needs_a_message_that_asks_for_it(self):
    self.assertTrue(N.wanted(Sm(notice=True)))
    self.assertFalse(N.wanted(Sm(notice=False)))
    self.assertFalse(N.wanted(Sm(notice=True, received=False)))

  def test_the_two_lines(self):
    self.assertEqual(N.lines(Sm(left=2960)), ("Road Weather", "2,960 Accesses Left"))
    self.assertEqual(N.lines(Sm(left=500, paused=True)), ("Road Weather Paused", "500 Accesses Left"))
    self.assertEqual(N.lines(Sm(left=0, paused=True)), ("Road Weather Paused", "0 Accesses Left"))

  def test_once_per_drive_after_the_start_notice_has_gone(self):
    latch, sm = N.Latch(), Sm(notice=True)
    self.assertFalse(latch.update(sm, N.AFTER_S - 0.01, True))
    self.assertFalse(latch.update(sm, 60.0, False))            # not before selfdrived is initialised
    self.assertTrue(latch.update(sm, 60.0, True))
    for t in (60.01, 61.0, 5000.0):
      self.assertFalse(latch.update(sm, t, True))

  def test_no_notice_without_the_flag_however_long(self):
    latch = N.Latch()
    for t in range(0, 4000, 7):
      self.assertFalse(latch.update(Sm(notice=False), float(t), True))
    self.assertFalse(latch.shown)

  def test_a_message_that_comes_late_still_gets_its_notice(self):
    latch = N.Latch()
    self.assertFalse(latch.update(Sm(notice=True, received=False), 30.0, True))
    self.assertTrue(latch.update(Sm(notice=True), 45.0, True))

  def test_nothing_here_raises(self):
    for broken in (None, object(), NS(recv_frame={}, alive={}), NS(recv_frame={N.SERVICE: 1}, alive={N.SERVICE: True})):
      self.assertFalse(N.wanted(broken))
      self.assertFalse(N.paused(broken))
      self.assertEqual(N.lines(broken), ("Road Weather", ""))
      self.assertFalse(N.Latch().update(broken, 100.0, True))
    self.assertFalse(N.Latch().update(Sm(notice=True), None, True))
    self.assertEqual(N.lines(Sm(left="many")), ("Road Weather", ""))

  def test_the_module_imports_nothing(self):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "notice.py")) as f:
      tree = ast.parse(f.read())
    self.assertEqual([n for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))], [])


class TestDrumItem(unittest.TestCase):
  def test_up_while_a_live_message_says_paused(self):
    self.assertTrue(N.paused(Sm(paused=True)))
    self.assertFalse(N.paused(Sm(paused=False)))
    self.assertFalse(N.paused(Sm(paused=True, alive=False)))      # the program is not running: nothing to show

  def test_the_words(self):
    self.assertEqual((N.DRUM_WORD, N.DRUM_LINE, N.AMBER), ("weather", "paused", (255, 175, 3)))


class TestRealAlert(unittest.TestCase):
  def setUp(self):
    self.sm = Sm(notice=True, left=2960)
    self.args = [None, None, self.sm, False, 0, 0]       # CP, CS, sm, metric, soft_disable_time, personality

  def alerts(self, frames_with_event=1):
    """The event for the first frames, then nothing: (frame, alert) for every frame an alert of ours is up."""
    am, seen = AlertManager(), []
    for frame in range(int(10.0 / DT_CTRL)):
      events = ev_sp.EventsSP()
      if frame < frames_with_event:
        events.add(EVENT)
      am.add_many(frame, events.create_alerts([ET.PERMANENT], self.args))
      am.process_alerts(frame, set())
      if am.current_alert.alert_text_1:
        seen.append((frame, am.current_alert))
    return seen

  def test_the_event_has_an_entry_for_the_permanent_type_only(self):
    self.assertEqual(list(ev_sp.EVENTS_SP[EVENT].keys()), [ET.PERMANENT])

  def test_one_frame_of_the_event_is_six_seconds_on_the_screen(self):
    seen = self.alerts()
    self.assertEqual(seen[0][0], 0)
    self.assertAlmostEqual(len(seen) * DT_CTRL, N.SHOW_S, delta=0.05)
    self.assertEqual([frame for frame, _ in seen], list(range(len(seen))))       # in one piece

  def test_what_it_says_and_how(self):
    alert = self.alerts()[0][1]
    self.assertEqual((alert.alert_text_1, alert.alert_text_2), ("Road Weather", "2,960 Accesses Left"))
    self.assertEqual((alert.alert_status, alert.alert_size), (AlertStatus.normal, AlertSize.mid))
    self.assertEqual(alert.priority, Priority.LOWER)
    self.assertEqual(alert.audible_alert, ev_sp.AudibleAlert.none)
    self.assertEqual(alert.visual_alert, ev_sp.VisualAlert.none)

  def test_paused_wording(self):
    self.sm.msg.allowancePaused, self.sm.msg.accessesLeft = True, 480
    alert = self.alerts()[0][1]
    self.assertEqual((alert.alert_text_1, alert.alert_text_2), ("Road Weather Paused", "480 Accesses Left"))

  def test_the_callback_survives_a_broken_message(self):
    self.args[2] = object()
    alert = self.alerts()[0][1]
    self.assertEqual((alert.alert_text_1, alert.alert_text_2), ("Road Weather", ""))

  def test_the_event_is_the_one_selfdrived_raises(self):
    # the table is indexed with the event's number: an event without an entry would stop selfdrived the day it is raised
    self.assertEqual(custom.OnroadEventSP.EventName.schema.enumerants["roadWeatherAllowance"], 44)
    self.assertIn(EVENT.raw if hasattr(EVENT, "raw") else EVENT, ev_sp.EVENTS_SP)
    events = ev_sp.EventsSP()
    events.add(EVENT)
    self.assertEqual(len(events.create_alerts([ET.PERMANENT], self.args)), 1)
    for other in (ET.ENABLE, ET.NO_ENTRY, ET.WARNING, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE, ET.USER_DISABLE, ET.PRE_ENABLE, ET.OVERRIDE_LATERAL,
                  ET.OVERRIDE_LONGITUDINAL):
      self.assertEqual(events.create_alerts([other], self.args), [], other)     # never part of engaging, never a reason to disengage


class TestMessage(unittest.TestCase):
  def test_the_service_is_logged_and_kept_out_of_the_small_log(self):
    service = SERVICE_LIST[N.SERVICE]
    self.assertEqual((service.should_log, service.frequency, service.decimation), (True, 1.0, None))

  def test_the_message_builds_under_its_service_name(self):
    msg = messaging.new_message(N.SERVICE)
    self.assertEqual(msg.which(), N.SERVICE)
    reader = getattr(msg.as_reader(), N.SERVICE)       # what a subscriber holds before the first message arrives
    self.assertEqual((reader.allowanceNotice, reader.allowancePaused, reader.accessesLeft), (False, False, 0))

  def test_it_kept_the_reserved_slot_and_the_structs_id(self):
    field = log.Event.schema.fields[N.SERVICE]
    self.assertEqual(field.proto.discriminantValue, log.Event.schema.fields["stopLineSP"].proto.discriminantValue + 1)   # slot 18 is HL-FEAT(stop-line)
    self.assertEqual(custom.RoadWeatherSP.schema.node.id, 0xa4f1eb3323f5f582)
    self.assertNotIn("customReserved19", log.Event.schema.fields)

  def test_a_real_pass_fills_every_field_and_nothing_else(self):
    rig = Rig()
    rig.drive(10, speed=10.0)
    fields = rig.out
    self.assertEqual(sorted(fields), sorted(custom.RoadWeatherSP.schema.fields))
    msg = messaging.new_message(N.SERVICE)
    D.fill(msg.roadWeatherSP, fields)
    got = msg.roadWeatherSP
    self.assertEqual((got.usable, str(got.condition), str(got.shadowLevel), str(got.lastResult), got.rulesVersion),
                     (True, "dry", "normal", "answer", R.RULES_VERSION))
    self.assertEqual((got.accessesLeft, got.accessesLimit, got.serviceRemaining, got.summaryIndex), (14990, 15000, -1, -1))
    self.assertNotEqual(got.roadTempC, got.roadTempC)        # not stated in this answer: NaN, not 0
    msg.to_bytes()

  def test_a_pass_before_any_answer_fills_the_message_too(self):
    msg = messaging.new_message(N.SERVICE)
    D.fill(msg.roadWeatherSP, Rig().tick(position=False))
    self.assertEqual((str(msg.roadWeatherSP.block), str(msg.roadWeatherSP.condition), msg.roadWeatherSP.lastError), ("noPosition", "unknown", ""))

  def test_the_enums_follow_the_rules_numbers(self):
    S = custom.RoadWeatherSP
    pairs = [
      (S.Block, {"none": R.BLOCK_NONE, "noKey": R.BLOCK_NO_KEY, "countFile": R.BLOCK_COUNT_FILE, "secondCopy": R.BLOCK_SECOND_COPY,
                 "denied": R.BLOCK_DENIED, "refused": R.BLOCK_REFUSED, "budget": R.BLOCK_BUDGET, "hourLimit": R.BLOCK_HOUR_LIMIT,
                 "inFlight": R.BLOCK_IN_FLIGHT, "noPosition": R.BLOCK_NO_POSITION, "notDue": R.BLOCK_NOT_DUE, "noTunnel": R.BLOCK_NO_TUNNEL}),
      (S.Result, {"none": R.RESULT_NONE, "answer": R.RESULT_ANSWER, "noRoad": R.RESULT_NO_ROAD, "failed": R.RESULT_FAILED,
                  "refused": R.RESULT_REFUSED, "denied": R.RESULT_DENIED}),
      (S.Condition, {"unknown": R.UNKNOWN, "dry": R.DRY, "moist": R.MOIST, "wet": R.WET, "slush": R.SLUSH, "snow": R.SNOW, "ice": R.ICE}),
      (S.RoadType, {"unknown": R.ROAD_UNKNOWN, "primary": R.ROAD_PRIMARY, "secondary": R.ROAD_SECONDARY, "other": R.ROAD_OTHER}),
      (S.ShadowLevel, {"none": R.LEVEL_NONE, "normal": R.LEVEL_NORMAL, "wet": R.LEVEL_WET, "heavyWater": R.LEVEL_HEAVY_WATER, "icy": R.LEVEL_ICY}),
      (S.ShadowReason, {"none": R.REASON_NONE, "dry": R.REASON_DRY, "moist": R.REASON_MOIST, "wet": R.REASON_WET,
                        "waterFilm": R.REASON_WATER_FILM, "hydroplane": R.REASON_HYDROPLANE, "slush": R.REASON_SLUSH, "snow": R.REASON_SNOW,
                        "ice": R.REASON_ICE, "iceChance": R.REASON_ICE_CHANCE}),
    ]
    for enum, want in pairs:
      self.assertEqual(dict(enum.schema.enumerants), want)


if __name__ == "__main__":
  unittest.main()
