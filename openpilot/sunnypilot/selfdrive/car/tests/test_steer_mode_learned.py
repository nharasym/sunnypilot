"""
HL-FEAT(angle-steer): what the car learned is kept per steering mode (sunnypilot/selfdrive/car/steer_mode_learned.py).

The Angle Steering switch makes the same car start on torque steering one day and on angle steering the next. torqued and
lagd each keep one cache (LiveTorqueParameters, LiveDelay) and validate it against CarParamsPrevRoute, so without care one
angle drive costs torque steering everything it learned. These tests run car starts the way card runs them: card's own
statements, from its CarParamsPersistent read to its CarParamsPersistent write, are compiled from card.py and executed on
a fake Params, with the real swap_learned_values in the middle. What the learners then do is asked of the real ones:
torqued.TorqueEstimator and lagd.retrieve_initial_lag read the same fake Params.

Covered: a car that never used the switch (one read, no write), the round trip torque -> angle -> torque (the torque
bytes and their CarParamsPrevRoute come back, torqued and lagd restore from them, and without the swap they do not), the
first angle start (nothing stored: the learners start fresh, CarParamsPrevRoute stays for paramsd), missing and unreadable
values, a start that could not identify the car in the middle of an angle period (the torque copies survive), a swap that
is cut off at every one of its writes, errors (never raised into card), other cars, and the keys' declarations.

The angle CarParams are built here from the contract's list (control type, pid tune, delay, limit timer, the latch flag),
not by opendbc's latch, so this module does not depend on it; TestRealLatch runs the real one and compares.
unittest.TestCase with setUp only; a fake Params over params_keys.h (an undeclared key or a wrong type raises, as the
real one does), never the real one; every cloudlog is patched.
"""
import ast
import os
import re
import types
import unittest
from unittest.mock import patch

import openpilot

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.sunnypilot.car import interfaces as odbc_sp_interfaces
from opendbc.sunnypilot.car.toyota.angle_steer import angle_steer_latched
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP
from openpilot.cereal import log, messaging
from openpilot.selfdrive.locationd import lagd, torqued
from openpilot.sunnypilot.angle_steer import rules
from openpilot.sunnypilot.selfdrive.car import steer_mode_learned as sml
from openpilot.sunnypilot.selfdrive.locationd import torqued_ext

OPENPILOT = os.path.dirname(os.path.abspath(openpilot.__file__))
PARAMS_KEYS_H = os.path.join(OPENPILOT, "common", "params_keys.h")
CARD = os.path.join(OPENPILOT, "selfdrive", "car", "card.py")
MODULE = os.path.join(OPENPILOT, "sunnypilot", "selfdrive", "car", "steer_mode_learned.py")
SETTINGS_JSON = os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "settings_ui.json")
MARKER = "HL-FEAT(angle-steer)"

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
LTP, DELAY, PREV = "LiveTorqueParameters", "LiveDelay", "CarParamsPrevRoute"
LIVE = (LTP, DELAY, PREV)
COPIES = [sml.stored_key(mode, key) for mode in (sml.TORQUE, sml.ANGLE) for key in LIVE]
SHARED = {"LiveParametersV2": b"steer ratio, stiffness, angle offset", "CalibrationParams": b"the mount"}


def _read(path: str) -> str:
  with open(path) as f:
    return f.read()


def _declared() -> dict[str, tuple[list[str], str]]:
  """params_keys.h as {key: (flags, type)}"""
  found = re.findall(r'^\s*\{"(\w+)",\s*\{([A-Z_ |]+?)\s*,\s*([A-Z]+)\b', _read(PARAMS_KEYS_H), re.M)
  return {key: ([f.strip() for f in flags.split("|")], typ) for key, flags, typ in found}


DECLARED = _declared()
PYTHON_TYPE = {"BYTES": bytes, "STRING": str, "BOOL": bool}


class FakeParams:
  """Params as card, the swap and the learners use it, over a dict and params_keys.h. A key params_keys.h does not declare
  raises, and so does a value of the wrong type; an empty value reads as None. Every read and write is recorded; `fail_at`
  makes the n-th write raise, which is how a swap is cut off."""

  def __init__(self, **stored):
    self.stored = dict(stored)
    self.reads: list[str] = []
    self.writes: list[tuple] = []
    self.fail_at: int | None = None

  def _check(self, key):
    if key not in DECLARED:
      raise KeyError(f"unknown param {key}")

  def _write(self, entry):
    if self.fail_at is not None and len(self.writes) == self.fail_at:
      self.fail_at = None
      raise RuntimeError("the write failed")
    self.writes.append(entry)

  def get(self, key, block=False, return_default=False):
    self._check(key)
    self.reads.append(key)
    value = self.stored.get(key)
    return None if value in (b"", "") else value  # the real Params reads an empty value as nothing

  def get_bool(self, key, block=False):
    self._check(key)
    return bool(self.stored.get(key, False))

  def put(self, key, value, block=False):
    self._check(key)
    if type(value) is not PYTHON_TYPE[DECLARED[key][1]]:
      raise TypeError(f"{key} takes {DECLARED[key][1]}, not {type(value).__name__}")
    self._write(("put", key, value, block))
    self.stored[key] = value

  def remove(self, key):
    self._check(key)
    self._write(("remove", key))
    self.stored.pop(key, None)

  def values(self, keys=LIVE) -> dict:
    return {key: self.stored.get(key) for key in keys}

  def copies(self, mode) -> dict:
    return {key: self.stored.get(sml.stored_key(mode, key)) for key in LIVE}


def latch_angle(CP, CP_SP, torque_feel=False):
  """What the car start's latch does to the owner's car with the switch on (the build contract's list)."""
  CP.steerControlType = structs.CarParams.SteerControlType.angle
  CP.lateralTuning.init('pid')
  CP.steerActuatorDelay = 0.18
  CP.steerLimitTimer = 0.8
  CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING.value
  if torque_feel:
    CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL.value


def highlander(angle=False):
  """(CarParams, CarParamsSP) of the owner's car class, as card holds them at the hook: a capnp builder and the dataclass."""
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if angle:
    latch_angle(CP, CP_SP)
  return CP, CP_SP


def other_car(fingerprint, brand, angle=False, flags=0):
  """A car that is not the owner's: plain CarParams with its name, its brand and its control type."""
  CP = car.CarParams.new_message(carFingerprint=fingerprint, brand=brand)
  if angle:
    CP.steerControlType = structs.CarParams.SteerControlType.angle
  return CP, structs.CarParamsSP(flags=flags)


def cp_bytes(CP) -> bytes:
  """CarParams as card writes them. From a copy: pycapnp warns when one builder is written twice, and these tests start
  the same car many times."""
  return CP.copy().to_bytes()


TORQUE_CAR = highlander()
ANGLE_CAR = highlander(angle=True)
MOCK_CAR = other_car("MOCK", "mock")  # a start that could not identify the car
TORQUE_PREV, ANGLE_PREV = cp_bytes(TORQUE_CAR[0]), cp_bytes(ANGLE_CAR[0])  # what a start of each leaves as CarParamsPrevRoute


def _card_block():
  """card's own statements from the CarParamsPersistent read to the CarParamsPersistent write, compiled from card.py"""
  tree = ast.parse(_read(CARD))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Car")
  init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")
  stmts = [ast.unparse(s) for s in init.body]
  first = stmts.index("prev_cp = self.params.get('CarParamsPersistent')")
  last = stmts.index("self.params.put('CarParamsPersistent', cp_bytes)")
  return stmts[first:last + 1], compile(ast.Module(body=init.body[first:last + 1], type_ignores=[]), CARD, "exec")


CARD_STMTS, CARD_BLOCK = _card_block()


class Bench:
  """One comma: its params, card's start block, and the learners' cache writes during a drive."""

  def __init__(self, swap=True, **stored):
    self.params = FakeParams(**stored)
    self.swap = swap
    self.events: list[dict] = []
    self.errors = 0

  def _swap(self, params, CP, CP_SP):
    with patch.object(sml, "cloudlog") as cloudlog:
      sml.swap_learned_values(params, CP, CP_SP)
    self.events += [c.kwargs for c in cloudlog.event.call_args_list]
    self.errors += cloudlog.exception.call_count

  def start(self, car_start):
    """One car start: card's block, with the real swap (or none, for the comparison). Returns the writes it made."""
    CP, CP_SP = car_start
    before = len(self.params.writes)
    card = types.SimpleNamespace(params=self.params, CP=CP.copy(), CP_SP=CP_SP)
    exec(CARD_BLOCK, {"self": card, "swap_learned_values": self._swap if self.swap else lambda *a: None})
    return self.params.writes[before:]

  def drive(self, ltp: bytes, delay: bytes):
    """What torqued and lagd write while driving: their caches, over whatever was there."""
    self.params.put(LTP, ltp)
    self.params.put(DELAY, delay)

  def swap_writes(self, writes):
    """a start's writes without card's own (CarParamsPrevRoute before the hook, the three CarParams keys after it)"""
    card_keys = ("CarParams", "CarParamsCache", "CarParamsPersistent")
    return [w for w in writes[1:] if w[1] not in card_keys] if writes and writes[0][1] == PREV else [w for w in writes if w[1] not in card_keys]


def _estimator(params, CP):
  """A real torqued estimator built on these params: (the estimator, its "restored" log lines, its exception count)"""
  with patch.object(torqued, "Params", lambda: params), patch.object(torqued_ext, "Params", lambda: params), \
       patch.object(torqued, "cloudlog") as cloudlog:
    estimator = torqued.TorqueEstimator(CP.as_reader())
  return estimator, [c.args[0] for c in cloudlog.info.call_args_list], cloudlog.exception.call_count


def learned_torque_map(CP, decay=123.0) -> tuple[bytes, int]:
  """LiveTorqueParameters as torqued caches it after enough driving: (the bytes, the number of points in them)"""
  estimator, _, _ = _estimator(FakeParams(), CP)
  buckets = estimator.filtered_points
  for (low, high), min_points in zip(buckets.buckets.keys(), buckets.buckets_min_points.values(), strict=True):
    for _ in range(int(min_points)):
      buckets.add_point((low + high) / 2.0, 0.0)
  estimator.decay = decay
  return estimator.get_msg(valid=True, with_points=True).to_bytes(), len(buckets)


def learned_delay(lag: float, blocks=7) -> bytes:
  """LiveDelay as lagd caches it once it has an estimate"""
  msg = messaging.new_message('lateralDelay')
  msg.lateralDelay.lateralDelayEstimate = lag
  msg.lateralDelay.validBlocks = blocks
  msg.lateralDelay.status = log.LateralDelay.Status.estimated
  msg.lateralDelay.version = lagd.VERSION
  return msg.to_bytes()


def initial_lag(params, CP):
  with patch.object(lagd, "cloudlog"):
    return lagd.retrieve_initial_lag(params, CP.as_reader())


def route_of(prev_route: bytes | None) -> tuple | None:
  """(car, control type, tune) of stored CarParams bytes"""
  if prev_route is None:
    return None
  with car.CarParams.from_bytes(prev_route) as CP:
    return str(CP.carFingerprint), str(CP.steerControlType), CP.lateralTuning.which()


TORQUE_ROUTE = (HIGHLANDER, "torque", "torque")
ANGLE_ROUTE = (HIGHLANDER, "angle", "pid")


class TestTheCarsInTheseTests(unittest.TestCase):
  def test_the_two_starts_differ_the_way_the_latch_makes_them_differ(self):
    self.assertEqual(TORQUE_ROUTE, route_of(TORQUE_PREV))
    self.assertEqual(ANGLE_ROUTE, route_of(ANGLE_PREV))
    self.assertFalse(angle_steer_latched(TORQUE_CAR[1]))
    self.assertTrue(angle_steer_latched(ANGLE_CAR[1]))
    self.assertEqual((sml.TORQUE, sml.ANGLE), (sml.steer_mode(*TORQUE_CAR), sml.steer_mode(*ANGLE_CAR)))

  def test_torqueds_restore_key_differs_between_the_modes(self):
    # the reason CarParamsPrevRoute has to travel with the values
    key = torqued.TorqueEstimator.get_restore_key
    self.assertNotEqual(key(TORQUE_CAR[0].as_reader(), torqued.VERSION), key(ANGLE_CAR[0].as_reader(), torqued.VERSION))

  def test_cards_block_is_the_one_these_tests_run(self):
    self.assertEqual(["prev_cp = self.params.get('CarParamsPersistent')",
                      "if prev_cp is not None:\n    self.params.put('CarParamsPrevRoute', prev_cp, block=True)",
                      "swap_learned_values(self.params, self.CP, self.CP_SP)",
                      "cp_bytes = self.CP.to_bytes()",
                      "self.params.put('CarParams', cp_bytes, block=True)",
                      "self.params.put('CarParamsCache', cp_bytes)",
                      "self.params.put('CarParamsPersistent', cp_bytes)"], CARD_STMTS)


class TestRealLatch(unittest.TestCase):
  def test_opendbcs_latch_gives_the_same_two_modes(self):
    if not hasattr(odbc_sp_interfaces, "_initialize_toyota_angle_steer"):
      self.skipTest("opendbc's Angle Steering latch is not in this tree yet")
    for switch, route, mode in ((False, TORQUE_ROUTE, sml.TORQUE), (True, ANGLE_ROUTE, sml.ANGLE)):
      CarInterface = interfaces[HIGHLANDER]
      CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
      odbc_sp_interfaces.setup_interfaces(CarInterface, CP, CP_SP, [{"ToyotaAngleSteering": switch}])
      self.assertEqual(route, route_of(cp_bytes(CP)), switch)
      self.assertEqual(mode, sml.steer_mode(CP, CP_SP), switch)
      self.assertEqual(mode, sml.route_mode(cp_bytes(CP), CP), switch)
      built = ANGLE_CAR if switch else TORQUE_CAR
      self.assertEqual((built[0].steerActuatorDelay, built[0].steerLimitTimer), (CP.steerActuatorDelay, CP.steerLimitTimer))


class TestSwitchNeverUsed(unittest.TestCase):
  def setUp(self):
    self.bench = Bench(**SHARED)

  def test_a_torque_start_reads_the_marker_and_writes_nothing(self):
    for _ in range(3):
      self.bench.params.reads.clear()
      writes = self.bench.start(TORQUE_CAR)
      self.assertEqual([], self.bench.swap_writes(writes))
      self.assertEqual(["CarParamsPersistent", sml.MARKER], self.bench.params.reads)  # card's own read, then the one read
      self.bench.drive(b"torque map", b"torque delay")
    self.assertEqual(([], 0), (self.bench.events, self.bench.errors))
    self.assertEqual(sorted(["CarParams", "CarParamsCache", "CarParamsPersistent", *LIVE, *SHARED]), sorted(self.bench.params.stored))

  def test_same_params_with_and_without_the_hook(self):
    without = Bench(swap=False, **SHARED)
    for bench in (self.bench, without):
      for i in range(3):
        bench.start(TORQUE_CAR)
        bench.drive(b"map %d" % i, b"delay %d" % i)
    self.assertEqual(without.params.stored, self.bench.params.stored)
    self.assertEqual(without.params.writes, self.bench.params.writes)

  def test_an_angle_start_in_an_angle_period_does_nothing_either(self):
    self.bench.start(TORQUE_CAR)
    self.bench.start(ANGLE_CAR)
    self.bench.drive(b"angle map", b"angle delay")
    self.bench.params.reads.clear()
    self.assertEqual([], self.bench.swap_writes(self.bench.start(ANGLE_CAR)))
    self.assertEqual(["CarParamsPersistent", sml.MARKER], self.bench.params.reads)

  def test_other_cars_run_the_one_read(self):
    cars = (MOCK_CAR, other_car("HONDA_CIVIC", "honda"), other_car("TOYOTA_RAV4_TSS2_2023", "toyota", angle=True),
            # an angle car of another brand whose own flags happen to use the latch's bit
            other_car("TESLA_MODEL_3", "tesla", angle=True, flags=ToyotaFlagsSP.ANGLE_STEERING.value))
    for car_start in cars:
      bench = Bench(**SHARED)
      for _ in range(2):
        bench.params.reads.clear()
        self.assertEqual([], bench.swap_writes(bench.start(car_start)), car_start[0].carFingerprint)
        self.assertEqual(["CarParamsPersistent", sml.MARKER], bench.params.reads)
        bench.drive(b"map", b"delay")
      self.assertNotIn(sml.MARKER, bench.params.stored)
      self.assertEqual(sml.TORQUE, sml.steer_mode(*car_start))


class TestRoundTrip(unittest.TestCase):
  def setUp(self):
    self.bench = Bench(**SHARED)
    self.params = self.bench.params
    self.torque_map, self.points = learned_torque_map(TORQUE_CAR[0])
    self.torque_delay = learned_delay(0.31)
    self.angle_map, self.angle_delay = b"what torqued caches on an angle drive", learned_delay(0.22, blocks=3)
    # two torque drives, so CarParamsPrevRoute is the torque route's
    self.bench.start(TORQUE_CAR)
    self.bench.drive(b"an earlier map", b"an earlier delay")
    self.bench.start(TORQUE_CAR)
    self.bench.drive(self.torque_map, self.torque_delay)

  def first_angle_start(self):
    writes = self.bench.start(ANGLE_CAR)
    self.bench.drive(self.angle_map, self.angle_delay)
    return writes

  def test_first_angle_start_keeps_the_torque_values_and_starts_the_learners_fresh(self):
    writes = self.bench.swap_writes(self.bench.start(ANGLE_CAR))
    self.assertEqual({LTP: self.torque_map, DELAY: self.torque_delay, PREV: TORQUE_PREV}, self.params.copies(sml.TORQUE))
    self.assertEqual({LTP: None, DELAY: None, PREV: TORQUE_PREV}, self.params.values())  # CarParamsPrevRoute stays: paramsd needs it
    self.assertEqual({LTP: None, DELAY: None, PREV: None}, self.params.copies(sml.ANGLE))
    self.assertEqual(sml.ANGLE, self.params.stored[sml.MARKER])
    self.assertTrue(all(w[0] == "remove" or w[3] is True for w in writes), "every write is on disk before card goes on")
    self.assertEqual([{"was": "torque", "now": "angle", "previous_route": "torque", "saved": list(LIVE), "loaded": []}], self.bench.events)
    # the learners: nothing to restore, and in particular not the torque delay
    self.assertIsNone(initial_lag(self.params, ANGLE_CAR[0]))
    estimator, restored, _ = _estimator(self.params, ANGLE_CAR[0])
    self.assertEqual(([], 0), (restored, len(estimator.filtered_points)))

  def test_an_angle_period_never_touches_the_torque_copies(self):
    self.first_angle_start()
    for i in range(3):
      self.assertEqual([], self.bench.swap_writes(self.bench.start(ANGLE_CAR)))
      self.bench.drive(b"angle map %d" % i, learned_delay(0.2 + i / 100))
    self.assertEqual({LTP: self.torque_map, DELAY: self.torque_delay, PREV: TORQUE_PREV}, self.params.copies(sml.TORQUE))

  def test_back_on_torque_the_bytes_and_their_prev_route_are_the_ones_torque_left(self):
    self.first_angle_start()
    self.bench.start(ANGLE_CAR)
    self.bench.drive(self.angle_map, self.angle_delay)
    self.bench.events.clear()
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: self.torque_map, DELAY: self.torque_delay, PREV: TORQUE_PREV}, self.params.values())
    self.assertEqual({LTP: self.angle_map, DELAY: self.angle_delay, PREV: ANGLE_PREV}, self.params.copies(sml.ANGLE))
    self.assertEqual(sml.TORQUE, self.params.stored[sml.MARKER])
    self.assertEqual([{"was": "angle", "now": "torque", "previous_route": "angle", "saved": list(LIVE), "loaded": list(LIVE)}], self.bench.events)
    self.assertEqual(0, self.bench.errors)

  def test_back_on_torque_torqued_and_lagd_restore(self):
    self.first_angle_start()
    self.bench.start(TORQUE_CAR)
    estimator, restored, errors = _estimator(self.params, TORQUE_CAR[0])
    self.assertEqual((["restored torque params from cache"], 0), (restored, errors))
    self.assertEqual((self.points, 123.0), (len(estimator.filtered_points), estimator.decay))
    lag, blocks = initial_lag(self.params, TORQUE_CAR[0])
    self.assertEqual((0.31, 7), (round(lag, 6), blocks))
    self.assertIn(DELAY, self.params.stored)  # lagd removes a cache it rejects

  def test_without_the_swap_the_same_round_trip_loses_both(self):
    # the comparison that gives the test above its meaning: card as it was, same drives
    bench = Bench(swap=False, **SHARED)
    for car_start, ltp, delay in ((TORQUE_CAR, b"an earlier map", b"an earlier delay"), (TORQUE_CAR, self.torque_map, self.torque_delay),
                                  (ANGLE_CAR, self.angle_map, self.angle_delay)):
      bench.start(car_start)
      bench.drive(ltp, delay)
    bench.start(TORQUE_CAR)
    self.assertEqual({LTP: self.angle_map, DELAY: self.angle_delay, PREV: ANGLE_PREV}, bench.params.values())
    estimator, restored, _ = _estimator(bench.params, TORQUE_CAR[0])
    self.assertEqual(([], 0), (restored, len(estimator.filtered_points)))
    lag, blocks = initial_lag(bench.params, TORQUE_CAR[0])
    self.assertEqual((0.22, 3), (round(lag, 6), blocks))  # torque steering would start from the angle drive's delay

  def test_angle_again_gets_its_own_values_back(self):
    self.first_angle_start()
    self.bench.start(TORQUE_CAR)
    self.bench.drive(b"torque learned more", learned_delay(0.32))
    self.bench.start(ANGLE_CAR)
    self.assertEqual({LTP: self.angle_map, DELAY: self.angle_delay, PREV: ANGLE_PREV}, self.params.values())
    self.assertEqual(b"torque learned more", self.params.copies(sml.TORQUE)[LTP])
    lag, blocks = initial_lag(self.params, ANGLE_CAR[0])
    self.assertEqual((0.22, 3), (round(lag, 6), blocks))

  def test_one_torque_start_inside_an_angle_period_costs_neither_mode_anything(self):
    # the first start after an update: the old-panda guard hands the latch "off" once
    self.first_angle_start()
    self.bench.start(TORQUE_CAR)
    self.assertEqual(self.torque_map, self.params.stored[LTP])
    self.bench.drive(self.torque_map + b"+", self.torque_delay)
    self.bench.start(ANGLE_CAR)
    self.assertEqual({LTP: self.angle_map, DELAY: self.angle_delay, PREV: ANGLE_PREV}, self.params.values())
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: self.torque_map + b"+", DELAY: self.torque_delay, PREV: TORQUE_PREV}, self.params.values())

  def test_what_both_modes_share_is_never_read_or_written(self):
    self.params.reads.clear()
    self.params.writes.clear()
    self.first_angle_start()
    self.bench.start(ANGLE_CAR)
    self.bench.start(TORQUE_CAR)
    self.bench.start(ANGLE_CAR)
    touched = set(self.params.reads) | {w[1] for w in self.params.writes}
    self.assertEqual(set(), touched & set(SHARED))
    self.assertEqual(SHARED, self.params.values(SHARED))
    self.assertEqual({"CarParams", "CarParamsCache", "CarParamsPersistent", sml.MARKER, *LIVE, *COPIES}, touched)

  def test_car_params_prev_route_is_this_car_on_every_start(self):
    # paramsd and calibrationd drop what they learned when it names another car, or (paramsd) when it is missing
    for car_start in (ANGLE_CAR, ANGLE_CAR, TORQUE_CAR, ANGLE_CAR, TORQUE_CAR, TORQUE_CAR):
      self.bench.start(car_start)
      self.assertEqual(HIGHLANDER, route_of(self.params.stored[PREV])[0])
      self.bench.drive(b"map", b"delay")

  def test_a_changed_torque_tune_is_still_torqueds_call(self):
    # the stored CarParamsPrevRoute is the route's own: with another tune at the next torque start torqued declines, as it
    # would have without any angle drive in between
    self.first_angle_start()
    CP, CP_SP = highlander()
    CP.lateralTuning.torque.friction = TORQUE_CAR[0].lateralTuning.torque.friction + 0.01
    self.bench.start((CP, CP_SP))
    self.assertEqual({LTP: self.torque_map, DELAY: self.torque_delay, PREV: TORQUE_PREV}, self.params.values())
    estimator, restored, _ = _estimator(self.params, CP)
    self.assertEqual(([], 0), (restored, len(estimator.filtered_points)))


class TestMissingAndUnreadable(unittest.TestCase):
  def setUp(self):
    self.bench = Bench(**SHARED)
    self.params = self.bench.params
    self.bench.start(TORQUE_CAR)
    self.bench.drive(b"torque map", b"torque delay")
    self.bench.start(TORQUE_CAR)

  def angle_period(self, ltp=b"angle map", delay=b"angle delay"):
    self.bench.start(ANGLE_CAR)
    self.bench.drive(ltp, delay)
    self.bench.start(ANGLE_CAR)

  def test_a_live_value_that_is_missing_removes_its_copy(self):
    # after "reset calibration", or after a learner removed a cache it could not read
    self.angle_period()
    self.bench.start(TORQUE_CAR)                    # the angle copies now hold "angle map" and "angle delay"
    self.bench.start(ANGLE_CAR)
    self.params.remove(LTP)
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: None, DELAY: b"angle delay", PREV: ANGLE_PREV}, self.params.copies(sml.ANGLE))
    self.bench.start(ANGLE_CAR)
    self.assertEqual({LTP: None, DELAY: b"angle delay", PREV: ANGLE_PREV}, self.params.values())

  def test_a_copy_that_is_missing_removes_the_live_value(self):
    self.angle_period()
    self.params.remove(sml.stored_key(sml.TORQUE, DELAY))
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: b"torque map", DELAY: None, PREV: TORQUE_PREV}, self.params.values())

  def test_copies_without_a_usable_prev_route_are_not_used(self):
    for label, prev_route in (("missing", None), ("unreadable", b"\x00\x01 not CarParams"), ("empty", b""),
                              ("another car", cp_bytes(other_car("TOYOTA_RAV4_TSS2", "toyota")[0])),
                              ("this car in the other mode", ANGLE_PREV)):
      bench = Bench(**self.params.stored)
      bench.start(ANGLE_CAR)
      bench.drive(b"angle map", b"angle delay")
      bench.start(ANGLE_CAR)
      key = sml.stored_key(sml.TORQUE, PREV)
      bench.params.stored.pop(key) if prev_route is None else bench.params.stored.update({key: prev_route})
      bench.start(TORQUE_CAR)
      # the learners start fresh, not from the angle drive's numbers, and CarParamsPrevRoute is the previous route's
      self.assertEqual({LTP: None, DELAY: None, PREV: ANGLE_PREV}, bench.params.values(), label)
      self.assertEqual(sml.TORQUE, bench.params.stored[sml.MARKER], label)
      self.assertEqual({LTP: b"angle map", DELAY: b"angle delay", PREV: ANGLE_PREV}, bench.params.copies(sml.ANGLE), label)
      self.assertEqual(0, bench.errors, label)

  def test_learned_bytes_are_moved_unread(self):
    # a cache its learner cannot read is the learner's to reject, exactly as on a start in its own mode
    self.params.put(LTP, b"\xff\xfe not a message")
    self.params.put(DELAY, b"\x00")
    self.angle_period()
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: b"\xff\xfe not a message", DELAY: b"\x00", PREV: TORQUE_PREV}, self.params.values())
    self.assertEqual(0, self.bench.errors)

  def test_an_empty_value_is_a_missing_one(self):
    self.params.put(DELAY, b"")
    self.angle_period()
    self.assertNotIn(sml.stored_key(sml.TORQUE, DELAY), self.params.stored)
    self.bench.start(TORQUE_CAR)
    self.assertEqual({LTP: b"torque map", DELAY: None, PREV: TORQUE_PREV}, self.params.values())

  def test_no_previous_route_on_record_does_nothing(self):
    for label, prev_route in (("missing", None), ("unreadable", b"\x07 not CarParams")):
      bench = Bench(**{LTP: b"some map", DELAY: b"some delay"})
      if prev_route is not None:
        bench.params.stored[PREV] = prev_route
      with patch.object(sml, "cloudlog") as cloudlog:
        sml.swap_learned_values(bench.params, *ANGLE_CAR)
      self.assertEqual([], bench.params.writes, label)
      cloudlog.exception.assert_not_called()
      cloudlog.event.assert_called_once_with("steer_mode_learned", was="torque", now="angle", skipped="the previous route was not this car")


class TestAStartThatCouldNotIdentifyTheCar(unittest.TestCase):
  """A failed fingerprint gives a "mock" car for one start. The learners write their caches on that start too, so the live
  values of the mode the car was in are gone (as they are without this feature). The other mode's copies must survive."""

  def setUp(self):
    self.bench = Bench(**SHARED)
    self.params = self.bench.params
    self.bench.start(TORQUE_CAR)
    self.bench.drive(b"torque map", b"torque delay")
    self.bench.start(TORQUE_CAR)
    self.bench.start(ANGLE_CAR)
    self.bench.drive(b"angle map", b"angle delay")
    self.bench.start(ANGLE_CAR)
    self.torque_copies = {LTP: b"torque map", DELAY: b"torque delay", PREV: TORQUE_PREV}
    self.assertEqual(self.torque_copies, self.params.copies(sml.TORQUE))

  def mock_start(self):
    writes = self.bench.swap_writes(self.bench.start(MOCK_CAR))
    self.bench.drive(b"junk map", b"junk delay")
    return writes

  def test_the_mock_start_itself_changes_nothing(self):
    self.assertEqual([], self.mock_start())
    self.assertEqual(sml.ANGLE, self.params.stored[sml.MARKER])
    self.assertEqual(self.torque_copies, self.params.copies(sml.TORQUE))

  def test_then_angle_again(self):
    self.mock_start()
    self.assertEqual([], self.bench.swap_writes(self.bench.start(ANGLE_CAR)))
    self.bench.drive(b"angle map 2", b"angle delay 2")
    self.bench.start(TORQUE_CAR)
    self.assertEqual(self.torque_copies, self.params.values())
    self.assertEqual({LTP: b"angle map 2", DELAY: b"angle delay 2", PREV: ANGLE_PREV}, self.params.copies(sml.ANGLE))

  def test_then_torque_gets_its_values_back_one_start_later(self):
    self.mock_start()
    # the previous route is the mock one: this start is left to the learners, which reject everything by themselves
    self.assertEqual([], self.bench.swap_writes(self.bench.start(TORQUE_CAR)))
    self.assertEqual("MOCK", route_of(self.params.stored[PREV])[0])
    self.bench.drive(b"one drive of torque", b"one drive of delay")
    self.bench.events.clear()
    self.bench.start(TORQUE_CAR)
    self.assertEqual(self.torque_copies, self.params.values())
    self.assertEqual(sml.TORQUE, self.params.stored[sml.MARKER])
    # nothing was saved: the live values were torque's own, and the angle copies are not theirs to overwrite
    self.assertEqual([{"was": "angle", "now": "torque", "previous_route": "torque", "saved": [], "loaded": list(LIVE)}], self.bench.events)
    self.assertEqual({LTP: None, DELAY: None, PREV: None}, self.params.copies(sml.ANGLE))

  def test_junk_never_reaches_the_torque_copies_whatever_comes_next(self):
    for later in ((ANGLE_CAR, TORQUE_CAR), (TORQUE_CAR, ANGLE_CAR, TORQUE_CAR), (MOCK_CAR, ANGLE_CAR, ANGLE_CAR, TORQUE_CAR),
                  (TORQUE_CAR, MOCK_CAR, TORQUE_CAR, ANGLE_CAR)):
      bench = Bench(**self.params.stored)
      bench.start(MOCK_CAR)
      bench.drive(b"junk map", b"junk delay")
      for car_start in later:
        bench.start(car_start)
        for mode in (sml.TORQUE, sml.ANGLE):
          copies = bench.params.copies(mode)
          self.assertNotIn(b"junk map", copies.values(), later)
          self.assertNotIn(b"junk delay", copies.values(), later)
          self.assertIn(route_of(copies[PREV]), (None, TORQUE_ROUTE if mode == sml.TORQUE else ANGLE_ROUTE), later)
        bench.drive(b"map of " + str(car_start[0].steerControlType).encode(), b"delay")
      self.assertEqual(0, bench.errors)

  def test_first_angle_start_right_after_a_mock_start_keeps_what_that_drive_learns(self):
    bench = Bench(**SHARED)
    bench.start(TORQUE_CAR)
    bench.start(MOCK_CAR)
    bench.drive(b"junk map", b"junk delay")
    self.assertEqual([], bench.swap_writes(bench.start(ANGLE_CAR)))     # previous route: the mock one
    bench.drive(b"first angle map", b"first angle delay")
    writes = bench.swap_writes(bench.start(ANGLE_CAR))                   # the marker catches up, the values stay
    self.assertEqual([("put", sml.MARKER, sml.MOVING, True), ("put", sml.MARKER, sml.ANGLE, True)], writes)
    self.assertEqual({LTP: b"first angle map", DELAY: b"first angle delay", PREV: ANGLE_PREV}, bench.params.values())
    self.assertEqual({LTP: None, DELAY: None, PREV: None}, bench.params.copies(sml.TORQUE))


class TestACutOffSwap(unittest.TestCase):
  """card can die between any two writes. Whatever the next start's mode, no mode's values may end up under the other
  mode's name, and the mode that was saved must get exactly its values back."""

  def setUp(self):
    self.torque = {LTP: b"torque map", DELAY: b"torque delay", PREV: TORQUE_PREV}
    self.angle = {LTP: b"angle map", DELAY: b"angle delay", PREV: ANGLE_PREV}

  def bench_before_the_swap_back(self):
    bench = Bench(**SHARED)
    bench.start(TORQUE_CAR)
    bench.drive(self.torque[LTP], self.torque[DELAY])
    bench.start(TORQUE_CAR)
    bench.start(ANGLE_CAR)
    bench.drive(self.angle[LTP], self.angle[DELAY])
    bench.start(ANGLE_CAR)
    return bench

  def cut(self, bench, car_start, n):
    """One start whose swap dies at its n-th write: card dies with it, before it writes CarParamsPersistent."""
    prev = bench.params.get("CarParamsPersistent")
    bench.params.put(PREV, prev, block=True)
    bench.params.fail_at = len(bench.params.writes) + n
    bench._swap(bench.params, *car_start)
    died = bench.params.fail_at is None
    bench.params.fail_at = None
    return died

  def test_the_swap_back_to_torque_is_eight_writes(self):
    bench = self.bench_before_the_swap_back()
    writes = bench.swap_writes(bench.start(TORQUE_CAR))
    self.assertEqual([sml.stored_key(sml.ANGLE, LTP), sml.stored_key(sml.ANGLE, DELAY), sml.stored_key(sml.ANGLE, PREV), sml.MARKER,
                      LTP, DELAY, PREV, sml.MARKER], [w[1] for w in writes])
    self.assertEqual([sml.MOVING, sml.TORQUE], [w[2] for w in writes if w[1] == sml.MARKER])

  def test_cut_at_any_write_then_the_same_mode(self):
    for n in range(8):
      bench = self.bench_before_the_swap_back()
      self.assertTrue(self.cut(bench, TORQUE_CAR, n), n)
      self.assertEqual(1, bench.errors, n)        # logged, not raised
      bench.start(TORQUE_CAR)
      self.assertEqual(self.torque, bench.params.values(), n)
      self.assertEqual(self.angle, bench.params.copies(sml.ANGLE), n)
      self.assertEqual(sml.TORQUE, bench.params.stored[sml.MARKER], n)

  def test_cut_at_any_write_then_the_other_mode(self):
    # the switch goes back on before the next start
    for n in range(8):
      bench = self.bench_before_the_swap_back()
      self.assertTrue(self.cut(bench, TORQUE_CAR, n), n)
      bench.start(ANGLE_CAR)
      self.assertEqual(self.angle, bench.params.values(), n)
      self.assertEqual(self.torque, bench.params.copies(sml.TORQUE), n)
      self.assertEqual(sml.ANGLE, bench.params.stored[sml.MARKER], n)

  def test_cut_on_the_first_angle_start_ever(self):
    for follow, live in ((ANGLE_CAR, {LTP: None, DELAY: None, PREV: self.torque[PREV]}), (TORQUE_CAR, self.torque)):
      n = 0
      while True:
        bench = Bench(**SHARED)
        bench.start(TORQUE_CAR)
        bench.drive(self.torque[LTP], self.torque[DELAY])
        bench.start(TORQUE_CAR)
        if not self.cut(bench, ANGLE_CAR, n):
          break
        bench.start(follow)
        self.assertEqual(live, bench.params.values(), n)
        if follow is ANGLE_CAR:
          self.assertEqual(self.torque, bench.params.copies(sml.TORQUE), n)
        n += 1
      self.assertEqual(7, n)  # three copies, the marker, two removes, the marker

  def test_a_marker_that_is_no_mode_saves_nothing_and_loads_this_starts_mode(self):
    for marker in (sml.MOVING, "something else"):
      bench = self.bench_before_the_swap_back()
      bench.params.stored[sml.MARKER] = marker
      bench.params.stored[LTP] = b"half of a swap"
      bench.start(TORQUE_CAR)
      self.assertEqual(self.torque, bench.params.values(), marker)
      self.assertNotIn(b"half of a swap", bench.params.stored.values(), marker)
      bench = self.bench_before_the_swap_back()
      bench.params.stored[sml.MARKER] = marker
      for key in LIVE:
        bench.params.stored.pop(sml.stored_key(sml.TORQUE, key))
      bench.start(TORQUE_CAR)
      self.assertEqual({LTP: None, DELAY: None, PREV: ANGLE_PREV}, bench.params.values(), marker)
      self.assertEqual(sml.TORQUE, bench.params.stored[sml.MARKER], marker)


class TestNeverRaisesIntoCard(unittest.TestCase):
  def setUp(self):
    self.bench = Bench(**{LTP: b"torque map", DELAY: b"torque delay", PREV: TORQUE_PREV})

  def swap(self, params, CP, CP_SP):
    with patch.object(sml, "cloudlog") as cloudlog:
      self.assertIsNone(sml.swap_learned_values(params, CP, CP_SP))
    return cloudlog

  def test_params_that_cannot_be_read(self):
    class Broken(FakeParams):
      def get(self, key, block=False, return_default=False):
        raise RuntimeError("params")
    params = Broken(**self.bench.params.stored)
    cloudlog = self.swap(params, *ANGLE_CAR)
    cloudlog.exception.assert_called_once()
    self.assertEqual([], params.writes)

  def test_a_write_that_fails_leaves_the_live_values(self):
    params = self.bench.params
    params.fail_at = 0
    cloudlog = self.swap(params, *ANGLE_CAR)
    cloudlog.exception.assert_called_once()
    cloudlog.event.assert_not_called()
    self.assertEqual({LTP: b"torque map", DELAY: b"torque delay", PREV: TORQUE_PREV}, params.values())
    self.assertNotIn(sml.MARKER, params.stored)

  def test_car_params_that_cannot_be_read(self):
    for CP, CP_SP in ((None, None), (object(), object()), (ANGLE_CAR[0], None), (ANGLE_CAR[0], object())):
      params = FakeParams(**self.bench.params.stored)
      self.swap(params, CP, CP_SP)
      self.assertEqual([], params.writes)

  def test_the_only_way_out_is_the_log(self):
    fn = next(n for n in ast.walk(ast.parse(_read(MODULE))) if isinstance(n, ast.FunctionDef) and n.name == "swap_learned_values")
    body = [s for s in fn.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant))]
    self.assertEqual(1, len(body))
    self.assertIsInstance(body[0], ast.Try)
    self.assertEqual(["Exception"], [ast.unparse(h.type) for h in body[0].handlers])
    self.assertEqual([], [n for h in body[0].handlers for n in ast.walk(h) if isinstance(n, ast.Raise)])


class TestCardHook(unittest.TestCase):
  def setUp(self):
    self.src = _read(CARD)

  def test_one_call_between_the_prev_route_write_and_the_car_params_write(self):
    self.assertEqual(1, self.src.count("swap_learned_values("))
    call = CARD_STMTS.index("swap_learned_values(self.params, self.CP, self.CP_SP)")
    self.assertEqual(call - 1, next(i for i, s in enumerate(CARD_STMTS) if "'CarParamsPrevRoute'" in s))
    self.assertLess(call, CARD_STMTS.index("self.params.put('CarParams', cp_bytes, block=True)"))

  def test_imported_and_marked(self):
    self.assertIn(f"from openpilot.sunnypilot.selfdrive.car.steer_mode_learned import swap_learned_values  # {MARKER}", self.src)
    i = self.src.index("    swap_learned_values(self.params, self.CP, self.CP_SP)")
    self.assertIn(f"# {MARKER}", self.src[self.src.rindex("\n\n", 0, i):i])

  def test_the_learners_wait_for_what_card_writes_after_the_hook(self):
    for path, wait in ((torqued.__file__, 'params.get("CarParams", block=True)'), (lagd.__file__, 'params.get("CarParams", block=True)')):
      self.assertEqual(1, _read(path).count(wait), path)


class TestKeys(unittest.TestCase):
  def test_declared_as_the_module_names_them(self):
    self.assertEqual((["PERSISTENT"], "STRING"), DECLARED[sml.MARKER])
    self.assertEqual(6, len(set(COPIES)))
    for key in COPIES:
      self.assertEqual((["PERSISTENT", "DONT_LOG"], "BYTES"), DECLARED[key], key)
    self.assertEqual(sorted([sml.MARKER, *COPIES]), sorted(k for k in DECLARED if k.startswith("SteerMode")))
    for key in LIVE:
      self.assertEqual("BYTES", DECLARED[key][1], key)

  def test_marked(self):
    text = _read(PARAMS_KEYS_H)
    i = text.index('{"' + sml.MARKER + '",')
    self.assertIn(f"// {MARKER}", text[text.rindex("}},\n", 0, i):i])
    self.assertIn(MARKER, ast.get_docstring(ast.parse(_read(MODULE))))

  def test_device_only(self):
    # no settings row, and nothing else in openpilot reads or writes them but the two places below
    compiled = _read(SETTINGS_JSON)
    for key in (sml.MARKER, *COPIES):
      self.assertNotIn(key, compiled)
    users = []
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      users += [name for name in files if name.endswith(".py") and "SteerMode" in _read(os.path.join(root, name))]
    self.assertEqual(["device_layout.py", "steer_mode_learned.py", "sunnylinkd.py"], sorted(users))

  def test_the_web_cannot_write_them(self):
    # sunnylinkd refuses a remote write of the marker and of every copy (the two switches stay writable)
    tree = ast.parse(_read(os.path.join(OPENPILOT, "sunnypilot", "sunnylink", "athena", "sunnylinkd.py")))
    blocked = next(ast.literal_eval(node.value) for node in ast.walk(tree) if isinstance(node, ast.Assign) and
                   any(isinstance(t, ast.Name) and t.id == "BLOCKED_PARAMS" for t in node.targets))
    for key in (sml.MARKER, *COPIES):
      self.assertIn(key, blocked)
    for key in ("ToyotaAngleSteering", "ToyotaAngleSteeringTorqueFeel"):
      self.assertNotIn(key, blocked)

  def test_reset_calibration_clears_the_copies(self):
    # the comma 4's "reset calibration" clears the live learned values; it must clear each mode's copies with them, or a
    # later start in the other mode would bring the old values back. The callback is run here as it is written
    text = _read(os.path.join(OPENPILOT, "selfdrive", "ui", "mici", "layouts", "settings", "device", "device_layout.py"))
    start = text.index("    def reset_calibration_callback():")
    body = text[start:text.index("\n\n", start)]
    self.assertIn(MARKER, body)
    params = FakeParams(**{**dict.fromkeys((*LIVE, *COPIES), b"x"), sml.MARKER: sml.ANGLE, **SHARED})
    params.put_bool = lambda key, value, block=False: params.put(key, bool(value), block)  # the callback asks for an onroad cycle
    scope = {"ui_state": types.SimpleNamespace(params=params)}
    exec(compile("if True:\n" + body, "device_layout.reset_calibration_callback", "exec"), scope)
    scope["reset_calibration_callback"]()
    for key in (LTP, DELAY, *COPIES):
      self.assertIsNone(params.get(key), key)
    self.assertEqual(sml.ANGLE, params.get(sml.MARKER))  # the marker stays: the live keys still belong to this mode
    self.assertEqual(SHARED["LiveParametersV2"] and None, params.get("LiveParametersV2"))  # upstream's own removes still happen
    self.assertIs(True, params.get_bool("OnroadCycleRequested"))


class TestRouteMode(unittest.TestCase):
  def test_a_route_of_this_car_reads_as_its_mode(self):
    self.assertEqual(sml.TORQUE, sml.route_mode(TORQUE_PREV, ANGLE_CAR[0]))
    self.assertEqual(sml.ANGLE, sml.route_mode(ANGLE_PREV, TORQUE_CAR[0]))

  def test_anything_else_is_none(self):
    for route in (None, b"", b"\x00 junk", cp_bytes(MOCK_CAR[0]), cp_bytes(other_car("TOYOTA_RAV4_TSS2_2023", "toyota", angle=True)[0])):
      self.assertIsNone(sml.route_mode(route, TORQUE_CAR[0]), route)

  def test_an_angle_car_by_design_is_not_the_switch(self):
    for fingerprint, brand in (("TOYOTA_RAV4_TSS2_2023", "toyota"), ("TESLA_MODEL_3", "tesla")):
      CP, _ = other_car(fingerprint, brand, angle=True)
      self.assertFalse(rules.angle_steer_route(CP))
      self.assertEqual(sml.TORQUE, sml.route_mode(cp_bytes(CP), CP))  # "torque" is every mode that is not the switch's


if __name__ == "__main__":
  unittest.main()
