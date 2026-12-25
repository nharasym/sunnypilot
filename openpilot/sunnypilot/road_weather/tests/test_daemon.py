"""HL-FEAT(road-weather): the lookup program's loop with fakes for the files, the lookup, the thread, the clocks and the
tunnel. Plain unittest; no network, no real params, no real thread. Every position and key here is made up."""
import dataclasses
import json
import math
import unittest
from types import SimpleNamespace as NS

from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules
from openpilot.sunnypilot.road_weather import client as C
from openpilot.sunnypilot.road_weather import road_weatherd as D
from openpilot.sunnypilot.road_weather import rules as R

KEY_TEXT = json.dumps({"client_id": "idIDid0123456789", "client_secret": "secretSECRET0123456789secret"})
BOOT = "boot-a"
RESET = 2_000_000_000      # the service's renewal time in these tests
WALL = RESET - 86400.0     # "now" on the wall clock: a day before it


def at(metres: float) -> R.Position:
  return R.Position(10.0 + metres / 111195.0, 20.0)


def answer(condition=R.DRY, t0=1000.0, **kw) -> R.Answer:
  return R.Answer(tuple(R.Period(t=t0 + 900.0 * i, condition=condition, **kw) for i in range(4)), R.ROAD_PRIMARY, t0)


def ok(condition=R.DRY, cost=10, reset=RESET, remaining=None, **kw) -> C.Result:
  return C.Result(C.ANSWER, sent=True, http_status=200, cost=cost, limit=15000, remaining=remaining, reset=reset,
                  answer=answer(condition, **kw), size=9000, duration_s=0.6)


NO_ROAD = C.Result(C.NO_ROAD, sent=True, http_status=200, cost=10, limit=15000, reset=RESET)
REFUSED = C.Result(C.REFUSED, sent=True, http_status=429)
DENIED = C.Result(C.DENIED, sent=True, http_status=401)
NOT_SENT = C.Result(C.FAILED, sent=False, error="gaierror")
TIMED_OUT = C.Result(C.FAILED, sent=True, error="TimeoutError")


def count(used=0, reset=RESET, limit=15000, remaining=-1, refused=False, boot=BOOT, requests=(), probes=0) -> str:
  return D.encode_count(R.Usage(used, reset, limit, remaining, refused, probes), boot, list(requests))


class FakeFiles:
  def __init__(self, files=None):
    self.files = {D.KEY_NAME: KEY_TEXT} if files is None else dict(files)
    self.locked = True
    self.unwritable = self.unreadable = False
    self.writes = []

  def read(self, name):
    if self.unreadable:
      raise OSError("unreadable")
    return self.files.get(name)

  def write(self, name, text):
    if self.unwritable:
      raise OSError("read-only")
    self.files[name] = text
    self.writes.append(name)

  def lock(self):
    return self.locked

  def usage(self) -> R.Usage:
    return D.decode_count(self.files[D.COUNT_NAME])[0]


class FakeRunner:
  """Stands in for the thread: start() keeps the job, the test ends it with finish()."""

  def __init__(self, files=None):
    self.jobs, self.used_at_start, self.files, self.broken = [], [], files, False

  def start(self, fn):
    if self.broken:
      raise RuntimeError("can't start new thread")
    if self.files is not None:
      self.used_at_start.append(self.files.usage().used)      # what the count file says when the request goes out
    job = D.Job()
    job.fn = fn
    self.jobs.append(job)
    return job

  def finish(self, result=None):
    job = self.jobs[-1]
    job.result = job.fn(job.mark_sent) if result is None else result
    job.done = True


class Rig:
  def __init__(self, files=None, boot=BOOT, now=1000.0, wall=WALL):
    self.files = FakeFiles() if files is None else files
    self.runner = FakeRunner(self.files)
    self.now, self.wall_now, self.tunnel, self.logs, self.asked = now, wall, True, [], []
    self.d = D.RoadWeatherDaemon(self.files, self.fetch, self.runner, lambda: self.now, lambda: self.wall_now, boot,
                                 lambda: self.tunnel, log=self.logs.append)
    self.out = None

  def fetch(self, lat, lon, key, on_send=None):
    self.asked.append((lat, lon, key))
    if on_send is not None:
      on_send()
    return ok()

  def tick(self, metres=0.0, dt=1.0, position=True, temp=(10.0, True)):
    self.now += dt
    self.out = self.d.tick(at(metres) if position else None, *temp)
    return self.out

  def drive(self, seconds, speed=25.0, start=0.0, temp=(10.0, True), result=None):
    """Tick once a second while driving north; every request is answered at the next tick with `result` (default: a dry
    answer). Returns the times (s from the start of this call) at which requests went out."""
    times, t0, n0 = [], self.now, len(self.runner.jobs)
    for i in range(int(seconds)):
      if self.runner.jobs and not self.runner.jobs[-1].done:
        self.runner.finish(ok() if result is None else result)
      self.tick(start + speed * (i + 1), temp=temp)
      if len(self.runner.jobs) > n0 + len(times):
        times.append(round(self.now - t0))
    return times


class TestAsking(unittest.TestCase):
  def setUp(self):
    self.r = Rig()

  def test_the_first_good_position_is_asked_about(self):
    out = self.r.tick(0.0)
    self.assertEqual((out["block"], out["inFlight"], out["requests"]), (R.BLOCK_NONE, True, 1))
    self.r.runner.finish()
    lat, lon, key = self.r.asked[0]
    self.assertEqual((lat, lon), (at(0.0).lat, at(0.0).lon))
    self.assertEqual(key, C.parse_key(KEY_TEXT))

  def test_no_position_no_request(self):
    out = self.r.tick(position=False)
    self.assertEqual((out["block"], out["requests"]), (R.BLOCK_NO_POSITION, 0))

  def test_the_count_is_written_before_the_request_goes_out(self):
    self.r.tick(0.0)
    self.assertEqual(self.r.runner.used_at_start, [R.LOOKUP_COST])
    self.assertEqual(self.r.files.usage().used, R.LOOKUP_COST)

  def test_dry_and_mild_every_five_minutes(self):
    self.assertEqual(self.r.drive(1000, speed=10.0), [1, 301, 601, 901])

  def test_cold_every_two_minutes(self):
    self.assertEqual(self.r.drive(500, speed=10.0, temp=(2.0, True)), [1, 121, 241, 361, 481])

  def test_a_road_that_is_not_dry_every_two_minutes(self):
    self.assertEqual(self.r.drive(400, speed=10.0, result=ok(R.WET)), [1, 121, 241, 361])
    self.assertTrue(self.r.out["fastRate"])

  def test_an_invalid_temperature_does_not_hold_the_fast_rate(self):
    self.assertEqual(self.r.drive(400, speed=10.0, temp=(0.0, False)), [1, 301])
    self.assertFalse(self.r.out["cold"])

  def test_at_speed_the_distance_comes_first(self):
    times = self.r.drive(600, speed=35.0)       # 5 km takes 143 s at 35 m/s
    self.assertEqual(times[:3], [1, 144, 287])

  def test_a_parked_car_asks_once(self):
    self.assertEqual(self.r.drive(3000, speed=0.0), [1])
    self.assertEqual(self.r.out["block"], R.BLOCK_NOT_DUE)
    self.assertFalse(self.r.out["usable"])        # and its answer ran out after twenty minutes

  def test_one_request_at_a_time_and_a_stuck_one_is_given_up_on(self):
    self.r.tick(0.0)
    for i in range(int(R.GIVE_UP_S) - 3):
      out = self.r.tick(20.0 * i)
    self.assertEqual((len(self.r.runner.jobs), out["block"], out["inFlight"], out["requests"], out["failures"]),
                     (1, R.BLOCK_IN_FLIGHT, True, 1, 0))
    self.r.runner.jobs[0].mark_sent()       # its request had left
    for _ in range(3):
      out = self.r.tick(2000.0)
    # given up on, counted as a failure that was sent; the car has driven on, so the next one is out already
    self.assertEqual((out["failures"], out["lastError"], out["lastResult"], out["requests"]), (1, D.E_STUCK, R.RESULT_FAILED, 2))
    self.assertEqual((len(self.r.runner.jobs), self.r.files.usage().used), (2, 20))
    first = self.r.runner.jobs[0]
    first.result, first.done = ok(condition=R.ICE), True      # the stuck one comes back after all: nobody is listening
    out = self.r.tick(2000.0)
    self.assertEqual((out["answers"], out["usable"], out["inFlight"], self.r.files.usage().used), (0, False, True, 20))

  def test_a_lookup_stuck_before_its_request_left_cost_nothing_and_is_tried_again(self):
    # the name lookup or the connection hanging: nothing was sent, so nothing is counted, no probe is spent and the parked
    # rule does not apply; but no more than two stuck lookups are left behind at a time
    self.r.tick(0.0)
    for _ in range(int(R.GIVE_UP_S) + 1):
      out = self.r.tick(0.0)
    self.assertEqual((out["failures"], out["lastError"], out["requests"], self.r.files.usage().used), (1, D.E_STUCK, 2, 10))
    for _ in range(4000):
      out = self.r.tick(0.0)
    self.assertEqual((out["failures"], out["requests"], out["block"], self.r.files.usage().used), (2, 2, R.BLOCK_IN_FLIGHT, 0))
    self.r.runner.jobs[0].done = True       # one of the two ends at last: room for another
    self.assertEqual(self.r.tick(0.0)["requests"], 3)

  def test_after_no_road_near_a_kilometre_and_five_minutes(self):
    self.assertEqual(self.r.drive(700, speed=10.0, result=NO_ROAD), [1, 301, 601])
    self.assertEqual(self.r.drive(700, speed=1.0, start=6100.0, result=NO_ROAD), [])       # under 800 m from the last one: not far enough
    self.assertEqual((self.r.out["lastResult"], self.r.out["noRoad"], self.r.out["usable"]), (R.RESULT_NO_ROAD, 3, False))

  def test_no_road_near_drops_the_answer_from_the_last_place(self):
    self.r.drive(10, speed=10.0)
    self.assertTrue(self.r.out["usable"])
    self.r.drive(302, speed=10.0, start=100.0, result=NO_ROAD)
    self.assertFalse(self.r.out["usable"])
    self.assertEqual(self.r.out["condition"], R.UNKNOWN)

  def test_failures_back_off(self):
    self.assertEqual(self.r.drive(800, speed=25.0, result=TIMED_OUT), [1, 31, 91, 211, 451, 751])     # 30, 60, 120, 240, 300 s apart
    self.assertEqual((self.r.out["lastResult"], self.r.out["lastError"], self.r.out["failures"]), (R.RESULT_FAILED, "TimeoutError", 6))

  def test_a_failure_that_was_sent_is_not_repeated_while_parked(self):
    self.r.tick(0.0)
    self.r.runner.finish(TIMED_OUT)
    for _ in range(4000):
      out = self.r.tick(0.0)
    self.assertEqual((out["requests"], out["failures"], out["block"], self.r.files.usage().used), (1, 1, R.BLOCK_NOT_DUE, 10))
    self.assertEqual(self.r.tick(R.MOVED_M + 5.0)["requests"], 2)      # driven on

  def test_a_failure_that_never_left_is_retried_while_parked(self):
    self.r.tick(0.0)
    self.r.runner.finish(NOT_SENT)
    for _ in range(40):
      out = self.r.tick(0.0)
    self.assertEqual((out["requests"], self.r.files.usage().used), (2, 10))      # the first cost nothing

  def test_an_answer_clears_the_spot_of_the_last_sent_failure(self):
    self.r.tick(0.0)
    self.r.runner.finish(TIMED_OUT)
    self.r.tick(0.0)
    self.assertIsNotNone(self.r.d.failed_at)
    self.r.tick(400.0, dt=40.0)
    self.r.runner.finish(ok())
    self.r.tick(400.0)
    self.assertIsNone(self.r.d.failed_at)
    self.r.tick(800.0, dt=400.0)
    self.r.runner.finish(NOT_SENT)            # and so does a failure that never left
    self.r.tick(800.0)
    self.assertIsNone(self.r.d.failed_at)

  def test_an_answer_ends_the_back_off(self):
    self.r.drive(40, speed=10.0, result=TIMED_OUT)
    times = self.r.drive(700, speed=10.0, start=400.0)
    self.assertEqual(times[1] - times[0], 300)

  def test_at_most_the_hourly_limit(self):
    self.r.d.requests = [self.r.now - 10.0 * i for i in range(R.HOUR_LIMIT)]
    self.r.d.last_request_t = None
    out = self.r.tick(0.0)
    self.assertEqual((out["block"], out["requests"]), (R.BLOCK_HOUR_LIMIT, 0))

  def test_with_the_tunnel_switch_on_and_no_tunnel_nothing_is_asked_or_counted(self):
    self.r.tunnel = False
    for i in range(50):
      out = self.r.tick(100.0 * i)
    self.assertEqual((out["block"], out["requests"], self.r.files.usage().used), (R.BLOCK_NO_TUNNEL, 0, 0))
    self.r.tunnel = True
    self.assertEqual(self.r.tick(6000.0)["block"], R.BLOCK_NONE)

  def test_a_tunnel_check_that_fails_counts_as_no_tunnel(self):
    def broken():
      raise RuntimeError("x")
    self.r.d.tunnel_ok = broken
    self.assertEqual(self.r.tick(0.0)["block"], R.BLOCK_NO_TUNNEL)

  def test_a_thread_that_cannot_start_is_a_failure_that_sent_nothing(self):
    self.r.runner.broken = True
    out = self.r.tick(0.0)
    self.assertEqual((out["inFlight"], out["failures"], out["lastError"]), (False, 1, "RuntimeError"))
    self.assertEqual(self.r.files.usage().used, 0)


class TestAnswer(unittest.TestCase):
  def setUp(self):
    self.r = Rig()

  def test_an_answer_is_published(self):
    self.r.tick(0.0)
    self.r.runner.finish(ok(R.WET, road_temp_c=1.5, water_film_mm=0.7, ice_mm=0.0, snow_cm=0.0, chance_dry=5.0, chance_wet=90.0,
                            chance_snow=3.0, chance_ice=2.0, risk_hydroplane=21.0, risk_fog=1.0, risk_blowing_snow=0.0,
                            risk_rollover=0.0, summary_index=0))
    out = self.r.tick(50.0)
    self.assertEqual((out["usable"], out["condition"], out["roadType"], out["summaryIndex"], out["periodIndex"]),
                     (True, R.WET, R.ROAD_PRIMARY, 0, 0))
    self.assertEqual((out["roadTempC"], out["waterFilmMm"], out["chanceWet"], out["riskHydroplane"]), (1.5, 0.7, 90.0, 21.0))
    self.assertEqual((out["shadowLevel"], out["shadowReason"]), (R.LEVEL_HEAVY_WATER, R.REASON_WATER_FILM))
    self.assertEqual((out["lastResult"], out["answers"], out["lastHttpStatus"], out["lastBytes"]), (R.RESULT_ANSWER, 1, 200, 9000))
    self.assertAlmostEqual(out["movedM"], 50.0, delta=0.5)
    self.assertEqual((out["ageS"], out["periodOffsetS"]), (0.0, 0.0))
    out = self.r.tick(50.0, dt=7.0)
    self.assertEqual((out["ageS"], out["periodOffsetS"]), (7.0, 7.0))

  def test_the_periods_are_stepped_through(self):
    self.r.tick(0.0)
    periods = (R.Period(1000.0, R.DRY), R.Period(1900.0, R.MOIST), R.Period(2800.0, R.ICE))
    self.r.runner.finish(C.Result(C.ANSWER, sent=True, http_status=200, cost=10, answer=R.Answer(periods, R.ROAD_SECONDARY, 1600.0)))
    self.r.d.asked_at = None      # (set below: keep this answer in use without new requests)
    self.r.tick(0.0, dt=1.0)
    self.r.d.last_request_t = 1e12
    out = self.r.tick(10.0, dt=298.0)
    self.assertEqual((out["periodIndex"], out["condition"]), (0, R.DRY))
    out = self.r.tick(10.0, dt=2.0)
    self.assertEqual((out["periodIndex"], out["condition"], out["shadowLevel"]), (1, R.MOIST, R.LEVEL_NORMAL))   # damp is normal
    out = self.r.tick(10.0, dt=898.0)
    self.assertEqual((out["periodIndex"], out["condition"]), (1, R.MOIST))

  def take(self, film: float, metres: float = 0.0) -> dict:
    """The next request is answered with a wet road holding `film` mm of water; the pass that takes the answer in."""
    self.r.d.last_request_t = None
    self.r.tick(metres)
    self.r.runner.finish(ok(R.WET, water_film_mm=film))
    return self.r.tick(metres)

  def test_the_message_names_the_rules_that_made_the_verdict(self):
    self.assertEqual(self.r.tick(0.0)["rulesVersion"], 2)

  def test_heavy_water_is_remembered_from_one_answer_to_the_next(self):
    self.assertEqual(self.take(0.6)["shadowLevel"], R.LEVEL_WET)           # under the in line
    self.assertEqual(self.take(0.7)["shadowLevel"], R.LEVEL_HEAVY_WATER)
    self.assertEqual(self.take(0.6)["shadowLevel"], R.LEVEL_HEAVY_WATER)   # the same 0.6 mm: now above the out line
    out = self.r.tick(0.0, dt=30.0)
    self.assertEqual((out["shadowLevel"], out["shadowReason"]), (R.LEVEL_HEAVY_WATER, R.REASON_WATER_FILM))
    self.assertEqual(self.take(0.45)["shadowLevel"], R.LEVEL_WET)
    self.assertEqual(self.take(0.6)["shadowLevel"], R.LEVEL_WET)           # and back under the in line

  def test_a_pass_without_a_usable_answer_forgets_it(self):
    self.assertEqual(self.take(0.75)["shadowLevel"], R.LEVEL_HEAVY_WATER)
    out = self.r.tick(R.USABLE_M + 500.0)                                   # driven out of the answer's range
    self.assertEqual((out["usable"], out["shadowLevel"]), (False, R.LEVEL_NONE))
    self.assertEqual(self.take(0.6, R.USABLE_M + 500.0)["shadowLevel"], R.LEVEL_WET)

  def test_a_new_program_starts_from_the_in_lines(self):
    self.assertEqual(self.take(0.75)["shadowLevel"], R.LEVEL_HEAVY_WATER)
    self.assertEqual(self.r.d.level, R.LEVEL_HEAVY_WATER)
    self.assertEqual(Rig().d.level, R.LEVEL_NONE)

  def test_a_clock_that_moves_inside_a_pass_does_not_date_the_answer_ahead_of_it(self):
    # found on the device: the answer was dated with a second look at the clock, a moment after the pass's own "now",
    # and was not usable in the pass that took it in; a restart right after found it dated in its future
    class Ticking(Rig):
      def __init__(self, files=None, now=1000.0):
        self.reads = 0
        super().__init__(files, now=now)
        mono = self.d.mono

        def moving():
          self.reads += 1
          return mono() + 1e-4 * self.reads
        self.d.mono = moving

    r = Ticking()
    r.tick(0.0)
    r.runner.finish(ok(condition=R.WET))
    out = r.tick(0.0)
    self.assertEqual((out["usable"], out["ageS"], out["condition"]), (True, 0.0, R.WET))
    again = Ticking(r.files, now=r.now + 0.01)       # restarted at once
    out = again.tick(0.0, dt=0.0)
    self.assertEqual((out["usable"], out["answerRestored"]), (True, True))
    self.assertGreaterEqual(out["ageS"], 0.0)

  def test_an_old_answer_says_nothing(self):
    self.r.drive(5, speed=0.0)
    self.assertTrue(self.r.out["usable"])
    out = self.r.tick(0.0, dt=R.USABLE_S + 1.0)
    self.assertEqual((out["usable"], out["condition"], out["shadowLevel"], out["roadType"], out["summaryIndex"]),
                     (False, R.UNKNOWN, R.LEVEL_NONE, R.ROAD_UNKNOWN, -1))
    for name in ("roadTempC", "waterFilmMm", "iceMm", "snowCm", "chanceDry", "chanceIce", "riskHydroplane", "riskFog", "periodOffsetS"):
      self.assertTrue(math.isnan(out[name]), name)
    self.assertGreater(out["ageS"], R.USABLE_S)

  def test_an_answer_from_far_away_says_nothing(self):
    self.r.drive(5, speed=0.0)
    self.r.d.last_request_t = 1e12       # no new request in this test
    self.assertTrue(self.r.tick(R.USABLE_M - 50.0)["usable"])
    self.assertFalse(self.r.tick(R.USABLE_M + 50.0)["usable"])

  def test_without_a_position_the_last_good_one_measures_the_distance(self):
    self.r.drive(5, speed=10.0)
    out = self.r.tick(position=False)
    self.assertEqual((out["usable"], out["block"]), (True, R.BLOCK_NO_POSITION))

  def test_before_any_answer_the_numbers_are_not_numbers(self):
    out = self.r.tick(position=False)
    self.assertEqual((out["usable"], out["condition"], out["lastResult"], out["lastError"]), (False, R.UNKNOWN, R.RESULT_NONE, ""))
    for name in ("ageS", "movedM", "roadTempC", "lastDurationS"):
      self.assertTrue(math.isnan(out[name]), name)


class TestKeyFile(unittest.TestCase):
  def test_without_a_key_nothing_is_asked(self):
    r = Rig(FakeFiles({}))
    for i in range(100):
      out = r.tick(100.0 * i)
    self.assertEqual((out["block"], out["requests"], len(r.runner.jobs)), (R.BLOCK_NO_KEY, 0, 0))

  def test_a_key_put_there_later_is_picked_up(self):
    r = Rig(FakeFiles({}))
    r.tick(0.0)
    r.files.files[D.KEY_NAME] = KEY_TEXT
    self.assertEqual(r.tick(0.0, dt=D.KEY_RECHECK_S - 2.0)["block"], R.BLOCK_NO_KEY)
    self.assertEqual(r.tick(0.0, dt=2.0)["block"], R.BLOCK_NONE)

  def test_a_key_file_that_is_not_a_key(self):
    for text in ("", "{}", json.dumps({"client_id": "a b", "client_secret": "c"})):
      self.assertEqual(Rig(FakeFiles({D.KEY_NAME: text})).tick(0.0)["block"], R.BLOCK_NO_KEY)

  def test_a_second_copy_asks_nothing(self):
    files = FakeFiles()
    files.locked = False
    r = Rig(files)
    self.assertEqual((r.tick(0.0)["block"], len(r.runner.jobs)), (R.BLOCK_SECOND_COPY, 0))

  def test_a_lock_that_raises_is_a_second_copy(self):
    files = FakeFiles()

    def broken():
      raise OSError("x")
    files.lock = broken
    self.assertEqual(Rig(files).tick(0.0)["block"], R.BLOCK_SECOND_COPY)


class TestCount(unittest.TestCase):
  def rig(self, **kw) -> Rig:
    wall = kw.pop("wall", WALL)
    return Rig(FakeFiles({D.KEY_NAME: KEY_TEXT, D.COUNT_NAME: count(**kw)}), wall=wall)

  def test_a_first_run_starts_at_nothing_and_writes_the_file(self):
    r = Rig()
    self.assertEqual(r.files.usage(), R.Usage())
    self.assertEqual(r.tick(position=False)["accessesLeft"], 15000)

  def test_the_stated_cost_settles_the_count(self):
    r = self.rig(used=600)
    r.tick(0.0)
    self.assertEqual(r.files.usage().used, 610)
    r.runner.finish(ok(cost=10, remaining=14000))
    out = r.tick(0.0)
    self.assertEqual((r.files.usage().used, r.files.usage().remaining), (610, 14000))
    self.assertEqual((out["accessesUsed"], out["accessesLeft"], out["accessesLimit"], out["serviceRemaining"]), (1000, 14000, 15000, 14000))

  def test_a_request_that_never_answers_stays_counted(self):
    r = self.rig(used=600)
    r.tick(0.0)
    r.runner.jobs[0].mark_sent()
    for _ in range(500):
      out = r.tick(0.0, dt=10.0)
    self.assertEqual((r.files.usage().used, out["requests"], out["failures"], out["lastError"]), (610, 1, 1, D.E_STUCK))

  def test_only_a_request_that_was_turned_down_is_free_when_no_cost_is_stated(self):
    for result, used in ((C.Result(C.FAILED, sent=True, http_status=500, error=C.E_HTTP), 610),
                         (C.Result(C.FAILED, sent=True, http_status=502, error=C.E_HTTP), 610),
                         (C.Result(C.FAILED, sent=True, http_status=200, error=C.E_SHAPE), 610),
                         (C.Result(C.FAILED, sent=True, http_status=429, error=C.E_RATE), 600),
                         (C.Result(C.FAILED, sent=True, http_status=200, error=C.E_RATE), 600),
                         (C.Result(C.FAILED, sent=True, http_status=500, error=C.E_HTTP, cost=0), 600),
                         (REFUSED, 600), (DENIED, 600),
                         (C.Result(C.DENIED, sent=True, http_status=403), 600)):
      r = self.rig(used=600)
      r.tick(0.0)
      r.runner.finish(result)
      r.tick(0.0)
      self.assertEqual(r.files.usage().used, used, result)

  def test_a_failure_after_sending_is_counted_and_one_before_is_not(self):
    r = self.rig(used=600)
    r.tick(0.0)
    r.runner.finish(TIMED_OUT)
    r.tick(0.0)
    self.assertEqual(r.files.usage().used, 610)
    r.tick(300.0, dt=31.0)
    r.runner.finish(NOT_SENT)
    r.tick(300.0)
    self.assertEqual(r.files.usage().used, 610)

  def test_twelve_thousand_used_still_asks_and_shows_the_notice(self):
    r = self.rig(used=12000)
    out = r.tick(0.0)
    self.assertEqual((out["block"], out["allowanceNotice"], out["allowancePaused"], out["accessesLeft"]), (R.BLOCK_NONE, True, False, 2990))

  def test_below_twelve_thousand_no_notice(self):
    out = self.rig(used=11980).tick(position=False)
    self.assertEqual((out["allowanceNotice"], out["allowancePaused"]), (False, False))

  def test_the_notice_is_decided_when_the_drive_starts(self):
    r = self.rig(used=11990)
    r.drive(700, speed=10.0)                # three lookups: the count passes 12,000 in this drive
    self.assertGreaterEqual(r.out["accessesUsed"], 12000)
    self.assertFalse(r.out["allowanceNotice"])
    again = Rig(r.files, boot="boot-b")     # the next drive
    self.assertTrue(again.tick(position=False)["allowanceNotice"])

  def test_the_notice_holds_for_the_whole_drive(self):
    r = self.rig(used=12500)
    r.drive(400, speed=10.0)
    self.assertTrue(r.out["allowanceNotice"])

  def test_at_the_reserve_lookups_stop(self):
    r = self.rig(used=14500)
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["block"], out["requests"], out["allowanceNotice"], out["allowancePaused"], out["accessesLeft"]),
                     (R.BLOCK_BUDGET, 0, True, True, 500))

  def test_the_reserve_is_reached_in_a_drive(self):
    r = self.rig(used=14480)
    r.drive(1000, speed=10.0)
    self.assertEqual((r.out["requests"], r.out["block"], r.out["allowancePaused"], r.files.usage().used), (2, R.BLOCK_BUDGET, True, 14500))

  def low_figure(self) -> Rig:
    r = self.rig(used=100)
    r.tick(0.0)
    r.runner.finish(ok(remaining=400))
    out = r.tick(0.0)
    self.assertEqual((out["allowancePaused"], out["accessesLeft"], out["accessesUsed"]), (True, 400, 14600))
    for i in range(400):       # that figure is as old as its answer: one request per drive may refresh it
      if len(r.runner.jobs) == 2:
        break
      r.tick(100.0 * i)
    self.assertEqual(len(r.runner.jobs), 2)
    return r

  def test_the_services_lower_figure_stops_it_but_for_one_request_a_drive(self):
    r = self.low_figure()
    r.runner.finish(ok(remaining=390))
    for i in range(400):
      out = r.tick(50000.0 + 100.0 * i)
    self.assertEqual((out["requests"], out["block"], out["allowancePaused"], out["accessesLeft"]), (2, R.BLOCK_BUDGET, True, 390))

  def test_only_a_few_drives_in_a_period_spend_a_request_on_the_services_figure(self):
    files = FakeFiles({D.KEY_NAME: KEY_TEXT, D.COUNT_NAME: count(used=3000, remaining=500)})
    asked = []
    for drive in range(R.FIGURE_PROBES + 3):
      r = Rig(files, now=1000.0 + 5000.0 * drive)
      out = r.tick(0.0)
      asked.append(out["requests"])
      if out["requests"]:
        r.runner.finish(ok(remaining=490 - 10 * drive))      # the figure was true: the key is used elsewhere too
        out = r.tick(0.0)
      self.assertTrue(out["allowancePaused"])
    self.assertEqual(asked, [1] * R.FIGURE_PROBES + [0, 0, 0])
    self.assertEqual((files.usage().probes, files.usage().used), (R.FIGURE_PROBES, 3000 + 10 * R.FIGURE_PROBES))

  def test_a_fresh_figure_from_the_service_ends_that_stop(self):
    r = self.low_figure()
    r.runner.finish(ok(remaining=14000))
    self.assertFalse(r.tick(50000.0)["allowancePaused"])
    self.assertEqual(len(r.drive(700, speed=10.0, start=50000.0)), 2)

  def test_a_refusal_stops_this_drive_and_is_saved(self):
    r = self.rig(used=900)
    r.tick(0.0)
    r.runner.finish(REFUSED)
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["requests"], out["refusals"], out["block"], out["lastResult"], out["allowancePaused"]),
                     (1, 1, R.BLOCK_REFUSED, R.RESULT_REFUSED, True))
    saved = r.files.usage()
    self.assertEqual((saved.used, saved.refused), (900, True))       # a refused request costs nothing

  def test_the_drive_after_a_refusal_says_paused_and_tries_once(self):
    r = self.rig(used=900, refused=True)
    out = r.tick(0.0)
    self.assertEqual((out["allowanceNotice"], out["allowancePaused"], out["block"], out["requests"]), (True, True, R.BLOCK_NONE, 1))
    r.runner.finish(REFUSED)
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["requests"], out["block"]), (1, R.BLOCK_REFUSED))

  def test_a_probe_that_never_left_the_device_is_not_the_drives_one_probe(self):
    for kw, last, block in (({"used": 900, "refused": True}, REFUSED, R.BLOCK_REFUSED),
                            ({"used": 14500, "wall": RESET + R.PROBE_AFTER_S + 60.0}, ok(reset=RESET), R.BLOCK_BUDGET)):
      r = self.rig(**kw)
      self.assertEqual(r.tick(0.0)["requests"], 1)
      r.runner.finish(NOT_SENT)             # no network yet: nothing was sent, nothing was learned
      for _ in range(40):
        out = r.tick(0.0)
      self.assertEqual(out["requests"], 2, kw)
      r.runner.finish(last)                 # this one reached the service, which still says no
      for i in range(400):
        out = r.tick(100.0 * i)
      self.assertEqual((out["requests"], out["block"]), (2, block), kw)

  def test_an_answer_ends_a_saved_refusal(self):
    r = self.rig(used=900, refused=True)
    r.tick(0.0)
    r.runner.finish(ok())
    out = r.tick(0.0)
    self.assertEqual((out["allowancePaused"], r.files.usage().refused), (False, False))
    self.assertEqual(len(r.drive(700, speed=10.0, start=10.0)), 2)

  def test_a_key_that_is_turned_down_stops_this_drive(self):
    r = self.rig()
    r.tick(0.0)
    r.runner.finish(DENIED)
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["requests"], out["block"], out["lastResult"], r.files.usage().used), (1, R.BLOCK_DENIED, R.RESULT_DENIED, 0))

  def test_a_later_renewal_time_starts_the_count_again(self):
    r = self.rig(used=13000)
    r.tick(0.0)
    r.runner.finish(ok(reset=RESET + 30 * 86400))
    out = r.tick(0.0)
    self.assertEqual((r.files.usage().used, r.files.usage().reset, out["accessesLeft"]), (10, RESET + 30 * 86400, 14990))

  def test_a_renewal_time_far_from_the_services_clock_is_not_believed(self):
    r = self.rig(used=13000)
    r.tick(0.0)
    r.runner.finish(ok(reset=RESET + 400 * 86400))        # checked against the device's clock: the answer stated none
    r.tick(0.0)
    self.assertEqual((r.files.usage().used, r.files.usage().reset), (13010, RESET))
    r.tick(1000.0, dt=400.0)
    r.runner.finish(dataclasses.replace(ok(reset=RESET + 30 * 86400), server_t=RESET + 100.0))      # against the service's own
    r.tick(1000.0)
    self.assertEqual((r.files.usage().used, r.files.usage().reset), (10, RESET + 30 * 86400))

  def test_the_first_answer_of_a_period_does_not_stop_it_with_the_old_periods_figure(self):
    r = self.rig(used=14400, remaining=490, wall=RESET + 60.0)
    self.assertEqual(r.tick(0.0)["requests"], 1)          # the own count has room: one request to refresh the figure
    r.runner.finish(dataclasses.replace(ok(reset=RESET + 30 * 86400, remaining=480), server_t=RESET + 60.0))
    out = r.tick(0.0)
    self.assertEqual((out["allowancePaused"], out["accessesLeft"], out["serviceRemaining"]), (False, 14990, -1))
    self.assertEqual(len(r.drive(700, speed=10.0, start=10.0)), 2)

  def test_past_the_renewal_by_the_clock_no_notice_and_one_probe(self):
    r = self.rig(used=14500, wall=RESET + R.PROBE_AFTER_S + 60.0)
    out = r.tick(0.0)
    self.assertEqual((out["allowanceNotice"], out["block"], out["requests"]), (False, R.BLOCK_NONE, 1))
    r.runner.finish(ok(reset=RESET))          # the service says the period has not renewed: the clock was wrong
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["requests"], out["block"], r.files.usage().used), (1, R.BLOCK_BUDGET, 14510))

  def test_the_probe_finds_the_new_period(self):
    r = self.rig(used=14500, wall=RESET + R.PROBE_AFTER_S + 60.0)
    r.tick(0.0)
    r.runner.finish(ok(reset=RESET + 30 * 86400))
    self.assertEqual(len(r.drive(700, speed=10.0, start=10.0)), 2)
    self.assertEqual(r.out["allowancePaused"], False)

  def test_a_count_file_that_cannot_be_read_means_no_requests(self):
    for text in ("", "{", "[]", json.dumps({"v": 99}), count().replace('"used": 0', '"used": "0"'), count().replace('"used": 0', '"used": -5'),
                 count().replace('"refused": false', '"refused": 0')):
      r = Rig(FakeFiles({D.KEY_NAME: KEY_TEXT, D.COUNT_NAME: text}))
      out = r.tick(0.0)
      self.assertEqual((out["block"], len(r.runner.jobs), out["allowanceNotice"]), (R.BLOCK_COUNT_FILE, 0, False), text)
      self.assertEqual(r.files.files[D.COUNT_NAME], text)        # and it is left as it was

  def test_files_that_raise_mean_no_requests(self):
    files = FakeFiles()
    files.unreadable = True
    r = Rig(files)
    self.assertIn(r.tick(0.0)["block"], (R.BLOCK_NO_KEY, R.BLOCK_COUNT_FILE))
    self.assertEqual(len(r.runner.jobs), 0)

  def test_a_count_that_cannot_be_written_means_the_request_is_not_sent(self):
    r = self.rig(used=600)
    r.files.unwritable = True
    for i in range(400):
      out = r.tick(100.0 * i)
    self.assertEqual((out["block"], len(r.runner.jobs), out["requests"]), (R.BLOCK_COUNT_FILE, 0, 0))

  def test_a_first_run_that_cannot_write_asks_nothing(self):
    files = FakeFiles()
    files.unwritable = True
    r = Rig(files)
    self.assertEqual((r.tick(0.0)["block"], len(r.runner.jobs)), (R.BLOCK_COUNT_FILE, 0))

  def test_a_restart_in_the_same_boot_keeps_the_spacing_and_the_hours_requests(self):
    r = self.rig(requests=[900.0, 950.0])       # the clock starts at 1000 s
    self.assertEqual(r.tick(0.0)["block"], R.BLOCK_NOT_DUE)
    self.assertEqual(r.tick(0.0, dt=R.MIN_GAP_S - 52.0)["block"], R.BLOCK_NOT_DUE)
    self.assertEqual(r.tick(0.0, dt=2.0)["block"], R.BLOCK_NONE)
    self.assertEqual(len(D.decode_count(r.files.files[D.COUNT_NAME])[2]), 3)

  def test_another_boot_starts_fresh(self):
    r = Rig(FakeFiles({D.KEY_NAME: KEY_TEXT, D.COUNT_NAME: count(used=700, boot="boot-z", requests=[900.0, 950.0])}))
    self.assertEqual(r.tick(0.0)["block"], R.BLOCK_NONE)
    self.assertEqual(r.files.usage().used, 710)

  def test_the_count_file_round_trip(self):
    u = R.Usage(1230, RESET, 15000, 13000, True, 2)
    self.assertEqual(D.decode_count(D.encode_count(u, "b", [1.04, 2.0])), (u, "b", [1.0, 2.0]))
    self.assertIsNone(D.decode_count("not json"))
    good = json.loads(D.encode_count(u, "b", []))
    for bad in (dict(good, used=True), dict(good, probes=-1), dict(good, probes="2"), {k: v for k, v in good.items() if k != "probes"}):
      self.assertIsNone(D.decode_count(json.dumps(bad)), bad)


class TestLastAnswer(unittest.TestCase):
  """Every good answer is written to a file beside the key: always there to look at, and taken up again by a program
  that restarts in the same boot while the answer can still say something."""

  def answered(self, condition=R.WET) -> Rig:
    r = Rig()
    r.tick(0.0)
    self.assertNotIn(D.LAST_NAME, r.files.files)       # nothing to write before the first answer
    r.runner.finish(ok(condition=condition))
    r.tick(0.0)
    return r

  def test_every_good_answer_is_written_with_where_and_when(self):
    r = self.answered()
    kept, where, mono, wall, boot, use = D.decode_last(r.files.files[D.LAST_NAME])
    self.assertEqual(repr(kept), repr(answer(R.WET)))
    self.assertEqual((where, mono, wall, boot, use), (at(0.0), 1002.0, WALL, BOOT, True))
    r.tick(400.0, dt=400.0)
    r.runner.finish(ok(condition=R.ICE))
    r.tick(400.0)
    kept, where, mono = D.decode_last(r.files.files[D.LAST_NAME])[:3]
    self.assertEqual((kept.periods[0].condition, mono), (R.ICE, 1403.0))
    self.assertAlmostEqual(R.distance_m(where, at(400.0)), 0.0, delta=1.0)

  def test_the_file_is_plain_to_read_and_holds_no_key(self):
    r = self.answered()
    text = r.files.files[D.LAST_NAME]

    def no_constants(word):
      raise AssertionError(word)      # NaN or Infinity would not be JSON
    doc = json.loads(text, parse_constant=no_constants)
    self.assertEqual((doc["periods"][0]["condition"], doc["road_type"], doc["use"]), ("WET", "primary", True))
    self.assertIsNone(doc["periods"][0]["road_temp_c"])        # not stated in this made-up answer: null
    self.assertRegex(doc["pulled_utc"], r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ$")
    for word in ("idIDid", "secretSECRET", "client_"):
      self.assertNotIn(word, text)

  def test_a_failure_or_a_refusal_leaves_it_alone(self):
    for result in (TIMED_OUT, NOT_SENT, REFUSED, DENIED):
      r = self.answered()
      before = r.files.files[D.LAST_NAME]
      r.tick(400.0, dt=400.0)
      r.runner.finish(result)
      r.tick(400.0)
      self.assertEqual(r.files.files[D.LAST_NAME], before, result)

  def test_no_road_near_keeps_it_to_look_at_but_not_to_take_up(self):
    r = self.answered()
    r.tick(400.0, dt=400.0)
    r.runner.finish(NO_ROAD)
    r.tick(400.0)
    kept, _, _, _, _, use = D.decode_last(r.files.files[D.LAST_NAME])
    self.assertEqual((kept.periods[0].condition, use), (R.WET, False))
    again = Rig(r.files, now=r.now + 5.0)
    self.assertEqual((again.tick(400.0)["usable"], again.out["answerRestored"]), (False, False))

  def test_a_restart_in_the_same_boot_takes_it_up(self):
    r = self.answered()
    again = Rig(r.files, now=r.now + 200.0)
    out = again.tick(100.0)
    self.assertEqual((out["usable"], out["condition"], out["answerRestored"], out["answers"], out["requests"], out["lastResult"]),
                     (True, R.WET, True, 0, 0, R.RESULT_ANSWER))
    self.assertAlmostEqual(out["ageS"], 201.0, delta=0.01)
    self.assertAlmostEqual(out["movedM"], 100.0, delta=1.0)
    self.assertEqual((out["block"], out["fastRate"]), (R.BLOCK_NOT_DUE, True))     # the rules carry on as if it never stopped:
    times = again.drive(300, speed=10.0, start=100.0)                              # a wet road asks every 2 minutes, once the
    self.assertEqual(times, [21])                                                  # car is 300 m from the place asked about
    self.assertEqual((again.out["answerRestored"], again.out["usable"], again.out["answers"]), (False, True, 1))

  def test_after_a_reboot_or_when_it_is_too_old_it_is_left_alone(self):
    r = self.answered()
    before = r.files.files[D.LAST_NAME]
    for rig in (Rig(r.files, boot="boot-b", now=r.now + 5.0), Rig(r.files, now=r.now + R.USABLE_S + 5.0), Rig(r.files, now=r.now - 500.0)):
      out = rig.tick(0.0, position=False)
      self.assertEqual((out["usable"], out["answerRestored"], out["lastResult"]), (False, False, R.RESULT_NONE))
      self.assertEqual(r.files.files[D.LAST_NAME], before)      # still there to look at

  def test_without_a_boot_id_nothing_is_taken_up(self):
    # a device that cannot say which boot this is cannot tell that the saved time is on this boot's clock
    r = Rig(boot="")
    r.tick(0.0)
    r.runner.finish(ok(condition=R.WET))
    r.tick(0.0)
    self.assertEqual(D.decode_last(r.files.files[D.LAST_NAME])[4], "")
    out = Rig(r.files, boot="", now=r.now + 5.0).tick(0.0)
    self.assertEqual((out["usable"], out["answerRestored"]), (False, False))

  def test_a_write_that_fails_is_said_once(self):
    class NoLast(FakeFiles):
      def write(self, name, text):
        if name == D.LAST_NAME:
          raise OSError("no space")
        super().write(name, text)

    r = Rig(NoLast())
    r.drive(700, speed=10.0)
    self.assertEqual([line for line in r.logs if "answer http" not in line], ["road_weather: last answer not written"])

  def test_a_file_that_is_not_ours_is_ignored_and_replaced_by_the_next_answer(self):
    good = json.loads(self.answered().files.files[D.LAST_NAME])
    bad = ["", "not json", "[]", json.dumps(dict(good, v=2)), json.dumps(dict(good, lat=None)), json.dumps(dict(good, lat=120.0)),
           json.dumps(dict(good, periods=[])), json.dumps(dict(good, use="yes")), json.dumps({k: v for k, v in good.items() if k != "mono"}),
           json.dumps(dict(good, periods=[dict(good["periods"][0], t="soon")])),
           json.dumps(dict(good, periods=[dict(good["periods"][0], summary_index=300)])),      # would not fit the message's field
           json.dumps(dict(good, periods=[dict(good["periods"][0], summary_index=-2)]))]
    for text in bad:
      self.assertIsNone(D.decode_last(text), text[:40])
      r = Rig(FakeFiles({D.KEY_NAME: KEY_TEXT, D.LAST_NAME: text}))
      self.assertEqual((r.tick(0.0)["usable"], r.out["requests"]), (False, 1))
      r.runner.finish(ok())
      r.tick(0.0)
      self.assertIsNotNone(D.decode_last(r.files.files[D.LAST_NAME]))

  def test_not_being_able_to_write_or_read_it_changes_nothing_else(self):
    class NoLast(FakeFiles):
      def write(self, name, text):
        if name == D.LAST_NAME:
          raise OSError("no space")
        super().write(name, text)

      def read(self, name):
        if name == D.LAST_NAME:
          raise OSError("unreadable")
        return super().read(name)

    r = Rig(NoLast())
    self.assertEqual(len(r.drive(700, speed=10.0)), 3)
    self.assertEqual((r.out["usable"], r.out["answers"], r.out["block"]), (True, 3, R.BLOCK_NOT_DUE))
    self.assertNotIn(D.LAST_NAME, r.files.files)

  def test_the_round_trip_keeps_every_number(self):
    full = R.Answer((R.Period(t=1000.0, condition=R.SLUSH, summary_index=2, road_temp_c=-0.5, water_film_mm=0.12, ice_mm=0.0,
                              snow_cm=1.5, chance_dry=1.0, chance_wet=20.0, chance_snow=70.0, chance_ice=9.0, risk_hydroplane=3.0,
                              risk_fog=40.0, risk_blowing_snow=12.0, risk_rollover=0.0),
                     R.Period(t=1900.0)), R.ROAD_SECONDARY, 1100.0)
    text = D.encode_last(full, R.Position(12.345678, -98.765432), 77.04, 1.7e9, "b", True)
    kept, where, mono, wall, boot, use = D.decode_last(text)
    self.assertEqual(repr(kept), repr(full))
    self.assertEqual((where, mono, wall, boot, use), (R.Position(12.34568, -98.76543), 77.04, 1.7e9, "b", True))
    self.assertEqual({f.name for f in dataclasses.fields(R.Period)}, set(json.loads(text)["periods"][0]))
    long = json.loads(text)
    long["periods"] = [dict(long["periods"][1], t=2000.0 + 900.0 * i) for i in range(R.PERIODS_KEPT + 8)]
    self.assertEqual(len(D.decode_last(json.dumps(long))[0].periods), R.PERIODS_KEPT)


class TestQuiet(unittest.TestCase):
  def test_the_log_never_holds_the_key_or_a_position(self):
    r = Rig()
    r.drive(400, speed=10.0)
    r.drive(400, speed=10.0, start=5000.0, result=TIMED_OUT)
    r.drive(400, speed=10.0, start=10000.0, result=NO_ROAD)
    self.assertGreater(len(r.logs), 4)
    text = "\n".join(r.logs)
    for word in ("idIDid", "secretSECRET", "client_", "10.0", "20.0", "roadweather/"):
      self.assertNotIn(word, text)
    for line in r.logs:
      self.assertRegex(line, r"^road_weather: (answer|no_road|failed|refused|denied) http=\d+ \w* \d+\.\ds \d+B left=\d+$")

  def test_the_message_fields_never_hold_the_key_or_a_position(self):
    r = Rig()
    r.drive(10, speed=10.0)
    text = repr(r.out)
    for word in ("idIDid", "secretSECRET", "20.0", "'lat'", "'lon'"):
      self.assertNotIn(word, text)


class TestInputs(unittest.TestCase):
  def sm(self, gps=None, car=None, gps_age=0.1, car_age=0.1, gps_valid=True, recv=1):
    gps = gps or NS(hasFix=True, gpsOK=True, fused=True, horizontalAccuracy=5.0, latitude=10.0, longitude=20.0)
    car = car or NS(outsideTempC=2.5, outsideTempValid=True)
    now = 500.0
    sm = {"gpsLocationSP": gps, "carStateSP": car}
    return NS(__getitem__=None, data=sm, recv_frame={"gpsLocationSP": recv, "carStateSP": recv}, valid={"gpsLocationSP": gps_valid, "carStateSP": True},
              logMonoTime={"gpsLocationSP": int((now - gps_age) * 1e9), "carStateSP": int((now - car_age) * 1e9)}), now

  def inputs(self, **kw):
    ns, now = self.sm(**kw)

    class Sm:
      recv_frame, valid, logMonoTime = ns.recv_frame, ns.valid, ns.logMonoTime

      def __getitem__(self, name):
        return ns.data[name]
    return D.car_inputs(Sm(), now)

  def test_a_good_position_and_the_temperature(self):
    position, temp_c, temp_valid = self.inputs()
    self.assertEqual((position, temp_c, temp_valid), (R.Position(10.0, 20.0), 2.5, True))

  def test_nothing_received_yet(self):
    self.assertEqual(self.inputs(recv=0)[0], None)
    self.assertEqual(self.inputs(recv=0)[2], False)

  def test_a_position_that_is_old_invalid_or_loose(self):
    self.assertIsNone(self.inputs(gps_age=R.POSITION_FRESH_S + 0.5)[0])
    self.assertIsNone(self.inputs(gps_valid=False)[0])
    self.assertIsNone(self.inputs(gps=NS(hasFix=True, gpsOK=True, fused=False, horizontalAccuracy=5.0, latitude=10.0, longitude=20.0))[0])
    self.assertIsNone(self.inputs(gps=NS(hasFix=True, gpsOK=True, fused=True, horizontalAccuracy=40.0, latitude=10.0, longitude=20.0))[0])

  def test_an_old_temperature_is_not_one(self):
    self.assertEqual(self.inputs(car_age=D.SIGNAL_FRESH_S + 1.0)[2], False)
    self.assertEqual(self.inputs(car=NS(outsideTempC=0.0, outsideTempValid=False))[1:], (0.0, False))


class FakeParams:
  def __init__(self, values):
    self.values = dict(values)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key):
    return self.values.get(key)


class TestTunnel(unittest.TestCase):
  def connected(self, **values):
    return D.tunnel_connected(FakeParams(values), lambda: 1000.0)

  def test_switch_off_nothing_to_wait_for(self):
    self.assertTrue(self.connected())

  def test_switch_on_needs_a_fresh_connected_state(self):
    fresh = {"state": tunnel_rules.CONNECTED, "t": 990.0}
    self.assertTrue(self.connected(HomeTunnel=True, HomeTunnelState=fresh))
    self.assertTrue(self.connected(HomeTunnel=True, HomeTunnelState={"state": tunnel_rules.LOCAL, "t": 990.0}))
    self.assertFalse(self.connected(HomeTunnel=True, HomeTunnelState={"state": tunnel_rules.TRYING, "t": 990.0}))
    self.assertFalse(self.connected(HomeTunnel=True, HomeTunnelState={"state": tunnel_rules.CONNECTED, "t": 1000.0 - tunnel_rules.STATE_STALE_S}))
    self.assertFalse(self.connected(HomeTunnel=True, HomeTunnelState={"state": tunnel_rules.CONNECTED}))
    self.assertFalse(self.connected(HomeTunnel=True, HomeTunnelState="connected"))
    self.assertFalse(self.connected(HomeTunnel=True))


class TestLoop(unittest.TestCase):
  def test_a_pass_that_fails_is_reported_by_class_name_and_the_loop_goes_on(self):
    reports, passes = [], []

    class Stop(BaseException):
      pass

    def step():
      passes.append(1)
      if len(passes) == 4:
        raise Stop()
      raise ValueError("/roadweather/analytics/1,2?client_secret=topsecret")

    with self.assertRaises(Stop):
      D.loop(step, lambda: None, reports.append)
    self.assertEqual(reports, ["road_weather: pass failed ValueError x1"])
    self.assertEqual(len(passes), 4)

  def test_an_interrupt_is_not_swallowed(self):
    def step():
      raise KeyboardInterrupt()
    with self.assertRaises(KeyboardInterrupt):
      D.loop(step, lambda: None, lambda text: None)


if __name__ == "__main__":
  unittest.main()
