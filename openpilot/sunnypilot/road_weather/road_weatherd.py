"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(road-weather): the road weather lookup process. It looks up and publishes; nothing in here acts on the car.

Runs while driving with the RoadWeather switch on. Once a second it reads the car's position and outside temperature,
decides with rules.py whether a lookup is due, and publishes `roadWeatherSP`: the road state of the answer in use, the
caution verdict, and the month's allowance of accesses (selfdrived and the driving screen read that last part for the
start-of-drive notice and the status drum, notice.py). The planner reads the verdict and acts on it only with its own
setting on (sunnypilot/selfdrive/controls/lib/weather_caution/road_input.py).

`main()` is thin; RoadWeatherDaemon gets its collaborators (files, the lookup, the thread runner, clocks, the tunnel
check) injected, so the loop runs under the gate with fakes (tests/test_daemon.py).

What keeps this away from driving and from the logs:
  - the lookup runs in ONE daemon thread at a time; the loop never waits for it, and the process leaves at once when the
    manager interrupts it (the thread is never waited for, nothing but Exception is ever caught);
  - the request's address carries the account's secret: the lookup (client.py) never raises and returns only fixed
    words and class names, and this file logs nothing else. No exception text, no stack, no position;
  - selfdrived ignores this process when it is not running, and its message is in selfdrived's ignore lists.
The count of accesses is kept in a file beside the key: written BEFORE each request goes out (a request that never
answers is still counted) and settled on the answer. No count file that can be written, no requests.
Every good answer is also written to a file there (the last good answer, with where and when it was asked): it is always
there to look at, and a program that restarts in the same boot takes it up again while it is still usable.
"""
import dataclasses
import json
import math
import os
import time
from collections.abc import Callable

from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules   # pure
from openpilot.sunnypilot.road_weather import client, rules

ENABLED_KEY = "RoadWeather"
TUNNEL_SWITCH = "HomeTunnel"
TUNNEL_STATE = "HomeTunnelState"
DEVICE_DIR = os.environ.get("ROAD_WEATHER_DIR", "/data/roadweather")
KEY_NAME = "key.json"
COUNT_NAME = "count.json"
LAST_NAME = "last.json"            # the last good answer
LOCK_NAME = "lock"
BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"
KEY_RECHECK_S = 30.0
SIGNAL_FRESH_S = 2.0
NICE = 10
COUNT_VERSION = 1
LAST_VERSION = 1
E_STUCK = "stuck"                  # Result.error of a lookup the program gave up on
MAX_ABANDONED = 2                  # lookups given up on whose threads have not ended yet: with this many, no new one starts
FREE_STATUSES = (401, 403, 429)    # answers the service does not charge for, when it states no cost

RESULTS = {client.ANSWER: rules.RESULT_ANSWER, client.NO_ROAD: rules.RESULT_NO_ROAD, client.FAILED: rules.RESULT_FAILED,
           client.REFUSED: rules.RESULT_REFUSED, client.DENIED: rules.RESULT_DENIED}


CONDITION_WORDS = {number: word for word, number in rules.CONDITIONS.items()}
ROAD_WORDS = {rules.ROAD_UNKNOWN: "unknown", rules.ROAD_PRIMARY: "primary", rules.ROAD_SECONDARY: "secondary", rules.ROAD_OTHER: "other"}
ROAD_NUMBERS = {word: number for number, word in ROAD_WORDS.items()}


class DeviceFiles:
  """The feature's folder on the device: the key (put there by the owner), the count, the last good answer and a lock
  (ours)."""

  def __init__(self, directory: str = DEVICE_DIR):
    self.dir = directory
    self._lock = None

  def path(self, name: str) -> str:
    return os.path.join(self.dir, name)

  def read(self, name: str) -> str | None:
    """The file's text; None when there is no such file. Any other trouble raises."""
    try:
      with open(self.path(name), errors="replace") as f:
        return f.read(65536)
    except FileNotFoundError:
      return None

  def write(self, name: str, text: str) -> None:
    """Whole or not at all; raises when it cannot be written."""
    tmp = self.path(name) + ".tmp"
    with open(tmp, "w") as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, self.path(name))

  def lock(self) -> bool:
    """True when this process is the only copy holding the folder's lock (kept until the process ends)."""
    import fcntl

    try:
      self._lock = open(self.path(LOCK_NAME), "a")   # held open on purpose: the lock lasts as long as the process
      fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      return True
    except Exception:
      return False


class Job:
  def __init__(self):
    self.result: client.Result | None = None
    self.done = False
    self.sent = False       # the request has left (or is about to): set by the lookup itself, read when it is given up on

  def mark_sent(self) -> None:
    self.sent = True


class ThreadRunner:
  """Runs one lookup in a daemon thread: the process never waits for it and can leave while it is stuck."""

  def start(self, fn: Callable[[Callable[[], None]], client.Result]) -> Job:
    """fn(on_send) -> Result: the lookup, which calls on_send just before its request leaves."""
    import threading

    job = Job()

    def work() -> None:
      try:
        job.result = fn(job.mark_sent)
      except Exception as e:
        job.result = client.Result(client.FAILED, sent=True, error=type(e).__name__)
      job.done = True

    threading.Thread(target=work, name="road_weather_lookup", daemon=True).start()
    return job


def encode_count(u: rules.Usage, boot: str, requests: list[float]) -> str:
  return json.dumps({"v": COUNT_VERSION, "used": u.used, "reset": u.reset, "limit": u.limit, "remaining": u.remaining,
                     "refused": u.refused, "probes": u.probes, "boot": boot, "requests": [round(t, 1) for t in requests]})


def decode_count(text: str) -> tuple[rules.Usage, str, list[float]] | None:
  """The count file's text -> (usage, the boot it was written in, that boot's request times); None when it cannot be
  trusted (the caller then makes no requests: a count that cannot be read is not a count of zero)."""
  try:
    doc = json.loads(text)
    if doc["v"] != COUNT_VERSION:
      return None
    ints = [doc["used"], doc["reset"], doc["limit"], doc["remaining"], doc["probes"]]
    if any(isinstance(v, bool) or not isinstance(v, int) for v in ints) or not isinstance(doc["refused"], bool):
      return None
    used, reset, limit, remaining, probes = ints
    if used < 0 or reset < 0 or limit < 1000 or remaining < -1 or probes < 0 or not isinstance(doc["boot"], str):
      return None
    requests = [float(t) for t in doc["requests"] if isinstance(t, (int, float)) and not isinstance(t, bool) and math.isfinite(t)]
    return rules.Usage(used, reset, limit, remaining, doc["refused"], probes), doc["boot"], requests[-2 * rules.HOUR_LIMIT:]
  except Exception:
    return None


def _known(value):
  """A number for the file; one that is not known is written as null."""
  return value if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def encode_last(answer: rules.Answer, where: rules.Position, mono: float, wall: float, boot: str, use: bool) -> str:
  """The last good answer as the file's text: what the program keeps of it (the road state words as the service gives
  them), where it was asked about, and when (this boot's clock for the program, the wall clock for a reader).
  use: False once the service has said there is no road at a later place, so a restart does not take it up again."""
  periods = []
  for p in answer.periods:
    row = {name: _known(value) for name, value in dataclasses.asdict(p).items()}
    row["condition"] = CONDITION_WORDS.get(p.condition, "UNKNOWN")
    periods.append(row)
  pulled = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(wall)) if 0.0 < wall < 4.0e9 else ""
  # mono is written as it is: rounded up, a program restarting at once would find the answer dated after its own "now"
  return json.dumps({"v": LAST_VERSION, "use": bool(use), "boot": boot, "mono": mono, "wall": round(wall, 1),
                     "pulled_utc": pulled, "lat": round(where.lat, 5), "lon": round(where.lon, 5),
                     "server_t": _known(answer.server_t), "road_type": ROAD_WORDS.get(answer.road_type, "unknown"),
                     "periods": periods}, indent=1)


def decode_last(text: str) -> tuple[rules.Answer, rules.Position, float, float, str, bool] | None:
  """The file's text -> (answer, where, this-boot time, wall time, boot, use); None for anything that is not exactly
  what encode_last writes."""
  try:
    doc = json.loads(text)
    if doc["v"] != LAST_VERSION or not isinstance(doc["use"], bool) or not isinstance(doc["boot"], str):
      return None
    periods = []
    for row in doc["periods"][:rules.PERIODS_KEPT]:
      values = {}
      for field in dataclasses.fields(rules.Period):
        value = row[field.name]
        if field.name == "condition":
          values[field.name] = rules.CONDITIONS.get(value, rules.UNKNOWN) if isinstance(value, str) else rules.UNKNOWN
        elif value is None:
          values[field.name] = rules.NAN
        elif _known(value) is None:
          return None
        elif field.name == "summary_index":
          if not -1 <= value <= 100:      # the message's field is a small integer: a value outside it could not be published
            return None
          values[field.name] = int(value)
        else:
          values[field.name] = float(value)
      periods.append(rules.Period(**values))
    numbers = [doc["lat"], doc["lon"], doc["mono"], doc["wall"]]
    if not periods or not math.isfinite(periods[0].t) or any(_known(v) is None for v in numbers):
      return None
    lat, lon, mono, wall = (float(v) for v in numbers)
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      return None
    server_t = doc["server_t"]
    answer = rules.Answer(tuple(periods), ROAD_NUMBERS.get(doc["road_type"], rules.ROAD_UNKNOWN),
                          rules.NAN if _known(server_t) is None else float(server_t))
    return answer, rules.Position(lat, lon), mono, wall, doc["boot"], doc["use"]
  except Exception:
    return None


class RoadWeatherDaemon:
  def __init__(self, files, fetch: Callable, runner, mono: Callable[[], float], wall: Callable[[], float], boot_id: str,
               tunnel_ok: Callable[[], bool], log: Callable[[str], None] = lambda text: None):
    self.files, self.fetch, self.runner, self.mono, self.wall = files, fetch, runner, mono, wall
    self.boot_id, self.tunnel_ok, self.log = boot_id, tunnel_ok, log

    self.key: client.Key | None = None
    self.key_checked = -math.inf
    self.job: Job | None = None
    self.asking_at: rules.Position | None = None      # where the request in flight was asked about
    self.asked_at: rules.Position | None = None       # where the last answer or "no road near" was asked about
    self.seen_at: rules.Position | None = None        # the last good position
    self.answer: rules.Answer | None = None
    self.answer_t = 0.0
    self.last_result = rules.RESULT_NONE
    self.fail_streak = 0
    self.cold = False
    self.level = rules.LEVEL_NONE                     # the verdict of the pass before (the heavy-water lines' memory)
    self.denied = self.refused_now = self.probe_spent = self.probing = self.probing_figure = False
    self.abandoned: list[Job] = []                    # lookups given up on whose threads have not ended yet
    self.keep_failed = False
    self.failed_at: rules.Position | None = None      # where the last request that failed after it was sent was asked
    self.kept: tuple[rules.Answer, rules.Position, float, float] | None = None    # what the last-answer file holds for use
    self.restored = False                             # the answer in memory was read back from that file
    self.n_requests = self.n_answers = self.n_no_road = self.n_failures = self.n_refusals = 0
    self.last_http, self.last_error, self.last_duration, self.last_size = 0, "", rules.NAN, 0

    try:
      self.only_copy = bool(files.lock())
    except Exception:
      self.only_copy = False
    self.usage, self.requests, self.count_ok = self._load_count()
    self.last_request_t: float | None = max(self.requests) if self.requests else None
    # decided once, from the saved count: the notice is about the start of the drive, not about crossing the line in it
    self.notice = bool(self.count_ok and rules.notice(self.usage, self._wall()))
    self._restore(self.mono())

  # --- the count file --------------------------------------------------------------------------------------------------
  def _wall(self) -> float:
    try:
      return float(self.wall())
    except Exception:
      return 0.0

  def _load_count(self) -> tuple[rules.Usage, list[float], bool]:
    try:
      text = self.files.read(COUNT_NAME)
    except Exception:
      return rules.Usage(), [], False
    if text is None:      # a first run: start at nothing, and prove the file can be written before anything is asked
      return rules.Usage(), [], self._save(rules.Usage(), [])
    decoded = decode_count(text)
    if decoded is None:
      return rules.Usage(), [], False
    usage, boot, requests = decoded
    now = self.mono()
    same_boot = bool(boot) and boot == self.boot_id
    return usage, ([t for t in requests if 0.0 <= now - t < rules.HOUR_S] if same_boot else []), True

  def _save(self, usage: rules.Usage, requests: list[float]) -> bool:
    try:
      self.files.write(COUNT_NAME, encode_count(usage, self.boot_id, requests))
      return True
    except Exception:
      return False

  # --- the last good answer --------------------------------------------------------------------------------------------
  def _restore(self, now: float) -> None:
    """A restart in the same boot (the program stops and starts with the car) takes up the saved answer while it is
    still young enough to say something. After a reboot this boot's clock cannot date it, so it is left alone."""
    try:
      text = self.files.read(LAST_NAME)
    except Exception:
      return
    decoded = decode_last(text) if text is not None else None
    if decoded is None:
      return
    answer, where, mono, wall, boot, use = decoded
    if not use or not boot or boot != self.boot_id or not (0.0 <= now - mono <= rules.USABLE_S):
      return
    self.answer, self.answer_t, self.asked_at = answer, mono, where
    self.kept = (answer, where, mono, wall)
    self.last_result, self.restored = rules.RESULT_ANSWER, True

  def _keep(self, use: bool) -> bool:
    """Write what is kept to the last-answer file. Not being able to changes nothing else: the answer is in memory."""
    if self.kept is None:
      return False
    answer, where, mono, wall = self.kept
    try:
      self.files.write(LAST_NAME, encode_last(answer, where, mono, wall, self.boot_id, use))
      return True
    except Exception:
      return False

  # --- the key ---------------------------------------------------------------------------------------------------------
  def _load_key(self, now: float) -> None:
    if self.key is not None or now - self.key_checked < KEY_RECHECK_S:
      return
    self.key_checked = now
    try:
      text = self.files.read(KEY_NAME)
    except Exception:
      text = None
    self.key = client.parse_key(text) if text is not None else None

  # --- requests --------------------------------------------------------------------------------------------------------
  def _ask(self, now: float, position: rules.Position) -> bool:
    was_paused = rules.paused(self.usage)
    figure = was_paused and not self.usage.refused and rules.own_room(self.usage)      # only the service's figure says stop
    usage = rules.begin(self.usage)
    requests = [t for t in self.requests if 0.0 <= now - t < rules.HOUR_S] + [now]
    if not self._save(usage, requests):       # not counted, so not sent
      self.count_ok = False
      return False
    self.usage, self.requests = usage, requests
    self.probing = was_paused      # the drive's one request while stopped: spent only once it has reached the service
    self.probing_figure = figure
    self.last_request_t, self.asking_at = now, position
    self.n_requests += 1
    key, fetch = self.key, self.fetch
    try:
      self.job = self.runner.start(lambda on_send: fetch(position.lat, position.lon, key, on_send=on_send))
    except Exception as e:
      self._settle(client.Result(client.FAILED, sent=False, error=type(e).__name__), now)
    return True

  def _finish(self, now: float) -> None:
    job = self.job
    if job is None:
      return
    if not job.done:
      # the client ends a lookup itself within its own limit; one that is still out long after that (the system's name
      # lookup has no limit of ours) is given up on, so a single stuck lookup cannot end the drive's lookups. Its thread
      # is left to end by itself and whatever it brings back is dropped. It stays counted only if its request had left:
      # one stuck before that (the name lookup, the connection) cannot have been charged, and is free to be tried again.
      if self.last_request_t is not None and now - self.last_request_t >= rules.GIVE_UP_S:
        self.job = None
        self.abandoned.append(job)
        self._settle(client.Result(client.FAILED, sent=bool(job.sent), error=E_STUCK, duration_s=now - self.last_request_t), now)
      return
    self.job = None
    result = job.result
    self._settle(result if isinstance(result, client.Result) else client.Result(client.FAILED, sent=True, error="no_result"), now)

  def _settle(self, r: client.Result, now: float) -> None:
    """now: this pass's time. An answer is dated with it, not with a second look at the clock: that would be later than
    the pass's own "now", and an answer from the future is not usable."""
    refused, denied = r.kind == client.REFUSED, r.kind == client.DENIED
    cost = r.cost
    if cost is None and (refused or denied or r.http_status in FREE_STATUSES or r.error == client.E_RATE):
      cost = 0      # the service does not charge for a request it turns down (any other error counts as a full lookup)
    self.usage = rules.settle(self.usage, r.sent, cost, r.reset, r.limit, r.remaining, refused,
                              answered=r.kind in (client.ANSWER, client.NO_ROAD),
                              server_t=r.server_t if r.server_t is not None else self._wall(),
                              figure_probe=self.probing_figure)
    self.probing_figure = False
    if self.probing and r.sent:
      self.probe_spent = True
    self.probing = False
    failed = r.kind not in (client.ANSWER, client.NO_ROAD) and not refused and not denied
    self.failed_at = self.asking_at if failed and r.sent else None
    if not self._save(self.usage, self.requests):
      self.count_ok = False
    self.last_result = RESULTS.get(r.kind, rules.RESULT_FAILED)
    self.last_http, self.last_error, self.last_duration, self.last_size = r.http_status, r.error, r.duration_s, r.size
    if r.kind == client.ANSWER and r.answer is not None:
      self.answer, self.answer_t, self.asked_at = r.answer, now, self.asking_at
      self.restored = False
      if self.asking_at is not None:
        self.kept = (r.answer, self.asking_at, self.answer_t, self._wall())
        if not self._keep(True) and not self.keep_failed:
          self.keep_failed = True
          self.log("road_weather: last answer not written")      # said once; the answer itself is in use all the same
      self.fail_streak = 0
      self.n_answers += 1
    elif r.kind == client.NO_ROAD:     # the service knows no road here: what it said about the last place is not about this one
      self.answer, self.asked_at = None, self.asking_at
      self.restored = False
      self._keep(False)                # the file keeps the last good answer to look at, marked as not to be taken up again
      self.kept = None
      self.fail_streak = 0
      self.n_no_road += 1
    elif refused:
      self.refused_now = True
      self.fail_streak = 0
      self.n_refusals += 1
    elif denied:
      self.denied = True
      self.fail_streak = 0
      self.n_failures += 1
    else:
      self.last_result = rules.RESULT_FAILED
      self.fail_streak += 1
      self.n_failures += 1
    self.log(f"road_weather: {r.kind} http={int(r.http_status)} {r.error} {r.duration_s:.1f}s {int(r.size)}B left={rules.left(self.usage)}")

  # --- one second --------------------------------------------------------------------------------------------------------
  def tick(self, position: rules.Position | None, temp_c: float = rules.NAN, temp_valid: bool = False) -> dict:
    """One pass: take in a finished lookup, start one when due, and return the message's fields by name."""
    now = self.mono()
    self._load_key(now)
    self._finish(now)
    self.abandoned = [job for job in self.abandoned if not job.done]
    if position is not None:
      self.seen_at = position
    self.cold = rules.cold(self.cold, temp_c, temp_valid)

    here = position if position is not None else self.seen_at
    moved = rules.distance_m(self.asked_at, here) if self.asked_at is not None and here is not None else None
    period, index, offset, age = None, 0, rules.NAN, rules.NAN
    if self.answer is not None:
      age = now - self.answer_t
      if moved is not None and rules.usable(age, moved):
        index, offset = rules.period_in_use(self.answer, age)
        period = self.answer.periods[index]
    fast = self.cold or (period is not None and period.condition not in (rules.DRY, rules.UNKNOWN))

    moved_failed = rules.distance_m(self.failed_at, here) if self.failed_at is not None and here is not None else None
    is_due = rules.due(now, self.last_request_t, self.last_result, self.fail_streak, moved, fast, moved_failed)
    block = rules.block(self.key is not None, self.count_ok, self.only_copy, self.denied, self.refused_now, self.usage,
                        self._wall(), self.probe_spent, self.job is not None or len(self.abandoned) >= MAX_ABANDONED,
                        rules.requests_in_hour(self.requests, now),
                        position is not None, is_due)
    if block == rules.BLOCK_NONE:
      try:
        connected = bool(self.tunnel_ok())
      except Exception:
        connected = False
      if not connected:
        block = rules.BLOCK_NO_TUNNEL
      elif not self._ask(now, position):
        block = rules.BLOCK_COUNT_FILE

    level, reason = rules.verdict(period, self.level)   # the pass before decides which of the two heavy-water lines applies
    self.level = level
    p = period if period is not None else rules.Period(t=rules.NAN)
    return {
      "block": block, "lastResult": self.last_result, "usable": period is not None,
      "condition": p.condition, "summaryIndex": p.summary_index,
      "roadType": self.answer.road_type if period is not None else rules.ROAD_UNKNOWN,
      "periodIndex": index, "periodOffsetS": offset, "ageS": age, "movedM": rules.NAN if moved is None else moved,
      "roadTempC": p.road_temp_c, "waterFilmMm": p.water_film_mm, "iceMm": p.ice_mm, "snowCm": p.snow_cm,
      "chanceDry": p.chance_dry, "chanceWet": p.chance_wet, "chanceSnow": p.chance_snow, "chanceIce": p.chance_ice,
      "riskHydroplane": p.risk_hydroplane, "riskFog": p.risk_fog, "riskBlowingSnow": p.risk_blowing_snow,
      "riskRollover": p.risk_rollover,
      "shadowLevel": level, "shadowReason": reason,
      "cold": self.cold, "fastRate": bool(fast), "inFlight": self.job is not None,
      "answerRestored": bool(self.restored and period is not None),
      "requests": self.n_requests, "answers": self.n_answers, "noRoad": self.n_no_road, "failures": self.n_failures,
      "refusals": self.n_refusals,
      "lastHttpStatus": int(self.last_http), "lastError": str(self.last_error)[:40], "lastDurationS": self.last_duration,
      "lastBytes": int(self.last_size),
      "accessesUsed": rules.used_up(self.usage), "accessesLeft": rules.left(self.usage), "accessesLimit": self.usage.limit,
      "serviceRemaining": self.usage.remaining,
      "allowanceNotice": self.notice, "allowancePaused": rules.paused(self.usage),
      "rulesVersion": rules.RULES_VERSION,
    }


def wall_time() -> float:
  # the wall clock is the point here: it is compared with the service's stated renewal time, and with nothing else
  return time.time()  # noqa: TID251


def read_boot_id() -> str:
  try:
    with open(BOOT_ID_PATH) as f:
      return f.read(64).strip()
  except Exception:
    return ""


def tunnel_connected(params, mono: Callable[[], float]) -> bool:
  """With the Home Tunnel switch on the device's traffic goes through the tunnel or nowhere: a request made while the
  tunnel is not up would be counted for nothing. Switch off: nothing to wait for."""
  if not params.get_bool(TUNNEL_SWITCH):
    return True
  state = params.get(TUNNEL_STATE)
  if not isinstance(state, dict) or state.get("state") not in (tunnel_rules.CONNECTED, tunnel_rules.LOCAL):
    return False
  t = state.get("t")
  return isinstance(t, (int, float)) and 0.0 <= mono() - t < tunnel_rules.STATE_STALE_S


def car_inputs(sm, now: float) -> tuple[rules.Position | None, float, bool]:
  """(a position good enough to ask about or None, the car's outside temperature, whether that temperature is one)."""
  position = None
  if sm.recv_frame["gpsLocationSP"] > 0 and sm.valid["gpsLocationSP"]:
    gps = sm["gpsLocationSP"]
    age = now - sm.logMonoTime["gpsLocationSP"] * 1e-9
    if rules.good_position(gps.hasFix, gps.gpsOK, gps.fused, gps.horizontalAccuracy, gps.latitude, gps.longitude, age):
      position = rules.Position(float(gps.latitude), float(gps.longitude))
  temp_c, temp_valid = rules.NAN, False
  if sm.recv_frame["carStateSP"] > 0 and 0.0 <= now - sm.logMonoTime["carStateSP"] * 1e-9 <= SIGNAL_FRESH_S:
    temp_c, temp_valid = float(sm["carStateSP"].outsideTempC), bool(sm["carStateSP"].outsideTempValid)
  return position, temp_c, temp_valid


def fill(message, fields: dict) -> None:
  for name, value in fields.items():
    setattr(message, name, value)


def loop(step: Callable[[], None], wait: Callable[[], None], report: Callable[[str], None]) -> None:
  """Forever: one pass, then the wait. A pass that fails is counted and reported by its class name only (never the text
  of an exception: it could hold the request's address). Only Exception is caught, so the manager's interrupt ends the
  process at once, wherever it lands."""
  faults = 0
  while True:
    try:
      step()
    except Exception as e:
      faults += 1
      if faults in (1, 10, 100) or faults % 1000 == 0:
        report(f"road_weather: pass failed {type(e).__name__} x{faults}")
    wait()


def run() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from openpilot.common.realtime import Ratekeeper
  from openpilot.common.swaglog import cloudlog

  try:
    os.nice(NICE)
  except OSError:
    pass
  params = Params()
  sm = messaging.SubMaster(["gpsLocationSP", "carStateSP"])
  pm = messaging.PubMaster(["roadWeatherSP"])
  daemon = RoadWeatherDaemon(DeviceFiles(), client.fetch, ThreadRunner(), time.monotonic, wall_time, read_boot_id(),
                             lambda: tunnel_connected(params, time.monotonic), log=cloudlog.warning)
  rk = Ratekeeper(1.0, print_delay_threshold=None)

  def step() -> None:
    sm.update(0)
    position, temp_c, temp_valid = car_inputs(sm, time.monotonic())
    msg = messaging.new_message("roadWeatherSP", valid=True)
    fill(msg.roadWeatherSP, daemon.tick(position, temp_c, temp_valid))
    pm.send("roadWeatherSP", msg)

  loop(step, rk.keep_time, cloudlog.error)


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    run()
  except Exception as e:     # nothing but the manager's interrupt leaves this process with a report
    cloudlog.error(f"road_weather: stopped {type(e).__name__}")


if __name__ == "__main__":
  main()
