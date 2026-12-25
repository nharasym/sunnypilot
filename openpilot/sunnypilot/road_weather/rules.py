"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(road-weather): the decisions of the road weather lookup, pure (no clock, no file, no network, no message).

The program (road_weatherd.py) asks a road weather service for the state of the road at the car's position and publishes
the answer. Nothing in here acts on the car: the planner reads the published verdict and acts on it only with its own
setting on (sunnypilot/selfdrive/controls/lib/weather_caution/road_input.py). This module decides
  - when a position is good enough to ask about and when a request is due (the two rates, the distances, the pauses);
  - what the month's allowance of accesses allows (the count, the notice, the stop, the renewal);
  - which of the answer's periods is in use, for how long the answer is usable, and the caution verdict.
Every number here is a first value to tune from the drive logs.
"""
import dataclasses
import math

RULES_VERSION = 2            # in every message; the planner acts only on its own version (road_input.py)

# --- when to ask ---------------------------------------------------------------------------------------------------------
SLOW_S = 300.0              # between requests when the road is dry and the air is mild
FAST_S = 120.0              # between requests when it matters: the car reads cold, or the answer in use is not dry
MIN_GAP_S = 120.0           # never closer together than this (but see BACKOFF_S after a failure)
FAR_M = 5000.0              # driven this far since the point last asked about: due, whatever the time (not under MIN_GAP_S)
MOVED_M = 300.0             # not driven this far since the point last asked about: not due (a parked car spends nothing)
NO_ROAD_WAIT_S = 300.0      # after "no supported road near": both this long ...
NO_ROAD_MOVE_M = 1000.0     # ... and this far before the next request
BACKOFF_S = (30.0, 60.0, 120.0, 240.0, 300.0)   # after the 1st, 2nd ... failed request in a row
HOUR_LIMIT = 45             # requests in any hour, whatever the rules above say
GIVE_UP_S = 60.0            # a lookup still out after this is given up on and counted as failed (the client's own limit is
                            # 20 s from the start of the connection; the name lookup before it is the system's)
HOUR_S = 3600.0

COLD_ON_C = 3.0             # the car's outside temperature at or below this: cold ...
COLD_OFF_C = 5.0            # ... until it is at or above this

ACCURACY_MAX_M = 25.0       # a position worse than this may be off the road for the service (it snaps within about 50 m)
POSITION_FRESH_S = 2.0

# --- the answer ----------------------------------------------------------------------------------------------------------
USABLE_S = 1200.0           # an answer older than this says nothing about the road any more ...
USABLE_M = 10000.0          # ... and neither does one asked for further away than this
PERIODS_KEPT = 12           # of the answer's periods (15-minute steps): far more than USABLE_S can reach
TIME_SANE_BEFORE_S = 900.0  # the service's own clock against its first period: this much before ...
TIME_SANE_AFTER_S = 1800.0  # ... to this much after, or the first period's time is used in its place

# road state, in the service's order from harmless to worst (the message's enum has the same order)
UNKNOWN, DRY, MOIST, WET, SLUSH, SNOW, ICE = range(7)
CONDITIONS = {"DRY": DRY, "MOIST": MOIST, "WET": WET, "SLUSH": SLUSH, "SNOW": SNOW, "ICE": ICE}

ROAD_UNKNOWN, ROAD_PRIMARY, ROAD_SECONDARY, ROAD_OTHER = range(4)
ROAD_TYPES = {"primary": ROAD_PRIMARY, "secondary": ROAD_SECONDARY}

# --- the verdict (the planner's road input reads it) -----------------------------------------------------------------------
LEVEL_NONE, LEVEL_NORMAL, LEVEL_WET, LEVEL_HEAVY_WATER, LEVEL_ICY = range(5)
REASON_NONE, REASON_DRY, REASON_MOIST, REASON_WET, REASON_WATER_FILM, REASON_HYDROPLANE, REASON_SLUSH, REASON_SNOW, \
  REASON_ICE, REASON_ICE_CHANCE = range(10)
ICE_CHANCE_PCT = 50.0       # a chance of ice at or above this counts as icy whatever the stated road state
WATER_FILM_MM = 0.7         # a wet road with this much water on it: the stricter "heavy water" tier ...
WATER_FILM_OUT_MM = 0.5     # ... which then lasts until the water is below this
HYDROPLANE_PCT = 20.0       # so does a hydroplane risk at or above this, whatever the stated road state ...
HYDROPLANE_OUT_PCT = 16.0   # ... until it is below this

# --- the allowance ---------------------------------------------------------------------------------------------------------
ALLOWANCE = 15000           # accesses in a period (a month) on the free plan, until the service states its own figure
LOOKUP_COST = 10            # accesses for one detailed lookup, until the service states the cost of a request
NOTICE_AT = 12000           # accesses used: from here the start-of-drive notice is shown, lookups carry on
RESERVE = 500               # accesses left: at or under this the program stops asking (14,500 used of 15,000)
RENEWAL_STEP_S = 3600       # an answer's renewal time later than the stored one by more than this: a new period
PROBE_AFTER_S = 3600        # stopped by the count: one request per drive once the clock is this far past the renewal
FIGURE_PROBES = 3           # stopped by the service's figure alone: this many requests in a period may go out to refresh it
RENEWAL_BEFORE_S = 86400    # a stated renewal time is believed only from this long before the service's own clock ...
RENEWAL_AHEAD_S = 35 * 86400  # ... to this far ahead of it (a period is a month)

# why no request is being made (the message's enum has the same order)
BLOCK_NONE, BLOCK_NO_KEY, BLOCK_COUNT_FILE, BLOCK_SECOND_COPY, BLOCK_DENIED, BLOCK_REFUSED, BLOCK_BUDGET, BLOCK_HOUR_LIMIT, \
  BLOCK_IN_FLIGHT, BLOCK_NO_POSITION, BLOCK_NOT_DUE, BLOCK_NO_TUNNEL = range(12)
# how the last finished request ended (the message's enum has the same order)
RESULT_NONE, RESULT_ANSWER, RESULT_NO_ROAD, RESULT_FAILED, RESULT_REFUSED, RESULT_DENIED = range(6)

NAN = math.nan


def number(value, low: float = -math.inf, high: float = math.inf) -> float:
  """A finite number within [low, high] as a float; NaN for anything else (missing, a bool, text, out of range)."""
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return NAN
  value = float(value)
  return value if math.isfinite(value) and low <= value <= high else NAN


@dataclasses.dataclass(frozen=True)
class Position:
  lat: float
  lon: float


def good_position(has_fix: bool, fresh: bool, fused: bool, accuracy_m: float, lat: float, lon: float, age_s: float) -> bool:
  """Worth asking about: a fix, a raw fix in the last moments, the fused track valid, an accuracy that is stated (above 0)
  and tight enough to be on the road, coordinates that are real (the message carries 0, 0 without a fix)."""
  if not (has_fix and fresh and fused):
    return False
  if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (accuracy_m, lat, lon, age_s)):
    return False
  if not (0.0 < accuracy_m <= ACCURACY_MAX_M and 0.0 <= age_s <= POSITION_FRESH_S):
    return False
  return abs(lat) <= 90.0 and abs(lon) <= 180.0 and not (abs(lat) < 1e-6 and abs(lon) < 1e-6)


def distance_m(a: Position, b: Position) -> float:
  """Great-circle distance; the short ranges here need nothing finer."""
  p1, p2 = math.radians(a.lat), math.radians(b.lat)
  h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(b.lon - a.lon) / 2) ** 2
  return 2 * 6371000.0 * math.asin(min(1.0, math.sqrt(h)))


def cold(previous: bool, temp_c: float, valid: bool) -> bool:
  """The car's own outside temperature says cold. A temperature that is not valid is not cold (0.0 is what an unset one reads)."""
  if not valid or not isinstance(temp_c, (int, float)) or not math.isfinite(temp_c):
    return False
  if temp_c <= COLD_ON_C:
    return True
  if temp_c >= COLD_OFF_C:
    return False
  return bool(previous)


def backoff_s(failures: int) -> float:
  return BACKOFF_S[max(0, min(failures, len(BACKOFF_S)) - 1)]


def requests_in_hour(times: list[float], now: float) -> int:
  return sum(1 for t in times if 0.0 <= now - t < HOUR_S)


def due(now: float, last_request_t: float | None, last_result: int, failures: int, moved_m: float | None, fast: bool,
        moved_since_sent_failure_m: float | None = None) -> bool:
  """A request is due by time and distance alone (the caller has checked everything else).
  last_request_t: when the last request was started in this boot (None: never). moved_m: driven since the point last asked
  about with an answer or a "no road near" (None: no such point). moved_since_sent_failure_m: driven since the point of
  the last request that failed after it was sent, which the service may have charged (None: the last failure, if any,
  never left the device)."""
  if last_request_t is None:
    return True
  since = now - last_request_t
  if since < 0:           # a saved time from ahead of this clock: treat as just asked
    return False
  if failures > 0:      # a parked car does not pay for the same failure again and again; one that never left is free to retry
    return since >= backoff_s(failures) and (moved_since_sent_failure_m is None or moved_since_sent_failure_m >= MOVED_M)
  if last_result in (RESULT_NONE, RESULT_FAILED, RESULT_REFUSED, RESULT_DENIED) or moved_m is None:
    return since >= MIN_GAP_S       # a restart in the same boot: nothing answered yet in this run, keep the spacing
  if last_result == RESULT_NO_ROAD:
    return since >= NO_ROAD_WAIT_S and moved_m >= NO_ROAD_MOVE_M
  if moved_m < MOVED_M or since < MIN_GAP_S:
    return False
  return since >= (FAST_S if fast else SLOW_S) or moved_m >= FAR_M


# --- the answer ------------------------------------------------------------------------------------------------------------
@dataclasses.dataclass(frozen=True)
class Period:
  t: float                  # the period's start, the service's clock (epoch s)
  condition: int = UNKNOWN
  summary_index: int = -1
  road_temp_c: float = NAN
  water_film_mm: float = NAN
  ice_mm: float = NAN
  snow_cm: float = NAN
  chance_dry: float = NAN   # percent
  chance_wet: float = NAN
  chance_snow: float = NAN
  chance_ice: float = NAN
  risk_hydroplane: float = NAN
  risk_fog: float = NAN
  risk_blowing_snow: float = NAN
  risk_rollover: float = NAN


@dataclasses.dataclass(frozen=True)
class Answer:
  periods: tuple[Period, ...]
  road_type: int = ROAD_UNKNOWN
  server_t: float = NAN     # the service's clock when it answered (epoch s); NaN: not stated


def period_in_use(answer: Answer, elapsed_s: float) -> tuple[int, float]:
  """(index of the period in force, seconds into it) `elapsed_s` after the answer arrived. The service's own clock and
  period times place "now"; the device's clock is not used. Anything odd (no stated time, a time far from the first period,
  period times that do not rise) falls back to the first period."""
  periods = answer.periods
  if not periods:
    return 0, 0.0
  first = periods[0].t
  start = answer.server_t
  if not (math.isfinite(start) and first - TIME_SANE_BEFORE_S <= start <= first + TIME_SANE_AFTER_S):
    start = first
  now = start + max(0.0, elapsed_s)
  if any(not (math.isfinite(p.t) and (i == 0 or p.t > periods[i - 1].t)) for i, p in enumerate(periods)):
    return 0, max(0.0, now - first) if math.isfinite(first) else 0.0
  index = 0
  for i, p in enumerate(periods):
    if p.t <= now:
      index = i
  return index, max(0.0, now - periods[index].t)


def usable(age_s: float, moved_m: float) -> bool:
  return 0.0 <= age_s <= USABLE_S and 0.0 <= moved_m <= USABLE_M


def verdict(p: Period | None, previous: int = LEVEL_NONE) -> tuple[int, int]:
  """(level, the reason). No usable period or an unknown road state: no verdict, never "normal". A damp (moist) road is
  normal: only a wet one starts anything. previous: the level this gave on the pass before; while that was heavy water
  the two lower "out" lines apply, so a road that sits near a line does not go back and forth across it."""
  if p is None or p.condition == UNKNOWN:
    return LEVEL_NONE, REASON_NONE
  if p.condition == ICE:
    return LEVEL_ICY, REASON_ICE
  if p.condition == SNOW:
    return LEVEL_ICY, REASON_SNOW
  if p.condition == SLUSH:
    return LEVEL_ICY, REASON_SLUSH
  if p.chance_ice >= ICE_CHANCE_PCT:          # NaN compares False
    return LEVEL_ICY, REASON_ICE_CHANCE
  heavy = previous == LEVEL_HEAVY_WATER
  if p.condition == WET and p.water_film_mm >= (WATER_FILM_OUT_MM if heavy else WATER_FILM_MM):
    return LEVEL_HEAVY_WATER, REASON_WATER_FILM
  if p.risk_hydroplane >= (HYDROPLANE_OUT_PCT if heavy else HYDROPLANE_PCT):
    return LEVEL_HEAVY_WATER, REASON_HYDROPLANE
  if p.condition == WET:
    return LEVEL_WET, REASON_WET
  if p.condition == MOIST:
    return LEVEL_NORMAL, REASON_MOIST
  return LEVEL_NORMAL, REASON_DRY


# --- the allowance ---------------------------------------------------------------------------------------------------------
@dataclasses.dataclass(frozen=True)
class Usage:
  used: int = 0             # accesses counted this period, the request in flight included
  reset: int = 0            # the service's renewal time (epoch s); 0: not stated yet
  limit: int = ALLOWANCE
  remaining: int = -1       # the service's own "remaining" at its last answer; -1: not stated
  refused: bool = False     # the service's last word was a refusal
  probes: int = 0           # requests sent this period while only the service's figure said stop (FIGURE_PROBES)


def left(u: Usage) -> int:
  """Accesses left: by the program's own count, or by the service's figure when that is lower."""
  own = max(0, u.limit - u.used)
  return own if u.remaining < 0 else max(0, min(own, u.remaining))


def used_up(u: Usage) -> int:
  return max(0, u.limit - left(u))


def notice(u: Usage, wall: float) -> bool:
  """Show the start-of-drive notice. Not once the clock is past the stored renewal: the count is last period's then."""
  if u.reset > 0 and wall > u.reset:
    return False
  return u.refused or used_up(u) >= NOTICE_AT


def paused(u: Usage) -> bool:
  return u.refused or left(u) <= RESERVE


def own_room(u: Usage) -> bool:
  """The program's own count is above the reserve (so a stop, if any, comes from the service's figure or a refusal)."""
  return u.limit - u.used > RESERVE


def probe_allowed(u: Usage, wall: float) -> bool:
  """Stopped, yet one request per drive may go out to find out whether the allowance is back: after a refusal always (a
  refused request costs nothing); when the program's own count has room and only the service's figure says stop (that
  figure is only as fresh as the last answer, and nothing else can refresh it), a few times in a period and no more, for
  the figure may well be true and every such request is paid from the reserve; otherwise only once the clock is well
  past the stored renewal."""
  if u.refused:
    return True
  if own_room(u) and u.probes < FIGURE_PROBES:
    return True
  return u.reset > 0 and wall > u.reset + PROBE_AFTER_S


def begin(u: Usage) -> Usage:
  """A request is about to be sent: count it now, so a request whose answer never arrives is not lost."""
  return dataclasses.replace(u, used=u.used + LOOKUP_COST)


def settle(u: Usage, sent: bool, cost: int | None, reset: int | None, limit: int | None, remaining: int | None,
           refused: bool, answered: bool, server_t: float | None = None, figure_probe: bool = False) -> Usage:
  """The request counted by begin() has ended. cost: what the service says it charged (None: not stated, which counts as
  a full lookup when anything was sent and as nothing when the connection was never made). A renewal time later than the
  stored one starts the count again with this request as its first. server_t: the service's clock at this answer (the
  caller gives the device's when the answer had none); a renewal time that is not within a period of it is not believed,
  so one wrong figure cannot zero the count or put the next renewal out of reach. figure_probe: this request went out
  while only the service's figure said stop; one that was sent is counted against FIGURE_PROBES."""
  used, stored_reset, was_refused, known_remaining = u.used, u.reset, u.refused, u.remaining
  probes = u.probes + 1 if figure_probe and sent else u.probes
  believed = (reset is not None and reset > 0 and server_t is not None and math.isfinite(server_t)
              and -RENEWAL_BEFORE_S <= reset - server_t <= RENEWAL_AHEAD_S)
  new_period = False
  if believed:
    if stored_reset > 0 and reset > stored_reset + RENEWAL_STEP_S:
      used, was_refused, known_remaining, new_period, probes = LOOKUP_COST, False, -1, True, 0
    if reset > stored_reset:
      stored_reset = reset
  if cost is None or not (0 <= cost <= 1000):
    cost = LOOKUP_COST if sent else 0
  used = max(0, used - LOOKUP_COST + cost)
  new_limit = limit if limit is not None and 1000 <= limit <= 100_000_000 else u.limit
  if remaining is not None and 0 <= remaining <= new_limit and not new_period:
    known_remaining = remaining       # not from the answer that starts a period: its figure may still be the old period's
  if refused:
    was_refused = True
  elif answered:
    was_refused = False
  return Usage(used=used, reset=stored_reset, limit=new_limit, remaining=known_remaining, refused=was_refused, probes=probes)


def block(has_key: bool, count_file_ok: bool, only_copy: bool, denied: bool, refused_this_drive: bool, u: Usage, wall: float,
          probe_spent: bool, in_flight: bool, recent_requests: int, position_ok: bool, is_due: bool) -> int:
  """Why no request goes out now, the first reason that holds; BLOCK_NONE: ask (the caller still checks the tunnel, last,
  because that costs a read)."""
  if not has_key:
    return BLOCK_NO_KEY
  if not only_copy:
    return BLOCK_SECOND_COPY
  if not count_file_ok:
    return BLOCK_COUNT_FILE
  if denied:
    return BLOCK_DENIED
  if refused_this_drive:
    return BLOCK_REFUSED
  if in_flight:
    return BLOCK_IN_FLIGHT
  if paused(u) and (probe_spent or not probe_allowed(u, wall)):
    return BLOCK_REFUSED if u.refused else BLOCK_BUDGET
  if recent_requests >= HOUR_LIMIT:
    return BLOCK_HOUR_LIMIT
  if not position_ok:
    return BLOCK_NO_POSITION
  if not is_due:
    return BLOCK_NOT_DUE
  return BLOCK_NONE
