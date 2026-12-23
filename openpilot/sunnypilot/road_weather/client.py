"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(road-weather): one road weather request and the reading of its answer.

The account's id and secret can only be sent in the request's address, so the address must never reach a log, a message
or an error report. The rules this file keeps:
  - fetch() never raises: every failure comes back as a Result whose `error` is an exception's class name or one of the
    fixed words below, never text taken from an exception or from the answer;
  - one fixed https host, the standard library's plain connection: no redirect is followed, no proxy or environment
    setting is read, nothing is retried, every request has its own connection;
  - the answer is read up to MAX_BYTES and within TOTAL_S, and only the fields named here are kept (no coordinates, no
    road or place name).
"""
import dataclasses
import json
import math
import time
from collections.abc import Callable
from email.utils import parsedate_to_datetime

from openpilot.sunnypilot.road_weather import rules

HOST = "data.api.xweather.com"
PORT = 443
ENDPOINT = "/roadweather/analytics/"
CONNECT_TIMEOUT_S = 5.0
READ_TIMEOUT_S = 10.0
MIN_LEFT_S = 5.0            # with less than this left of the total once connected, nothing is sent: it would be paid for
                            # and given up on
TOTAL_S = 20.0              # from the start of the connection to the last byte read (the name lookup before it has its own
                            # limits in the system; the program gives up on a lookup that outlasts rules.GIVE_UP_S)
MAX_BYTES = 256 * 1024
CHUNK = 16 * 1024
RATE_CODE = "maxhits_min"    # the service's word for its per-minute limit
KEY_MAX_LEN = 128
KEY_CHARS = frozenset("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_.~")

# Result.kind
ANSWER, NO_ROAD, REFUSED, DENIED, FAILED = "answer", "no_road", "refused", "denied", "failed"
# fixed words for Result.error (anything else there is an exception's class name)
E_TOO_BIG, E_SLOW, E_NOT_JSON, E_SHAPE, E_HTTP, E_API, E_KEY = "too_big", "too_slow", "not_json", "shape", "http", "api", "key"
E_RATE = "rate"             # asked too fast for the service's short-term limit: wait and ask again, the month is not used up


@dataclasses.dataclass(frozen=True)
class Key:
  client_id: str = dataclasses.field(repr=False)        # never shown, whatever formats a Key
  client_secret: str = dataclasses.field(repr=False)


@dataclasses.dataclass(frozen=True)
class Result:
  kind: str
  sent: bool = False                # anything may have left the device (the count treats a request that was sent as spent)
  http_status: int = 0
  cost: int | None = None           # accesses the service says this request cost
  limit: int | None = None          # the period's allowance, as the service states it
  remaining: int | None = None      # what the service says is left
  reset: int | None = None          # the service's renewal time (epoch s)
  server_t: float | None = None     # the service's clock at this answer (epoch s): what the renewal time is checked against
  answer: rules.Answer | None = None
  error: str = ""
  size: int = 0
  duration_s: float = 0.0


def valid_key(key) -> bool:
  """Two plain tokens: nothing that could change the request's address or need escaping in it."""
  if not isinstance(key, Key):
    return False
  return all(isinstance(part, str) and 0 < len(part) <= KEY_MAX_LEN and set(part) <= KEY_CHARS for part in (key.client_id, key.client_secret))


def parse_key(text) -> Key | None:
  """The key file's content -> Key, or None for anything that is not two plain tokens."""
  try:
    doc = json.loads(text)
    key = Key(doc["client_id"], doc["client_secret"])
  except Exception:
    return None
  return key if valid_key(key) else None


def request_path(lat: float, lon: float, key: Key) -> str:
  """The request's path and query. Five decimals (about a metre): no more of the position than the service can use."""
  return f"{ENDPOINT}{lat:.5f},{lon:.5f}?client_id={key.client_id}&client_secret={key.client_secret}"


def connect():
  """A connection to the service, made (so a failure here means nothing was sent). Imports here: the process manager
  imports the program's module before it forks, and has no use for these."""
  import http.client
  import ssl

  conn = http.client.HTTPSConnection(HOST, PORT, timeout=CONNECT_TIMEOUT_S, context=ssl.create_default_context())
  conn.connect()
  conn.sock.settimeout(READ_TIMEOUT_S)
  return conn


def _header_int(headers, name: str) -> int | None:
  try:
    value = headers.get(name)
    return int(str(value).strip()) if value is not None else None
  except Exception:
    return None


def _header_time(headers, name: str) -> float | None:
  try:
    value = headers.get(name)
    return parsedate_to_datetime(str(value)).timestamp() if value is not None else None
  except Exception:
    return None


def _period(doc) -> rules.Period | None:
  if not isinstance(doc, dict):
    return None
  t = rules.number(doc.get("timestamp"), 1e9, 1e11)
  if math.isnan(t):
    return None
  surface = doc.get("roadSurface") if isinstance(doc.get("roadSurface"), dict) else {}
  chance = surface.get("conditionProbability") if isinstance(surface.get("conditionProbability"), dict) else {}
  risk = doc.get("riskProbability") if isinstance(doc.get("riskProbability"), dict) else {}
  condition = surface.get("condition")
  summary = rules.number(doc.get("summaryIndex"), 0, 100)
  return rules.Period(
    t=t,
    condition=rules.CONDITIONS.get(condition.upper(), rules.UNKNOWN) if isinstance(condition, str) else rules.UNKNOWN,
    summary_index=-1 if math.isnan(summary) else int(summary),
    road_temp_c=rules.number(surface.get("tempC"), -90, 90),
    water_film_mm=rules.number(surface.get("waterFilmThicknessMM"), 0, 1000),
    ice_mm=rules.number(surface.get("iceThicknessMM"), 0, 1000),
    snow_cm=rules.number(surface.get("snowThicknessCM"), 0, 1000),
    chance_dry=rules.number(chance.get("dry"), 0, 100),
    chance_wet=rules.number(chance.get("wet"), 0, 100),
    chance_snow=rules.number(chance.get("snow"), 0, 100),
    chance_ice=rules.number(chance.get("ice"), 0, 100),
    risk_hydroplane=rules.number(risk.get("hydroplane"), 0, 100),
    risk_fog=rules.number(risk.get("lowVisFog"), 0, 100),
    risk_blowing_snow=rules.number(risk.get("lowVisBlowingSnow"), 0, 100),
    risk_rollover=rules.number(risk.get("truckRollover"), 0, 100),
  )


def parse_answer(doc, server_t: float | None) -> rules.Answer | None:
  """The first place of an answer -> Answer, or None when it holds no period that can be read."""
  try:
    place = doc["response"][0]
    periods = []
    for raw in place["periods"][:rules.PERIODS_KEPT]:
      p = _period(raw)
      if p is None:
        break
      periods.append(p)
    if not periods:
      return None
    road = place.get("road") if isinstance(place.get("road"), dict) else {}
    kind = road.get("type")
    road_type = rules.ROAD_TYPES.get(kind.lower(), rules.ROAD_OTHER) if isinstance(kind, str) and kind else rules.ROAD_UNKNOWN
    return rules.Answer(tuple(periods), road_type, rules.NAN if server_t is None else float(server_t))
  except Exception:
    return None


def interpret(status: int, headers, body: bytes) -> Result:
  """What an HTTP answer means. Pure: `headers` is anything with .get(name)."""
  reset = _header_time(headers, "X-Ratelimit-Reset-Period")
  server_t = _header_time(headers, "Date")
  common = {"sent": True, "http_status": int(status), "cost": _header_int(headers, "X-Cost-Tokens"),
            "limit": _header_int(headers, "X-Ratelimit-Limit-Period"), "remaining": _header_int(headers, "X-Ratelimit-Remaining-Period"),
            "reset": None if reset is None else int(reset), "server_t": server_t, "size": len(body)}
  try:
    doc = json.loads(body)
  except Exception:
    doc = None
  error = doc.get("error") if isinstance(doc, dict) else None
  code = error.get("code") if isinstance(error, dict) else None
  code = code.lower() if isinstance(code, str) else ""
  if code == RATE_CODE:               # the short-term limit, whatever the status: not the month's allowance
    return Result(FAILED, error=E_RATE, **common)
  if status == 429:
    return Result(REFUSED, **common)
  if status in (401, 403):
    return Result(DENIED, **common)
  if status != 200:
    return Result(FAILED, error=E_HTTP, **common)
  if doc is None:
    return Result(FAILED, error=E_NOT_JSON, **common)
  if not isinstance(doc, dict):
    return Result(FAILED, error=E_SHAPE, **common)
  if code:
    if code == "warn_no_data":
      return Result(NO_ROAD, **common)
    if code.startswith("maxhits"):
      return Result(REFUSED, **common)
    if code in ("invalid_client", "insufficient_scope"):
      return Result(DENIED, **common)
    if not code.startswith("warn"):
      return Result(FAILED, error=E_API, **common)
  answer = parse_answer(doc, server_t)
  if answer is None:
    return Result(FAILED, error=E_SHAPE, **common)
  return Result(ANSWER, answer=answer, **common)


def fetch(lat: float, lon: float, key: Key, connect: Callable = connect, clock: Callable[[], float] = time.monotonic,
          on_send: Callable[[], None] | None = None) -> Result:
  """One lookup. Never raises, never keeps or returns the request's address or any text of an exception.
  on_send: called just before the request leaves, so whoever gives up on a lookup that never returns knows whether it
  can have been charged."""
  start = clock()
  deadline = start + TOTAL_S
  sent = False
  conn = None
  try:
    if not valid_key(key):
      return Result(FAILED, error=E_KEY)
    path = request_path(float(lat), float(lon), key)
    conn = connect()
    sock = getattr(conn, "sock", None)    # the connection lets go of it when the answer says "close"; the answer keeps it open
    remaining = deadline - clock()
    if remaining < MIN_LEFT_S:            # the connection took nearly all of the total: nothing is sent
      return Result(FAILED, error=E_SLOW, duration_s=clock() - start)
    if sock is not None:                  # sending the request and reading the answer's first lines: within what is left too
      sock.settimeout(max(0.05, min(READ_TIMEOUT_S, remaining)))
    if on_send is not None:
      on_send()
    sent = True
    conn.request("GET", path, headers={"Accept": "application/json", "User-Agent": "road-weather", "Connection": "close"})
    response = conn.getresponse()
    body = b""
    while True:
      remaining = deadline - clock()
      if remaining <= 0:
        return Result(FAILED, sent=True, http_status=int(response.status), error=E_SLOW, size=len(body), duration_s=clock() - start)
      if sock is not None:
        try:      # each read may only wait for what is left of the total
          sock.settimeout(max(0.05, min(READ_TIMEOUT_S, remaining)))
        except OSError:
          sock = None     # the answer is complete and the socket closed with it: the next read returns nothing, at once
      chunk = response.read1(CHUNK)   # what has arrived, at most one wait: read() would wait for a full chunk, past the total
      if not chunk:
        break
      body += chunk
      if len(body) > MAX_BYTES:
        return Result(FAILED, sent=True, http_status=int(response.status), error=E_TOO_BIG, size=len(body), duration_s=clock() - start)
    return dataclasses.replace(interpret(int(response.status), response.headers, body), duration_s=clock() - start)
  except Exception as e:
    word = type(e).__name__
    late = clock() >= deadline
    if word == "TimeoutError" and sent and late:
      word = E_SLOW       # the last wait was cut to what was left of the total: the same end as running out between reads
    return Result(FAILED, sent=sent, error=word, duration_s=clock() - start)
  finally:
    try:
      if conn is not None:
        conn.close()
    except Exception:
      pass
