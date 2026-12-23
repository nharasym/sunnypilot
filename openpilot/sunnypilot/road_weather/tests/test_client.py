"""HL-FEAT(road-weather): one request and the reading of its answer. Plain unittest; no network: the connection is a fake,
or the real HTTP reader on a local socket pair. Every answer here is made up in the service's shape (the places, roads and
numbers are not real)."""
import ast
import http.client
import json
import os
import socket
import threading
import time
import unittest
from unittest import mock

from openpilot.sunnypilot.road_weather import client as C
from openpilot.sunnypilot.road_weather import rules as R

KEY = C.Key("idIDid0123456789", "secretSECRET0123456789secret")
LAT, LON = 12.345678, -98.765432
T0 = 1_700_000_100
HEADERS = {"X-Cost-Tokens": "10", "X-Ratelimit-Limit-Period": "15000", "X-Ratelimit-Remaining-Period": "14990",
           "X-Ratelimit-Reset-Period": "Fri, 15 Dec 2023 00:00:00 GMT", "Date": "Tue, 14 Nov 2023 22:20:00 GMT"}
RESET = 1702598400
DATE = 1700000400


def a_period(i=0, condition="MOIST", **surface):
  road = {"condition": condition, "tempC": 2.5, "tempF": 36.5, "waterFilmThicknessMM": 0.026, "snowThicknessCM": 0,
          "iceThicknessMM": 0, "conditionProbability": {"dry": 10, "wet": 85, "snow": 3, "ice": 2}}
  road.update(surface)
  return {"timestamp": T0 + 900 * i, "dateTimeISO": "made-up", "summary": "GREEN", "summaryIndex": 0, "roadSurface": road,
          "riskProbability": {"truckRollover": 0, "hydroplane": 7, "lowVisFog": 1, "lowVisBlowingSnow": 0}, "weatherConditions": None}


def an_answer(periods=None, road_type="primary"):
  return {"success": True, "error": None, "response": [{
    "id": "made-up", "dataSource": "made-up", "road": {"type": road_type, "name": "Nowhere Road"},
    "loc": {"lat": 1.5, "long": 2.5}, "place": {"name": "nowhere", "state": "xx", "country": "xx"},
    "periods": periods if periods is not None else [a_period(i) for i in range(27)], "profile": {"elevM": 100, "tz": "Nowhere/Nowhere"}}]}


def body(doc) -> bytes:
  return json.dumps(doc).encode()


NO_ROAD = {"success": True, "error": {"code": "warn_no_data", "description": "No nearby supported roads found"}, "response": []}


class FakeResponse:
  """Has read1() alone: the real reader's read(n) waits for n bytes or the end, which no total time limit survives."""

  def __init__(self, status, headers, data, chunk=None):
    self.status, self.headers, self.data, self.chunk = status, headers, data, chunk
    self.reads = 0

  def read1(self, n):
    self.reads += 1
    n = min(n, self.chunk) if self.chunk else n
    out, self.data = self.data[:n], self.data[n:]
    return out


class FakeSock:
  """Like the real one, it is closed once the whole answer has been read: a timeout set after that raises."""

  def __init__(self):
    self.timeouts = []
    self.response = None

  def settimeout(self, t):
    if self.response is not None and not self.response.data and self.response.reads > 0:
      raise OSError(9, "Bad file descriptor")
    self.timeouts.append(t)


class FakeConn:
  def __init__(self, response=None, fail_request=None, fail_response=None):
    self.response, self.fail_request, self.fail_response = response, fail_request, fail_response
    self.sock = FakeSock()
    self.sock.response = response
    self.requests, self.closed, self.timeouts_at_request = [], 0, None

  def request(self, method, path, headers=None):
    self.requests.append((method, path, dict(headers or {})))
    self.timeouts_at_request = len(self.sock.timeouts)
    if self.fail_request is not None:
      raise self.fail_request

  def getresponse(self):
    if self.fail_response is not None:
      raise self.fail_response
    self.sock = None        # "Connection: close": the real connection hands its socket to the answer here
    return self.response

  def close(self):
    self.closed += 1


class Connector:
  def __init__(self, conn=None, fail=None):
    self.conn, self.fail, self.calls = conn, fail, 0

  def __call__(self):
    self.calls += 1
    if self.fail is not None:
      raise self.fail
    return self.conn


class TestKey(unittest.TestCase):
  def test_a_key_file(self):
    self.assertEqual(C.parse_key(json.dumps({"client_id": KEY.client_id, "client_secret": KEY.client_secret})), KEY)

  def test_a_key_never_shows_itself(self):
    for text in (repr(KEY), str(KEY), f"{KEY}", f"{KEY!r}", repr([KEY]), repr({"key": KEY})):
      self.assertNotIn(KEY.client_id, text)
      self.assertNotIn(KEY.client_secret, text)
    self.assertEqual(KEY, C.Key(KEY.client_id, KEY.client_secret))      # still compared by its two parts

  def test_anything_else_is_no_key(self):
    for text in ("", "not json", "[]", json.dumps({"client_id": "a"}), json.dumps({"client_id": "a", "client_secret": ""}),
                 json.dumps({"client_id": "a b", "client_secret": "c"}), json.dumps({"client_id": "a&x=1", "client_secret": "c"}),
                 json.dumps({"client_id": "a", "client_secret": "c\n"}), json.dumps({"client_id": 5, "client_secret": "c"}),
                 json.dumps({"client_id": "a" * (C.KEY_MAX_LEN + 1), "client_secret": "c"}), None):
      self.assertIsNone(C.parse_key(text), text)

  def test_the_address_is_the_detailed_lookup_at_five_decimals(self):
    self.assertEqual(C.request_path(LAT, LON, KEY),
                     f"/roadweather/analytics/12.34568,-98.76543?client_id={KEY.client_id}&client_secret={KEY.client_secret}")

  def test_one_fixed_https_host(self):
    self.assertEqual((C.HOST, C.PORT), ("data.api.xweather.com", 443))


class TestInterpret(unittest.TestCase):
  def test_an_answer(self):
    r = C.interpret(200, HEADERS, body(an_answer()))
    self.assertEqual((r.kind, r.sent, r.http_status, r.cost, r.limit, r.remaining, r.reset), (C.ANSWER, True, 200, 10, 15000, 14990, RESET))
    self.assertEqual(len(r.answer.periods), R.PERIODS_KEPT)
    self.assertEqual(r.answer.server_t, float(DATE))
    self.assertEqual(r.answer.road_type, R.ROAD_PRIMARY)
    p = r.answer.periods[1]
    self.assertEqual((p.t, p.condition, p.summary_index, p.road_temp_c, p.water_film_mm, p.ice_mm, p.snow_cm),
                     (float(T0 + 900), R.MOIST, 0, 2.5, 0.026, 0.0, 0.0))
    self.assertEqual((p.chance_dry, p.chance_wet, p.chance_snow, p.chance_ice), (10.0, 85.0, 3.0, 2.0))
    self.assertEqual((p.risk_hydroplane, p.risk_fog, p.risk_blowing_snow, p.risk_rollover), (7.0, 1.0, 0.0, 0.0))

  def test_nothing_of_the_place_is_kept(self):
    r = C.interpret(200, HEADERS, body(an_answer()))
    text = repr(r)
    for word in ("Nowhere", "nowhere", "1.5", "made-up", "elev"):
      self.assertNotIn(word, text)

  def test_every_road_state(self):
    for word, state in R.CONDITIONS.items():
      r = C.interpret(200, HEADERS, body(an_answer([a_period(0, word)])))
      self.assertEqual(r.answer.periods[0].condition, state)
    self.assertEqual(C.interpret(200, HEADERS, body(an_answer([a_period(0, "SOMETHING NEW")]))).answer.periods[0].condition, R.UNKNOWN)
    self.assertEqual(C.interpret(200, HEADERS, body(an_answer([a_period(0, None)]))).answer.periods[0].condition, R.UNKNOWN)

  def test_missing_and_odd_numbers_are_not_a_number(self):
    p = a_period(0, "WET", tempC=None, waterFilmThicknessMM="deep", iceThicknessMM=True, conditionProbability=None)
    p["riskProbability"] = {"hydroplane": 250}
    del p["summaryIndex"]
    got = C.interpret(200, HEADERS, body(an_answer([p]))).answer.periods[0]
    for value in (got.road_temp_c, got.water_film_mm, got.ice_mm, got.chance_ice, got.risk_hydroplane, got.risk_fog):
      self.assertNotEqual(value, value)      # NaN
    self.assertEqual((got.condition, got.summary_index, got.snow_cm), (R.WET, -1, 0.0))

  def test_road_types(self):
    for word, kind in (("primary", R.ROAD_PRIMARY), ("Secondary", R.ROAD_SECONDARY), ("track", R.ROAD_OTHER), ("", R.ROAD_UNKNOWN), (None, R.ROAD_UNKNOWN)):
      self.assertEqual(C.interpret(200, HEADERS, body(an_answer(road_type=word))).answer.road_type, kind)

  def test_periods_stop_at_the_first_that_cannot_be_read(self):
    periods = [a_period(0), a_period(1), {"timestamp": "soon"}, a_period(3)]
    self.assertEqual(len(C.interpret(200, HEADERS, body(an_answer(periods))).answer.periods), 2)

  def test_no_road_near(self):
    r = C.interpret(200, HEADERS, body(NO_ROAD))
    self.assertEqual((r.kind, r.cost, r.answer), (C.NO_ROAD, 10, None))

  def test_a_refusal_in_either_form(self):
    self.assertEqual(C.interpret(429, {}, b"").kind, C.REFUSED)
    self.assertEqual(C.interpret(429, {}, b"<html>").kind, C.REFUSED)
    for code in ("maxhits_daily", "maxhits_period", "MAXHITS"):
      doc = {"success": False, "error": {"code": code, "description": "x"}, "response": []}
      self.assertEqual(C.interpret(200, HEADERS, body(doc)).kind, C.REFUSED)
      self.assertEqual(C.interpret(429, HEADERS, body(doc)).kind, C.REFUSED)

  def test_the_short_term_limit_is_a_failure_to_retry_not_the_month_running_out(self):
    doc = {"success": False, "error": {"code": "maxhits_min", "description": "x"}, "response": []}
    for status in (200, 429):
      r = C.interpret(status, HEADERS, body(doc))
      self.assertEqual((r.kind, r.error, r.sent, r.http_status), (C.FAILED, C.E_RATE, True, status))

  def test_the_services_clock_comes_with_every_result_that_states_it(self):
    self.assertEqual(C.interpret(200, HEADERS, body(an_answer())).server_t, DATE)
    self.assertEqual(C.interpret(200, HEADERS, body(NO_ROAD)).server_t, DATE)
    self.assertEqual(C.interpret(429, HEADERS, b"").server_t, DATE)
    self.assertEqual(C.interpret(500, HEADERS, b"oops").server_t, DATE)
    self.assertIsNone(C.interpret(500, {}, b"oops").server_t)

  def test_a_key_that_is_turned_down(self):
    self.assertEqual(C.interpret(401, {}, b"").kind, C.DENIED)
    self.assertEqual(C.interpret(403, {}, b"").kind, C.DENIED)
    doc = {"success": False, "error": {"code": "invalid_client", "description": "x"}, "response": []}
    self.assertEqual(C.interpret(200, HEADERS, body(doc)).kind, C.DENIED)

  def test_failures_carry_a_fixed_word(self):
    self.assertEqual((C.interpret(500, {}, b"oops").kind, C.interpret(500, {}, b"oops").error), (C.FAILED, C.E_HTTP))
    self.assertEqual(C.interpret(200, HEADERS, b"<html>").error, C.E_NOT_JSON)
    self.assertEqual(C.interpret(200, HEADERS, b"[1, 2]").error, C.E_SHAPE)
    self.assertEqual(C.interpret(200, HEADERS, body({"success": True, "error": None, "response": []})).error, C.E_SHAPE)
    self.assertEqual(C.interpret(200, HEADERS, body(an_answer([]))).error, C.E_SHAPE)
    doc = {"success": False, "error": {"code": "invalid_location", "description": "x"}, "response": []}
    self.assertEqual(C.interpret(200, HEADERS, body(doc)).error, C.E_API)

  def test_another_warning_with_an_answer_is_an_answer(self):
    doc = an_answer()
    doc["error"] = {"code": "warn_location", "description": "x"}
    self.assertEqual(C.interpret(200, HEADERS, body(doc)).kind, C.ANSWER)

  def test_headers_that_are_missing_or_odd(self):
    r = C.interpret(200, {"X-Cost-Tokens": "ten", "X-Ratelimit-Reset-Period": "soon"}, body(an_answer()))
    self.assertEqual((r.kind, r.cost, r.limit, r.remaining, r.reset), (C.ANSWER, None, None, None, None))
    self.assertNotEqual(r.answer.server_t, r.answer.server_t)      # no Date: NaN


class TestFetch(unittest.TestCase):
  def setUp(self):
    self.now = 100.0

  def clock(self):
    return self.now

  def test_one_request_on_one_connection(self):
    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer()), chunk=1000))
    connect = Connector(conn)
    r = C.fetch(LAT, LON, KEY, connect=connect, clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.cost), (C.ANSWER, True, 10))
    self.assertEqual(connect.calls, 1)
    self.assertEqual(len(conn.requests), 1)
    method, path, headers = conn.requests[0]
    self.assertEqual((method, path), ("GET", C.request_path(LAT, LON, KEY)))
    self.assertEqual(headers["Connection"], "close")
    self.assertEqual(conn.closed, 1)
    self.assertEqual(r.size, len(body(an_answer())))
    self.assertGreater(conn.response.reads, 5)
    self.assertEqual(conn.timeouts_at_request, 1)       # the wait for the request and the answer's first lines is set before it leaves

  def test_the_lookup_says_when_its_request_leaves(self):
    said = []
    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer())))
    conn.request = lambda *a, **k: said.append("request")
    C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock, on_send=lambda: said.append("leaving"))
    self.assertEqual(said, ["leaving", "request"])
    for connect in (Connector(fail=TimeoutError("timed out")), Connector(FakeConn())):
      said.clear()
      key = KEY if connect.fail is not None else C.Key("a b", "c")
      C.fetch(LAT, LON, key, connect=connect, clock=self.clock, on_send=lambda: said.append("leaving"))
      self.assertEqual(said, [])                        # no connection, or no usable key: nothing left

  def test_a_notice_that_fails_sends_nothing(self):
    def bad():
      raise RuntimeError("no")
    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer())))
    r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock, on_send=bad)
    self.assertEqual((r.kind, r.sent, r.error, len(conn.requests)), (C.FAILED, False, "RuntimeError", 0))

  def test_the_socket_closing_with_the_last_byte_is_not_a_failure(self):
    # found against the real service: the socket is closed when the answer has been read in full, and the read loop's
    # next timeout setting raised. An answer that ends exactly on a chunk and one that does not are both whole
    for size in (C.CHUNK, 2 * C.CHUNK, 100, 12647):
      data = body(an_answer()).ljust(max(size, len(body(an_answer()))))
      conn = FakeConn(FakeResponse(200, HEADERS, data, chunk=size))
      sock = conn.sock
      r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
      self.assertEqual((r.kind, r.error, r.size), (C.ANSWER, "", len(data)), size)
      self.assertGreater(len(sock.timeouts), 0)

  def test_a_connection_that_cannot_be_made_sent_nothing(self):
    connect = Connector(fail=TimeoutError("timed out"))
    r = C.fetch(LAT, LON, KEY, connect=connect, clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error, connect.calls), (C.FAILED, False, "TimeoutError", 1))      # and no second try

  def test_a_failure_after_the_connection_counts_as_sent(self):
    conn = FakeConn(fail_response=ConnectionResetError("reset"))
    r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error, conn.closed), (C.FAILED, True, "ConnectionResetError", 1))
    conn = FakeConn(fail_request=BrokenPipeError("pipe"))
    r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error, conn.closed), (C.FAILED, True, "BrokenPipeError", 1))

  def test_an_exception_that_quotes_the_address_gives_nothing_away(self):
    path = C.request_path(LAT, LON, KEY)
    for conn in (FakeConn(fail_request=ValueError(f"URL can't contain control characters. {path!r}")),
                 FakeConn(fail_response=OSError(f"Max retries exceeded with url: {path}"))):
      r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
      text = repr(r)
      for word in (KEY.client_id, KEY.client_secret, "12.345", "98.765", "roadweather"):
        self.assertNotIn(word, text)
      self.assertIn(r.error, ("ValueError", "OSError"))

  def test_no_result_ever_holds_the_key_or_the_position(self):
    results = [C.fetch(LAT, LON, KEY, connect=Connector(FakeConn(FakeResponse(200, HEADERS, body(an_answer())))), clock=self.clock),
               C.fetch(LAT, LON, KEY, connect=Connector(FakeConn(FakeResponse(200, HEADERS, body(NO_ROAD)))), clock=self.clock),
               C.fetch(LAT, LON, KEY, connect=Connector(FakeConn(FakeResponse(429, {}, b""))), clock=self.clock),
               C.fetch(LAT, LON, KEY, connect=Connector(fail=OSError("x")), clock=self.clock)]
    self.assertEqual([r.kind for r in results], [C.ANSWER, C.NO_ROAD, C.REFUSED, C.FAILED])
    for r in results:
      for word in (KEY.client_id, KEY.client_secret, "12.345", "98.765"):
        self.assertNotIn(word, repr(r))

  def test_an_answer_that_is_too_big_is_cut_off(self):
    conn = FakeConn(FakeResponse(200, HEADERS, b"x" * (C.MAX_BYTES + C.CHUNK * 4)))
    r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error), (C.FAILED, True, C.E_TOO_BIG))
    self.assertLessEqual(r.size, C.MAX_BYTES + C.CHUNK)
    self.assertEqual(conn.closed, 1)

  def test_an_answer_that_drips_in_is_given_up_on(self):
    test = self

    class Slow(FakeResponse):
      def read1(self, n):
        test.now += 3.0
        return super().read1(n)

    conn = FakeConn(Slow(200, HEADERS, body(an_answer()), chunk=100))
    sock = conn.sock
    r = C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error), (C.FAILED, True, C.E_SLOW))
    self.assertLessEqual(conn.response.reads, int(C.TOTAL_S / 3.0) + 1)
    self.assertGreater(min(sock.timeouts), 0.0)
    self.assertLessEqual(max(sock.timeouts), C.READ_TIMEOUT_S)
    self.assertLess(sock.timeouts[-1], 3.0)       # the last read may only wait for what is left of the total

  def test_the_total_runs_from_before_the_connection(self):
    test = self

    class SlowConnector(Connector):
      takes = 0.0

      def __call__(self):
        test.now += self.takes
        return super().__call__()

    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer())))
    connect = SlowConnector(conn)
    connect.takes = C.TOTAL_S + 1.0
    r = C.fetch(LAT, LON, KEY, connect=connect, clock=self.clock)
    self.assertEqual((r.kind, r.sent, r.error, len(conn.requests), conn.closed), (C.FAILED, False, C.E_SLOW, 0, 1))
    # a connection that took most of the total leaves the request and the answer only the rest
    self.now = 100.0
    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer()), chunk=1000))
    sock = conn.sock
    connect = SlowConnector(conn)
    connect.takes = C.TOTAL_S - C.MIN_LEFT_S - 1.0
    r = C.fetch(LAT, LON, KEY, connect=connect, clock=self.clock)
    self.assertEqual(r.kind, C.ANSWER)
    self.assertGreater(len(sock.timeouts), 1)
    self.assertLessEqual(max(sock.timeouts), C.MIN_LEFT_S + 1.0)
    # with too little left to expect an answer, nothing is sent: it would be paid for and then given up on
    for left in (C.MIN_LEFT_S - 0.01, 0.5):
      self.now = 100.0
      conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer())))
      connect = SlowConnector(conn)
      connect.takes = C.TOTAL_S - left
      r = C.fetch(LAT, LON, KEY, connect=connect, clock=self.clock)
      self.assertEqual((r.kind, r.sent, r.error, len(conn.requests)), (C.FAILED, False, C.E_SLOW, 0), left)

  def test_a_key_that_is_not_plain_never_connects(self):
    connect = Connector(FakeConn())
    for key in (C.Key("a b", "c"), C.Key("a", "c&d=e"), None, "text"):
      r = C.fetch(LAT, LON, key, connect=connect, clock=self.clock)
      self.assertEqual((r.kind, r.sent, r.error), (C.FAILED, False, C.E_KEY))
    self.assertEqual(connect.calls, 0)

  def test_a_close_that_fails_changes_nothing(self):
    conn = FakeConn(FakeResponse(200, HEADERS, body(an_answer())))

    def bad_close():
      raise OSError("gone")
    conn.close = bad_close
    self.assertEqual(C.fetch(LAT, LON, KEY, connect=Connector(conn), clock=self.clock).kind, C.ANSWER)


class TestRealReader(unittest.TestCase):
  """The same lookup through the real HTTP connection and answer reader, on a local socket pair (no network). The fakes
  above hand out short reads; the real reader's plain read waits for a whole chunk, and a made-up reader cannot show that
  the total time limit holds against it."""

  def serve(self, data: bytes, pieces: int, gap_s: float):
    lines = ["HTTP/1.1 200 OK", "Content-Type: application/json", "Connection: close", f"Content-Length: {len(data)}"]
    head = "".join(line + "\r\n" for line in lines + [f"{k}: {v}" for k, v in HEADERS.items()] + [""]).encode()
    step = len(data) // pieces + 1
    parts = [head] + [data[i:i + step] for i in range(0, len(data), step)]
    ours, theirs = socket.socketpair()

    def work():
      try:
        theirs.settimeout(5.0)
        got = b""
        while b"\r\n\r\n" not in got:
          part = theirs.recv(4096)
          if not part:
            return
          got += part
        for part in parts:
          theirs.sendall(part)
          time.sleep(gap_s)
      except OSError:      # the reader gave up and closed its end
        pass
      finally:
        theirs.close()

    thread = threading.Thread(target=work, daemon=True)
    thread.start()

    def connect():
      conn = http.client.HTTPConnection("localhost", timeout=5.0)
      conn.sock = ours
      return conn
    return connect, thread

  def test_an_answer_that_arrives_in_pieces_is_read_whole(self):
    data = body(an_answer())
    self.assertGreater(len(data), 10000)        # the size of the real thing
    connect, thread = self.serve(data, pieces=4, gap_s=0.02)
    r = C.fetch(LAT, LON, KEY, connect=connect)
    thread.join(5.0)
    self.assertEqual((r.kind, r.sent, r.error, r.cost, r.size, r.server_t), (C.ANSWER, True, "", 10, len(data), DATE))
    self.assertEqual(len(r.answer.periods), R.PERIODS_KEPT)
    self.assertFalse(thread.is_alive())

  def test_an_answer_that_drips_in_past_the_total_is_given_up_on_at_the_total(self):
    data = body(an_answer())
    connect, thread = self.serve(data, pieces=12, gap_s=0.25)     # 3 s to arrive, each gap well inside the read timeout
    with mock.patch.object(C, "TOTAL_S", 0.6), mock.patch.object(C, "MIN_LEFT_S", 0.0):
      start = time.monotonic()
      r = C.fetch(LAT, LON, KEY, connect=connect)
      took = time.monotonic() - start
    thread.join(5.0)
    self.assertEqual((r.kind, r.sent, r.error), (C.FAILED, True, C.E_SLOW))
    self.assertLess(r.size, len(data))
    self.assertGreaterEqual(took, 0.6)
    self.assertLess(took, 1.6)                  # the plain read would have come back after the whole 3 s
    self.assertFalse(thread.is_alive())


class TestSource(unittest.TestCase):
  def setUp(self):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "client.py")) as f:
      self.src = f.read()
    self.tree = ast.parse(self.src)

  def test_the_plain_connection_and_nothing_that_follows_redirects_or_reads_the_environment(self):
    self.assertIn("http.client.HTTPSConnection(HOST, PORT, timeout=CONNECT_TIMEOUT_S, context=ssl.create_default_context())", self.src)
    used = {n.id for n in ast.walk(self.tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(self.tree) if isinstance(n, ast.Attribute)}
    used |= {a.name for n in ast.walk(self.tree) if isinstance(n, ast.Import) for a in n.names}
    used |= {n.module for n in ast.walk(self.tree) if isinstance(n, ast.ImportFrom)}
    for word in ("requests", "urllib", "urlopen", "environ", "getenv", "ProxyHandler", "set_tunnel", "subprocess", "HTTPConnection"):
      self.assertFalse(any(word in name for name in used), word)
    self.assertEqual(self.src.count("http://"), 0)

  def test_the_network_modules_are_imported_only_when_a_connection_is_made(self):
    top = [a.name for n in self.tree.body if isinstance(n, ast.Import) for a in n.names]
    top += [n.module for n in self.tree.body if isinstance(n, ast.ImportFrom)]
    self.assertEqual(sorted(top), ["collections.abc", "dataclasses", "email.utils", "json", "math", "openpilot.sunnypilot.road_weather", "time"])

  def test_the_answer_is_read_as_it_arrives(self):
    self.assertIn("response.read1(CHUNK)", self.src)
    self.assertNotIn("response.read(", self.src)
    self.assertIn("deadline = start + TOTAL_S", self.src)

  def test_fetch_catches_exception_and_nothing_wider(self):
    for word in ("BaseException", "KeyboardInterrupt", "SystemExit", "except:"):
      self.assertNotIn(word, self.src)


if __name__ == "__main__":
  unittest.main()
