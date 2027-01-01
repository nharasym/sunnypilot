"""HL-FEAT(cell-check): what is asked when, and what goes into the message. No network, no clock."""
import itertools
import json
import math
import unittest

from openpilot.cereal import custom
from openpilot.sunnypilot.cell_check import cell_checkd as D

MODEM = "192.0.2.1"
GOOD = {"line": {"ms": 50.0}, "hop": {"hop": MODEM}, "upload": {"bytes": 1_000_000, "s": 0.8},
        "signal": {"tech": "LTE", "operator": "T", "lte": [66, 12], "nr": [], "rsrp": -100, "cell": 77, "login": False}}


class World:
  def __init__(self, modem=MODEM, password=True, **says):
    self.says, self.asked, self.back, self.now = {**GOOD, **says}, [], [], 0.0
    self.c = D.CellCheck(self.ask, self.answers, modem, password)

  def ask(self, word):
    self.asked.append((self.now, word))
    self.back.append({"word": word, **self.says[word]})
    return True

  def answers(self):
    out, self.back = self.back, []
    return out

  def run(self, seconds, place=D.AWAY):
    for _ in range(int(seconds / D.TICK_S)):
      self.c.tick(self.now, place)
      self.now += D.TICK_S

  def times(self, word):
    return [t for t, w in self.asked if w == word]


class TestWhatIsAsked(unittest.TestCase):
  def test_an_hour_on_the_road(self):
    w = World()
    w.run(3600)
    self.assertAlmostEqual(len(w.times("line")), 3600 / 5.5, delta=70)
    self.assertAlmostEqual(len(w.times("hop")), 120, delta=5)
    self.assertLessEqual(len(w.times("upload")), 12)                # 12 MB an hour
    self.assertGreaterEqual(len(w.times("upload")), 11)
    self.assertGreaterEqual(w.times("upload")[0], D.UPLOAD_FIRST)
    s = w.c.seen
    self.assertEqual((s.place, s.way, s.online, s.misses, round(s.up_mbps, 3)), (D.AWAY, D.MODEM, True, 0, 10.0))

  def test_at_home_only_the_signal(self):
    w = World()
    w.run(600, D.HOME)
    self.assertEqual({x for _, x in w.asked}, {"signal"})

  def test_not_on_the_router_nothing(self):
    w = World()
    w.run(600, D.NO_ROUTER)
    self.assertEqual(w.asked, [])

  def test_never_uploads_over_a_houses_wifi_or_without_the_modems_address(self):
    for w in (World(hop={"hop": "198.51.100.1"}), World(modem=None), World(hop={"error": "TimeoutExpired"}), World(line={"error": "TimeoutError"})):
      w.run(1200)
      self.assertEqual(w.times("upload"), [])

  def test_without_a_password_no_signal_is_asked_for(self):
    w = World(password=False)
    w.run(60)
    self.assertEqual(w.times("signal"), [])
    self.assertTrue(w.c.seen.online)

  def test_twelve_an_hour_however_often_the_router_comes_and_goes(self):
    w = World()
    for _ in range(60):
      w.run(5, D.NO_ROUTER)
      w.run(55)
    self.assertLessEqual(len(w.times("upload")), 12)
    self.assertGreaterEqual(len(w.times("upload")), 10)

  def test_one_thing_at_a_time(self):
    w = World()
    w.c.answers = list                                              # no answer ever comes
    w.run(20)
    self.assertEqual(len(w.asked), 1)
    self.assertFalse(w.c.stuck(w.now))
    self.assertTrue(w.c.stuck(D.ANSWER_S + 1))

  def test_a_refused_password_is_tried_three_times(self):
    w = World(signal={"error": "Refused"})
    w.run(3600)
    self.assertEqual(len(w.times("signal")), D.SIGNAL_TRIES)
    self.assertGreaterEqual(w.times("signal")[1] - w.times("signal")[0], D.LOGIN_AGAIN_S)

  def test_the_owner_gets_his_turn_on_the_modems_page(self):
    w = World(signal={**GOOD["signal"], "login": True})
    w.run(1200)
    gaps = [b - a for a, b in itertools.pairwise(w.times("signal"))]
    self.assertTrue(all(g >= D.LOGIN_AGAIN_S for g in gaps[1:]))
    self.assertLess(gaps[0], 15)                                    # the first login is our own


class TestWhatIsKept(unittest.TestCase):
  def test_a_dead_zone(self):
    w = World()
    w.run(60)
    w.says.update(line={"error": "TimeoutError"}, upload={"error": "TimeoutError"})
    w.run(60)
    s = w.c.seen
    self.assertEqual((s.online, s.way), (False, D.MODEM))           # the modem itself still says it is there
    self.assertTrue(math.isnan(s.delay_ms))
    self.assertGreater(s.misses, 5)

  def test_an_upload_that_did_not_get_through_is_a_result(self):
    w = World(upload={"error": "TimeoutError"})
    w.run(60)
    self.assertEqual((w.c.seen.uploads, w.c.seen.up_mbps), (1, 0.0))

  def test_an_error_that_is_not_the_lines_is_not_called_no_service(self):
    for error, zero in (("status 429", False), ("SSLCertVerificationError", False), ("PermissionError", False), ("TimeoutError", True), ("OSError", True)):
      w = World(upload={"error": error})
      w.run(60)
      s = w.c.seen
      self.assertEqual((s.uploads, s.up_error, s.up_mbps == 0.0, math.isnan(s.up_mbps)), (1, error, zero, not zero))

  def test_the_way_out_changed_just_before_an_upload(self):
    w = World(upload={"error": D.probe.NOT_MODEM}, hop={"hop": MODEM})
    w.run(40)
    self.assertEqual(w.c.seen.uploads, 0)
    first = w.times("upload")[0]
    self.assertLess(min(t for t in w.times("hop") if t > first) - first, 2)
    self.assertEqual(len(w.times("upload")), 1)

  def test_what_is_old_goes(self):
    w = World()
    w.run(40)
    w.says.update(hop={"error": "x"}, signal={"error": "x"})
    w.run(120)
    self.assertEqual((w.c.seen.way, w.c.seen.signal), (D.UNKNOWN, {}))

  def test_coming_home_ends_it_and_a_late_answer_changes_nothing(self):
    w = World()
    w.run(60)
    w.c.waiting = "line"
    w.back = [{"word": "line", "error": "TimeoutError"}]
    misses = w.c.seen.misses
    w.c.tick(w.now, D.HOME)
    s = w.c.seen
    self.assertEqual((s.place, s.way, s.online, s.misses), (D.HOME, D.UNKNOWN, False, misses))

  def test_place(self):
    for state, want in ((None, D.NO_ROUTER), ({"ssid": None, "home": False, "t": 100.0}, D.NO_ROUTER), ({"ssid": "x", "home": False, "t": 100.0}, D.AWAY),
                        ({"ssid": "x", "home": True, "t": 100.5}, D.HOME), ({"ssid": "x", "home": True, "t": 70.0}, D.NO_ROUTER),
                        ({"ssid": "x", "home": True, "t": "1"}, D.NO_ROUTER), ({"ssid": "x", "home": True, "t": True}, D.NO_ROUTER)):
      self.assertEqual(D.place_of(state, 100.0), want, state)

  def test_the_message(self):
    w = World()
    w.run(60)
    m = custom.CellCheckSP.new_message()
    D.fill(m, w.c.seen)
    self.assertEqual((str(m.place), str(m.way), m.online, m.uploads), ("away", "modem", True, 1))
    self.assertEqual((m.signalKnown, m.tech, list(m.lteBands), list(m.nrBands), m.rsrp, m.cell), (True, "LTE", [66, 12], [], -100.0, 77))
    self.assertTrue(math.isnan(m.nrRsrp) and math.isnan(m.temp))
    D.fill(m, D.Seen(signal={"lte": [66, -1, 10 ** 6], "cell": -5, "tech": None}))      # nothing it says can stop the program
    self.assertEqual((list(m.lteBands), m.cell, m.tech), ([66], 0, ""))
    self.assertEqual(dict(custom.CellCheckSP.Place.schema.enumerants), {"noRouter": D.NO_ROUTER, "home": D.HOME, "away": D.AWAY})
    self.assertEqual(dict(custom.CellCheckSP.Way.schema.enumerants), {"unknown": D.UNKNOWN, "modem": D.MODEM, "other": D.OTHER})


class FakeChild:
  def __init__(self, dead=False, dumb=False, dies_of=None):
    self.dead, self.dumb, self.dies_of, self.closed, self.back, self.asked = dead, dumb, dies_of, False, [], []

  def ask(self, word):
    self.asked.append(word)
    if word == self.dies_of:
      self.dead = True
    elif not self.dumb:
      self.back.append({"word": word, **GOOD[word]})
    return True

  def answers(self):
    out, self.back = self.back, []
    return out

  def ended(self):
    return self.dead

  def close(self):
    self.closed = True


class TestRunner(unittest.TestCase):
  def _run(self, seconds, place=None, **kind):
    born, sent, now = [], [], 0.0

    def start():
      born.append(FakeChild(**kind))
      return born[-1]

    r = D.Runner(start, lambda s: sent.append(now), lambda: {"ssid": "x", "home": False, "t": now} if place is None else place, MODEM, True)
    while now < seconds:
      r.tick(now)
      now += D.TICK_S
    return r, born, sent

  def test_it_sends_at_least_every_five_seconds_also_without_the_router(self):
    for place in (None, {}):
      _, born, sent = self._run(120, place)
      self.assertLessEqual(max(b - a for a, b in itertools.pairwise(sent)), D.SEND_S)
      self.assertEqual(len(born), 1 if place is None else 0)

  def test_a_child_that_ends_or_hangs_is_replaced_a_few_times_only(self):
    for kind in ({"dead": True}, {"dumb": True}):
      r, born, _ = self._run(3600, **kind)
      self.assertEqual(len(born), D.STARTS)
      self.assertTrue(all(c.closed for c in born))
      self.assertIsNone(r.child)

  def test_an_upload_that_ends_the_child_does_not_end_the_check(self):
    r, born, _ = self._run(3600, dies_of="upload")
    self.assertGreaterEqual(len(born), 10)                          # one each 5 minutes, and a new one each time
    self.assertLessEqual(sum(c.asked.count("upload") for c in born), 12)
    self.assertGreater(len(born[-1].asked), 10)
    self.assertEqual((r.check.seen.up_error, r.check.seen.up_mbps), (D.ENDED, 0.0))

  def test_without_a_child_nothing_old_is_said(self):
    r, born, _ = self._run(60)
    s = r.check.seen
    self.assertEqual((s.watching, s.online, s.way, bool(s.signal)), (True, True, D.MODEM, True))
    born[0].dead, r.state = True, lambda: {"ssid": "x", "home": False, "t": 60.0}
    r.tick(60.0)
    self.assertEqual((s.watching, s.online, s.way, s.signal), (False, False, D.UNKNOWN, {}))
    self.assertTrue(math.isnan(s.delay_ms))

  def test_the_owners_file(self):
    import os
    import tempfile
    with tempfile.TemporaryDirectory() as d:
      path, said = os.path.join(d, "conf"), []
      for text, want, lines in (("modem = 192.168.9.9\npassword = x", ("192.168.9.9", True), 0), ("modem = 8.8.8.8", (None, False), 1), ("", (None, False), 1)):
        said.clear()
        with open(path, "w") as f:
          f.write(text)
        self.assertEqual((D.owner(path, said.append), len(said)), (want, lines))
      said.clear()
      self.assertEqual((D.owner(d, said.append), len(said)), ((None, False), 1))             # there, and not readable
      self.assertNotIn(d, said[0])

  def test_a_real_child(self):
    """started, asked, and gone when its input is closed"""
    import sys
    code = "import sys, json\nfor r in sys.stdin: print('no json'); print(json.dumps({'word': r.strip()}), flush=True)"
    c = D.Child([sys.executable, "-I", "-S", "-c", code])
    self.assertTrue(c.ask("line"))
    self.assertEqual(c.got.get(timeout=10), {"word": "line"})
    c.close()
    self.assertEqual(c.p.wait(timeout=10), 0)
    self.assertFalse(c.ask("line"))

  def test_the_command(self):
    argv = D.child_command("/x/conf")
    self.assertEqual((argv[:2], argv[3:5], argv[6:]), (["sudo", "-n"], ["-I", "-S"], ["wlan0", "51820", "/x/conf"]))
    self.assertTrue(argv[5].endswith("/cell_check/probe.py"))
    self.assertEqual(D.owner("/no/such/file"), (None, False))
    self.assertNotIn("password", json.dumps(argv))


if __name__ == "__main__":
  unittest.main()
