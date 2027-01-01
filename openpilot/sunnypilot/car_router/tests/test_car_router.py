"""HL-FEAT(car-router): no network, no real commands."""
import os
import socket
import subprocess
import sys
import tempfile
from unittest import mock

from openpilot.sunnypilot.car_router import car_routerd as D
from openpilot.sunnypilot.car_router import rules
from openpilot.sunnypilot.home_tunnel import home_tunneld as T
from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules
from openpilot.sunnypilot.home_tunnel.tests import test_daemon as tunnel_tests
from openpilot.sunnypilot.log_archive import log_archived

NAME = "🐿, My Car: 5"
CONF = f"# the car\nssid = {NAME}\ndash_cam = 10.9.8.7\nhome = 10.1.1.2:2222\n"
ROUTER = rules.Router(NAME, "10.9.8.7", ("10.1.1.2", 2222))
GATE = "10.9.8.1"
OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


class Net:
  """the device's ways out, NetworkManager and the home server, pretended"""
  def __init__(self):
    self.says = 1                                          # what the check ends with while not at home
    self.t, self.wifi, self.saved, self.sim, self.home = 100.0, NAME, 600, True, False
    self.now_metric, self.own, self.fail, self.calls, self.told = 600, None, set(), [], []

  def join(self, name):
    self.wifi, self.now_metric, self.own = name, self.saved, None

  def ways(self):
    out = [(1000, "default via 10.64.64.64 dev ppp0 metric 1000")] if self.sim else []
    if self.wifi:
      out.append((self.now_metric, f"default via {GATE} dev wlan0 proto dhcp src 10.9.8.10 metric {self.now_metric}"))
      if self.own:
        out.append((self.own[1], f"default via {self.own[0]} dev wlan0 metric {self.own[1]}"))
    return [line for _, line in sorted(out)]

  def first(self):
    ways = rules.ways_out("\n".join(self.ways()))
    return ways[0].dev if ways else None

  def __call__(self, argv):
    self.calls.append(argv)
    word = next((w for w in ("list", "--active", "modify", "reapply", "replace", "del", "show", "-c") if w in argv), "?")
    if word in self.fail:
      return 1, ""
    if word == "list" and "empty list" in self.fail:
      return 0, "no:Other\n"
    if word == "list":
      return 0, f"no:Other\nyes:{self.wifi.replace(':', chr(92) + ':')}\n" if self.wifi else "no:Other\n"
    if word == "--active":
      return 0, "aaaa-1:eth0\nbbbb-2:wlan0\n"
    if word == "modify":
      assert argv[3:5] == ["uuid", "bbbb-2"]
      self.saved = int(argv[-1])
    if word == "reapply":
      self.now_metric, self.own = self.saved, None         # as NetworkManager 1.46 does
    if word == "show":
      return 0, "\n".join(self.ways()) + "\n"
    if word == "replace":
      self.own = (argv[argv.index("via") + 1], int(argv[-1]))
    if word == "del":
      self.own = None
    if word == "-c":
      assert GATE in argv                                  # asked the router it is on
      return (0 if self.home and self.wifi == NAME else self.says), ""
    return 0, ""

  def did(self, word):
    return sum(word in c for c in self.calls)


def make(net, router=ROUTER, forced=lambda now: False):
  return D.CarRouterDaemon(net, net, lambda: router, lambda *a: net.told.append(a), lambda: net.t, forced=forced)


def run(net, daemon, seconds):
  end = net.t + seconds
  while net.t < end:
    daemon.tick()
    net.t += rules.TICK_S


def test_the_file():
  assert rules.parse(CONF) == ROUTER
  assert rules.parse("dash_cam = 10.9.8.7") is None and rules.parse("") is None
  assert rules.parse("ssid = a = b\nhome = 10.1.1.2") == rules.Router("a = b", None, ("10.1.1.2", 22))
  for bad in ("8.8.8.8", "home.example", "127.0.0.1", "10.1.1.2/x?custom=1", "10.1.1.2:99999", "10.1.1.2:x", ""):
    got = rules.parse(f"ssid=a\ndash_cam={bad}\nhome={bad}")
    assert got.dash_cam is None and got.home is None, bad
  assert rules.load("/nonexistent") is None


def test_without_the_file_nothing_is_touched():
  net = Net()
  run(net, make(net, None), 120)
  assert all("show" in c for c in net.calls) and len(net.calls) <= 2 and not net.told and net.first() == "wlan0"


def test_on_the_road_mobile_data_is_used_and_from_then_on_from_the_first_moment():
  net = Net()
  d = make(net)
  assert net.first() == "wlan0"                            # what goes wrong without this
  d.tick()
  assert net.first() == "ppp0" and net.saved == rules.AWAY_METRIC
  run(net, d, 600)
  assert net.first() == "ppp0" and net.did("modify") == 1 and net.did("replace") == 0 and not any(h for _, h, _ in net.told)
  assert net.did("-c") < 30                                # looks for home less and less often
  net.join(None)
  run(net, d, 20)
  net.join(NAME)
  assert net.first() == "ppp0"


def test_at_home_the_router_is_used_and_given_up_again_after_the_archive_had_time():
  net = Net()
  d = make(net)
  run(net, d, 60)
  net.home = True
  run(net, d, 40)
  assert net.first() == "wlan0" and net.told[-1][:2] == (NAME, True)
  net.home = False
  while net.told[-1][1]:
    assert net.first() == "wlan0"
    run(net, d, 5)
  said = net.t
  while net.first() == "wlan0":
    run(net, d, 5)
  assert rules.RELEASE_S - 5 <= net.t - said <= 20 and net.told[-1][:2] == (NAME, False)


def test_the_routers_own_away_counts_at_once():
  net = Net()
  net.home = True
  d = make(net)
  run(net, d, 30)
  net.home, net.says = False, rules.SAID_AWAY
  run(net, d, rules.CHECK_S + 5)
  assert net.told[-1][:2] == (NAME, False)


def test_a_folder_without_a_usable_file_is_an_error_not_no_router():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "car_router.conf")
    for text in (None, "", "home = 10.1.1.2\n"):
      if text is not None:
        with open(path, "w") as f:
          f.write(text)
      try:
        rules.usable(path)
        raise AssertionError(f"{text!r} was taken")
      except ValueError:
        pass
    with open(path, "w", encoding="utf-8") as f:
      f.write(CONF)
    assert rules.usable(path) == ROUTER
  assert rules.usable("/nonexistent/car_router.conf") is None      # nobody has such a router here


def test_while_an_upload_is_forced_the_router_is_the_way_out_and_it_is_still_not_home():
  """HL-FEAT(force-upload)"""
  net, on = Net(), [False]
  d = make(net, forced=lambda now: on[0])
  run(net, d, 60)
  assert net.first() == "ppp0"
  on[0] = True
  run(net, d, 5)
  assert net.first() == "wlan0" and not net.told[-1][1]
  run(net, d, 300)
  assert net.first() == "wlan0" and not any(h for _, h, _ in net.told)
  on[0] = False
  run(net, d, 15)
  assert net.first() == "ppp0" and net.own is None
  on[0] = True                                             # forced while leaving home: no moment on the other way
  net.home = True
  run(net, d, 40)
  net.home = False
  for _ in range(12):
    run(net, d, 5)
    assert net.first() == "wlan0"
  net.join("Other")                                        # on another Wi-Fi it is none of its business
  run(net, d, 30)
  assert net.own is None


def test_a_slow_look_does_not_drop_a_forced_way_out():
  """the archive writes its word every second; after a look of some seconds it is newer than the start of the tick"""
  net = Net()
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "f")

    def slow(argv):
      if "-c" in argv:
        net.t += 3.5
        rules.write_forced(net.t, path)
      return net(argv)

    d = D.CarRouterDaemon(slow, slow, lambda: ROUTER, lambda *a: net.told.append(a), lambda: net.t, forced=lambda now: rules.forced(now, path))
    for _ in range(60):
      rules.write_forced(net.t, path)
      d.tick()
      assert net.first() == "wlan0"
      net.t += rules.TICK_S


def test_forced_without_such_a_router_touches_nothing():
  net = Net()
  run(net, make(net, None, forced=lambda now: True), 60)
  assert net.did("replace") == net.did("modify") == 0


def test_one_missed_look_is_nothing():
  net = Net()
  net.home = True
  d = make(net)
  run(net, d, 10)
  net.fail = {"-c"}
  run(net, d, 10)
  net.fail = set()
  run(net, d, 60)
  assert net.first() == "wlan0" and all(h for _, h, _ in net.told)


def test_home_again_before_the_way_out_went_keeps_it():
  net = Net()
  net.home = True
  d = make(net)
  run(net, d, 10)
  d._gone("test")
  d._look(net.t, GATE)
  run(net, d, 60)
  assert d.home and net.first() == "wlan0"


def test_another_wifi_is_none_of_its_business():
  net = Net()
  net.home = True
  net.join("Other")
  run(net, make(net), 60)
  assert net.first() == "wlan0" and net.saved == 600 and net.did("-c") == net.did("replace") == net.did("modify") == 0
  assert net.told[-1][:2] == (None, False)


def test_what_an_earlier_run_left_is_taken_away():
  net = Net()
  net.saved = net.now_metric = rules.AWAY_METRIC
  net.own = (GATE, rules.HOME_METRIC)
  run(net, make(net), 15)
  assert net.own is None and net.first() == "ppp0"
  net.own = (GATE, rules.HOME_METRIC)                      # and with the file gone
  run(net, make(net, None), 15)
  assert net.own is None


def test_failing_commands_are_tried_again_and_never_count_as_home():
  net = Net()
  net.home, net.fail = True, {"modify", "replace"}
  d = make(net)
  run(net, d, 60)
  assert not net.told[-1][1] and 2 <= net.did("modify") <= 4
  net.fail = set()
  run(net, d, 60)
  assert net.told[-1][1] and net.saved == rules.AWAY_METRIC and net.first() == "wlan0"
  net.home, net.fail = False, {"del"}
  run(net, d, 60)
  assert net.own
  net.fail = set()
  run(net, d, 10)
  assert net.own is None


def test_a_failed_read_never_leaves_the_way_out_behind():
  """review 2026-12-29: `ip route show` failing once at the release looked like "nothing left\""""
  for conf in (ROUTER, None):                              # also at the start after a crash
    net = Net()
    net.saved = net.now_metric = rules.AWAY_METRIC
    net.own, net.fail = (GATE, rules.HOME_METRIC), {"show"}
    d = make(net, conf)
    run(net, d, 15)
    assert net.own
    net.fail = set()
    run(net, d, 15)
    assert net.own is None, conf
  net = Net()
  net.home = True
  d = make(net)
  run(net, d, 30)
  net.home = False
  while d.home:
    run(net, d, 5)
  net.fail = {"show"}
  run(net, d, 20)
  net.fail = set()
  run(net, d, 10)
  assert net.own is None and net.first() == "ppp0"
  net.own = (GATE, rules.HOME_METRIC)                      # however it came there
  run(net, d, 10)
  assert net.own is None


def test_one_failed_read_at_home_changes_nothing_two_do():
  for word in ("list", "show", "empty list"):
    net = Net()
    net.home = True
    d = make(net)
    run(net, d, 30)
    net.fail = {word}
    run(net, d, 5)
    assert net.told[-1][:2] == (NAME, True) and net.first() == "wlan0", word
    net.fail = set()
    run(net, d, 30)
    assert all(h for _, h, _ in net.told[-6:]), word
    net.fail = {word}
    run(net, d, 10)
    assert net.told[-1][1] is False, word


def test_the_entry_put_right_while_at_home_leaves_no_moment_on_mobile_data():
  net = Net()
  net.home, net.fail = True, {"modify"}
  d = make(net)
  run(net, d, 20)
  assert d.home and net.first() == "wlan0" and net.saved == 600
  net.fail = set()
  while net.saved == 600:
    run(net, d, 5)
    assert net.first() == "wlan0" and net.told[-1][1]


def test_no_server_named_means_never_home():
  net = Net()
  net.home = True
  run(net, make(net, rules.Router(NAME, "10.9.8.7", None)), 60)
  assert net.first() == "ppp0" and net.did("-c") == 0


def test_only_a_fresh_yes_is_a_yes():
  yes = {"ssid": NAME, "home": True, "t": 50.0}
  assert rules.home_names(yes, 60.0) == rules.home_names(yes, 49.9) == {NAME}
  for state, now in ((yes, 50.0 + rules.STATE_STALE_S + 1), (yes, 48.0), ({**yes, "home": 1}, 60.0), ({**yes, "ssid": None}, 60.0),
                     ({**yes, "t": True}, 1.0), ({**yes, "t": "x"}, 60.0), (None, 60.0), ([], 60.0), ({}, 60.0)):
    assert rules.home_names(state, now) == frozenset(), state


def test_the_state_file():
  with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "s.json")
    assert rules.read(path) is None
    rules.write(NAME, True, 5.0, path)
    assert rules.home_names(rules.read(path), 6.0) == {NAME}


NOW = "Fri, 01 Jan 2027 20:00:30 GMT"


def page(word="home\n", at="Fri, 01 Jan 2027 20:00:28 GMT", status="200 OK"):
  return f"HTTP/1.0 {status}\r\nDate: {NOW}\r\nLast-Modified: {at}\r\nContent-Type: text/plain\r\n\r\n{word}".encode()


class Greeter:
  """stands in for the sockets of the root check: the router's page on one, the server at home on the other"""
  def __init__(self, said, words):
    self.said, self.words, self.to, self.sent = said, words, [], b""

  def __call__(self):
    outer = self

    class One:
      def __init__(self):
        self.options, self.left = [], b""

      def settimeout(self, s):
        assert 0 < s <= 5

      def setsockopt(self, level, name, value):
        self.options.append((level, name, value))

      def connect(self, to):
        assert self.options == [(socket.SOL_SOCKET, 25, b"wlan0\0"), (socket.SOL_SOCKET, 36, tunnel_rules.MARK)], "connected before it was tied to the Wi-Fi"
        outer.to.append(to)
        self.left = outer.said if to == (GATE, rules.PLACE_PORT) else outer.words
        if self.left is None:
          raise ConnectionRefusedError

      def sendall(self, data):
        assert outer.to[-1] == (GATE, rules.PLACE_PORT)
        outer.sent += data

      def recv(self, n):
        out, self.left = self.left[:min(n, 50)], self.left[min(n, 50):]     # in pieces, as a network does
        return out

    return One()


def look(said, words=b"SSH-2.0-x", text=CONF):
  g = Greeter(said, words)
  with tempfile.TemporaryDirectory() as folder:
    conf = os.path.join(folder, "c.conf")
    with open(conf, "w", encoding="utf-8") as f:
      f.write(text)
    argv = rules.check_command(GATE, conf)
    with mock.patch.object(socket, "socket", g), mock.patch.object(sys, "argv", ["-c", *argv[argv.index("-c") + 2:]]):
      try:
        exec(argv[argv.index("-c") + 1], {})
      except SystemExit as e:
        return e.code, g
      except Exception:
        return "failed", g
  return "no answer", g


def test_at_home_only_when_the_router_says_so_and_the_server_answers():
  code, g = look(page())
  assert code == 0 and g.to == [(GATE, rules.PLACE_PORT), ("10.1.1.2", 2222)]
  assert g.sent == f"GET {rules.PLACE_PATH} HTTP/1.0\r\nHost: {GATE}\r\n\r\n".encode()
  for words in (b"HTTP/1.1", b"", None):
    assert look(page(), words)[0] in (1, "failed"), words


def test_the_server_answering_through_the_routers_tunnel_is_not_home():
  """the trap of 2027-01-01. The server is not even asked then"""
  assert look(page("away\n"))[0] == rules.SAID_AWAY and look(page("away\n", at="Fri, 01 Jan 2027 19:59:00 GMT"))[0] == 1
  for said in (page("away\n"), page(""), page("homeless\n"), page(at="Fri, 01 Jan 2027 19:59:00 GMT"), page(status="404 No"), page(status="307 Redirect"),
               b"HTTP/1.0 200 OK\r\n\r\nhome\n", b"", b"\xff\xfe", None):
    code, g = look(said)
    assert code in (1, rules.SAID_AWAY, "failed") and g.to == [(GATE, rules.PLACE_PORT)], said


def test_the_check_names_nothing_at_home_and_only_private_servers():
  assert not any("10.1.1.2" in word for word in rules.check_command(GATE))     # root command lines are logged
  code, g = look(page(), text="ssid=a\nhome=8.8.8.8:22\n")
  assert code == "failed" and len(g.to) == 1


def test_the_check_runs_in_a_python_of_its_own():
  """as on the device (-I -S): what it imports is there, and nobody to ask is a failure, not a crash of the caller"""
  argv = rules.check_command("127.0.0.1", "/nonexistent")
  assert argv[1:4] == ["-I", "-S", "-c"]
  compile(argv[4], "check", "exec")
  p = subprocess.run([*argv[:4], argv[4].split("def tied", 1)[0] + "print('ok')"], capture_output=True, text=True)
  assert p.stdout == "ok\n", p.stderr


def test_uploads_at_home_go_past_the_tunnel_and_on_the_road_the_tunnel_is_back():
  """the owner's case (2026-12-29): on the router at home the tunnel came up and the upload broke"""
  net = Net()
  car = make(net)
  files = tunnel_tests.FakeFiles({T.CONF_NAME: tunnel_tests.PEER, T.TRUSTED_NAME: "Home Net\n"})
  system = tunnel_tests.FakeSystem(files)
  tunnel = T.HomeTunnelDaemon(tunnel_tests.FakeParams({T.ENABLED_KEY: True}), system.root, files, mono_clock=lambda: net.t, plain=system.plain,
                              car_home=lambda now: rules.home_names(dict(zip(("ssid", "home", "t"), net.told[-1], strict=True)), now))
  direct_on_sim = []

  def both(seconds):
    state = None
    for _ in range(int(seconds / 5)):
      car.tick()
      system.wifi = net.wifi
      system.route = tunnel_tests.WIFI_ROUTE if net.first() == "wlan0" else tunnel_tests.MOBILE_ROUTE
      net.t += 1
      if net.first() == "ppp0" and tunnel.last_state is not None and not tunnel.guard_up:
        direct_on_sim.append(net.t)
      state = tunnel.tick()
      net.t += 4
    return state

  assert both(60) in log_archived.TUNNEL_WANTED            # on the road
  net.home = True
  state = both(60)
  assert state == tunnel_rules.LOCAL and state not in log_archived.TUNNEL_WANTED and system.clean() and net.first() == "wlan0"
  net.home = False                                         # driving off, still on the router's Wi-Fi
  assert both(60) in log_archived.TUNNEL_WANTED and net.first() == "ppp0"
  assert not direct_on_sim                                 # no moment on mobile data without the tunnel


def test_wiring():
  def text(*path):
    with open(os.path.join(OP, *path)) as f:
      return f.read()
  line = 'PythonProcess("car_routerd", "openpilot.sunnypilot.car_router.car_routerd", always_run, enabled=not PC)'
  assert text("system", "manager", "process_config.py").count(line) == 1
  assert text("selfdrive", "selfdrived", "selfdrived.py").count("self.ignored_processes.add('car_routerd')") == 1
  assert "car_routerd" in tunnel_rules.RESPAWN_PARKED
  assert rules.HOME_METRIC < 600 < rules.MOBILE_METRIC < rules.AWAY_METRIC
