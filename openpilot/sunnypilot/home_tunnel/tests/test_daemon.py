"""HL-FEAT(home-tunnel): the manager loop against a small model of the device's network state. Plain unittest; no network,
no real params, no real commands."""
import json
import re
import unittest

from openpilot.sunnypilot.home_tunnel import home_tunneld as D
from openpilot.sunnypilot.home_tunnel import rules
from openpilot.sunnypilot.home_tunnel.tests.test_rules import PEER

SECRET = "c2VjcmV0LXNlY3JldC1zZWNyZXQtc2VjcmV0LXNlY3JldA=="
HOME_ADDRESS = "192.0.2.10"
PEER_KEY = "cHVibGljLWtleS1mb3ItdGVzdHMtb25seS0wMDAwMDA="
START = ["setsid", "-w", "env", "LOG_LEVEL=silent", "/x/wireguard-go", rules.IFACE]
WIFI_ROUTE = f"{rules.PROBE_ADDR} via 10.1.1.1 dev wlan0 src 10.1.1.9 mark 0xca6c"
MOBILE_ROUTE = f"{rules.PROBE_ADDR} via 10.64.64.64 dev ppp0 src 10.0.0.9 mark 0xca6c"


class FakeParams:
  def __init__(self, values):
    self.values = dict(values)
    self.blocking = {}   # key -> was the last write a blocking one

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.values[key] = bool(value)
    self.blocking[key] = block

  def put(self, key, value, block=False):
    self.values[key] = value
    self.blocking[key] = block


class FakeFiles:
  dir = "/x"

  def __init__(self, files, installed=True):
    self.files, self.is_installed = dict(files), installed
    self.reads = []
    self.version = 1
    self.broken = False

  def path(self, name):
    return f"/x/{name}"

  def installed(self):
    return self.is_installed

  def stamp(self, name):
    return (self.version, len(self.files.get(name, "")))

  def read(self, name):
    self.reads.append(name)
    if self.broken:
      raise RuntimeError("unreadable")
    return self.files.get(name)

  def write(self, name, text):
    self.files[name] = text


class FakeSystem:
  """The device's rules, routes, firewall and interface, changed by the commands and printed the way the device prints
  them. `fail` makes matching commands fail without effect."""

  def __init__(self, files):
    self.files = files
    self.calls, self.root_calls = [], []
    self.wifi = None
    self.wifi_listing_works = True
    self.iface, self.peer = False, False
    self.handshake = 0
    self.route = MOBILE_ROUTE
    self.synced = False
    self.internet = True
    self.read_works = True                 # the root read of the peer file
    self.rules = {"-4": [], "-6": []}      # (pref, text after the colon)
    self.table = {"-4": [], "-6": []}
    self.fw = []                           # [tool, chain, *match]
    self.chains = set()
    self.fail = lambda argv: False

  # -- the two runners ------------------------------------------------------------------------------------------------
  def root(self, argv):
    self.root_calls.append(list(argv))
    return self(argv)

  def plain(self, argv):
    return self(argv)

  # -- helpers for the tests ------------------------------------------------------------------------------------------
  def ran(self, argv):
    return list(argv) in self.calls

  def index(self, argv):
    return self.calls.index(list(argv))

  def count(self, argv):
    return self.calls.count(list(argv))

  def guard_complete(self):
    reads = [self(c)[1] for c in rules.guard_check_commands()]
    del self.calls[-4:]
    return not rules.guard_missing(*reads) and all(r in self.fw for r in rules._firewall_rules())

  def clean(self):
    return not any(self.rules.values()) and not any(self.table.values()) and not self.fw and not self.chains and not self.iface

  # -- the model ------------------------------------------------------------------------------------------------------
  def _show_rules(self, fam):
    lines = ["0:\tfrom all lookup local"] + [f"{p}:\t{t}" for p, t in sorted(self.rules[fam])] + ["32766:\tfrom all lookup main"]
    return "\n".join(lines) + "\n"

  def _ip(self, argv):
    fam = argv[1]
    if argv[2] == "rule" and argv[3] == "show":
      return 0, self._show_rules(fam)
    if argv[2] == "rule" and argv[3] == "add":
      pref, rest = int(argv[5]), argv[6:]
      if rest[0] == "lookup":
        text = "from all lookup main suppress_prefixlength 0"
      elif rest[-1] == "unreachable":
        text = f"not from all fwmark {int(rest[2]):#x} unreachable"
      else:
        text = f"not from all fwmark {int(rest[2]):#x} lookup {rest[4]}"
      self.rules[fam].append((pref, text))
      return 0, ""
    if argv[2] == "rule" and argv[3] == "del":
      for entry in self.rules[fam]:
        if entry[0] == int(argv[5]):
          self.rules[fam].remove(entry)   # one per command, as on the device
          return 0, ""
      return 2, ""
    if argv[2] == "route" and argv[3] == "show":
      return 0, "".join(line + "\n" for line in self.table[fam])
    if argv[2] == "route" and argv[3] == "flush":
      self.table[fam] = []
      return 0, ""
    if argv[2] == "route" and argv[3] == "add":
      if not self.iface:
        return 2, ""
      self.table[fam].append(f"default dev {rules.IFACE} scope link ")
      return 0, ""
    if argv[2] == "route" and argv[3] == "get":
      return (0, self.route) if self.route else (2, "")
    if argv[2] == "addr":
      return (0, "") if self.iface else (1, "")
    raise AssertionError(argv)

  def _firewall(self, argv):
    tool, op, chain, match = argv[0], argv[2], argv[3], argv[4:]
    if op == "-N":
      self.chains.add((tool, chain))
    elif op == "-A":
      self.fw.append([tool, chain, *match])
    elif op == "-I":
      self.fw.insert(0, [tool, chain, *match])
    elif op == "-D":
      if [tool, chain, *match] not in self.fw:
        return 1, ""
      self.fw.remove([tool, chain, *match])
    elif op == "-F":
      self.fw = [r for r in self.fw if not (r[0] == tool and r[1] == chain)]
    elif op == "-X":
      if any(r[0] == tool and (r[1] == chain or r[-2:] == ["-j", chain]) for r in self.fw):
        return 1, ""   # not empty, or a rule still leads to it
      self.chains.discard((tool, chain))
    return 0, ""

  def __call__(self, argv):
    argv = list(argv)
    self.calls.append(argv)
    if self.fail(argv):
      return 1, ""
    if argv == rules.wifi_name_command():
      return (0, "" if self.wifi is None else f"yes:{self.wifi}\n") if self.wifi_listing_works else (1, "")
    if argv[0] == "grep":   # what the real `grep -viE` would print of the peer file
      if not self.read_works:
        return D.RUN_FAILED, ""
      text = self.files.files.get(D.CONF_NAME, PEER)
      return 0, "".join(line + "\n" for line in text.splitlines() if not re.match(r"\s*(PrivateKey|PresharedKey)", line, re.I))
    if argv == rules.interface_link_command():
      return (0 if self.iface else 1), ""
    if argv == START:
      self.iface = True
      return 0, ""
    if argv == rules.configure_command("/x", "/x/tunnel.conf"):
      self.peer = self.iface
      return (0 if self.iface else 1), ""
    if argv[:3] == ["ip", "link", "del"]:
      self.iface, self.peer = False, False
      self.table = {fam: [line for line in lines if rules.IFACE not in line] for fam, lines in self.table.items()}
      return 0, ""
    if argv[:3] == ["ip", "link", "set"]:
      return (0 if self.iface else 1), ""
    if argv[0] == "ip":
      return self._ip(argv)
    if argv[0] in ("iptables", "ip6tables"):
      return self._firewall(argv)
    if argv == rules.firewall_check_command():
      return (0 if all(r in self.fw for r in rules._firewall_rules()) else 1), ""
    if argv == rules.firewall_any_command():
      return (0 if self.fw or self.chains else 1), ""
    if argv == rules.ssh_gone_command():
      return (1, "") if ("iptables", rules.SSH_CHAIN) in self.chains else (0, "gone\n")
    if argv[0] == "sh" and rules.SSH_CHAIN in argv[2]:
      chain = [f"-N {rules.SSH_CHAIN}"] + [" ".join(["-A", *r[1:]]) for r in self.fw if r[1] == rules.SSH_CHAIN]
      return (0 if ["iptables", *rules._SSH_JUMP] in self.fw and argv[4] == "\n".join(chain) else 1), ""
    if argv == rules.handshake_command("/x"):
      return (0, f"{PEER_KEY}\t{self.handshake}\n" if self.peer else "") if self.iface else (1, "")
    if argv == rules.probe_command():
      return (0 if self.internet else 1), ""
    if argv == rules.clock_sync_command():
      return 0, "yes\n" if self.synced else "no\n"
    if argv[0] in ("resolvectl", "pkill", "rm", "date"):
      return 0, ""
    raise AssertionError(argv)


class Base(unittest.TestCase):
  def setUp(self):
    self.wall, self.mono = 100000.0, 500.0
    self.params = FakeParams({D.ENABLED_KEY: True})
    self.files = FakeFiles({D.TRUSTED_NAME: "Home Net\n"})
    self.sys = FakeSystem(self.files)
    self.logs = []
    self.d = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, wall_clock=lambda: self.wall,
                                mono_clock=lambda: self.mono, log=self.logs.append, plain=self.sys.plain)

  def published(self):
    return self.params.values[D.STATE_KEY]

  def state(self):
    return self.published()["state"]

  def run_for(self, seconds, step=5):
    for _ in range(int(seconds / step)):
      self.mono += step
      self.wall += step
      self.d.tick()

  def connect(self):
    self.sys.handshake = int(self.wall) - 5


class TestDecisions(Base):
  def test_state_param_is_an_object_not_text(self):
    self.d.tick()
    self.mono, self.wall = self.mono + 5, self.wall + 5
    self.sys.handshake = int(self.wall) - 3
    self.d.tick()
    self.assertEqual(self.published(), {"state": rules.CONNECTED, "handshake_age_s": 3, "internet": None, "t": 505.0})

  def test_the_state_stamp_is_never_ahead_of_the_clock_it_was_taken_from(self):
    for mono in (500.04, 500.05, 500.06, 500.099, 731.951):
      self.setUp()
      self.mono = mono
      self.d.tick()
      self.assertLessEqual(self.published()["t"], mono)
      self.assertGreater(self.published()["t"], mono - 0.1001)

  def test_switch_off_runs_nothing_at_all(self):
    self.params.values[D.ENABLED_KEY] = False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertEqual(self.sys.calls, [])
    self.assertEqual(self.files.reads, [])
    self.assertEqual(self.state(), rules.OFF)

  def test_files_missing_runs_nothing_at_all(self):
    self.files.is_installed = False
    self.assertEqual(self.d.tick(), rules.NOT_SET_UP)
    self.assertEqual(self.sys.calls, [])

  def test_a_peer_file_that_does_not_parse_means_not_set_up_and_no_guard(self):
    self.files.files[D.CONF_NAME] = "[Interface]\nAddress = 10.9.0.2/32\n"
    self.assertEqual(self.d.tick(), rules.NOT_SET_UP)
    self.assertTrue(self.sys.clean())
    self.run_for(60)
    self.assertEqual(sum(1 for c in self.sys.calls if c[0] == "grep"), 1)   # a bad file is not re-read until it changes

  def test_guard_goes_in_before_the_interface(self):
    self.assertEqual(self.d.tick(), rules.TRYING)
    self.assertLess(self.sys.index(rules.guard_commands()[-1]), self.sys.index(START))
    self.assertLess(self.sys.index(rules.firewall_commands()[-1]), self.sys.index(START))
    self.assertTrue(self.sys.guard_complete())

  def test_connected_when_the_handshake_is_fresh(self):
    self.connect()
    self.d.tick()
    self.assertEqual(self.d.tick(), rules.CONNECTED)

  def test_trusted_wifi_that_carries_the_traffic_takes_everything_down(self):
    self.d.tick()
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.assertEqual(self.d.tick(), rules.LOCAL)
    self.assertTrue(self.sys.clean())
    self.assertFalse(self.d.guard_up)

  def test_trusted_wifi_without_a_route_yet_keeps_the_tunnel(self):
    self.d.tick()
    self.sys.wifi, self.sys.route = "Home Net", MOBILE_ROUTE
    self.assertEqual(self.d.tick(), rules.TRYING)
    self.assertTrue(self.sys.guard_complete())
    self.sys.route = ""   # no route at all: still not "on trusted Wi-Fi"
    self.assertEqual(self.d.tick(), rules.TRYING)

  def test_other_wifi_keeps_the_tunnel(self):
    self.sys.wifi, self.sys.route = "Cafe", WIFI_ROUTE
    self.assertEqual(self.d.tick(), rules.TRYING)
    self.assertTrue(self.sys.guard_complete())

  def test_wifi_name_unknown_means_tunnel_wanted(self):
    self.sys.wifi_listing_works = False
    self.assertEqual(self.d.tick(), rules.TRYING)
    self.assertTrue(self.sys.guard_complete())

  def test_switch_off_while_up_takes_it_down(self):
    self.d.tick()
    self.params.values[D.ENABLED_KEY] = False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())

  def test_switch_off_works_even_when_the_files_cannot_be_read(self):
    self.d.tick()
    self.files.broken = True
    self.params.values[D.ENABLED_KEY] = False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())

  def test_a_read_of_the_peer_file_that_does_not_work_is_tried_again(self):
    # one failed read must not be remembered as "no usable file"
    self.sys.read_works = False
    self.assertEqual(self.d.tick(), rules.NOT_SET_UP)
    self.assertTrue(self.sys.clean())
    self.sys.read_works = True
    self.assertEqual(self.d.tick(), rules.TRYING)
    self.assertTrue(self.sys.guard_complete())

  def test_a_failed_read_after_a_restart_does_not_take_the_guard_down(self):
    self.d.tick()
    fresh = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, wall_clock=lambda: self.wall,
                               mono_clock=lambda: self.mono, plain=self.sys.plain)
    fresh.start()
    self.sys.read_works = False
    self.sys.calls.clear()
    fresh.tick()
    for argv in rules.guard_down_commands() + rules.firewall_down_commands():
      self.assertFalse(self.sys.ran(argv), argv)
    self.assertTrue(self.sys.guard_complete())
    self.sys.read_works = True
    self.assertEqual(fresh.tick(), rules.TRYING)

  def test_a_failed_read_of_a_replaced_file_keeps_the_one_in_use(self):
    self.connect()
    self.d.tick()
    self.d.tick()
    self.files.version = 2
    self.files.files[D.CONF_NAME] = PEER.replace("10.9.0.2/32", "10.9.0.7/32")
    self.sys.read_works = False
    self.sys.calls.clear()
    self.assertEqual(self.d.tick(), rules.CONNECTED)
    self.assertFalse(self.sys.ran(["ip", "link", "del", rules.IFACE]))
    self.sys.read_works = True
    self.d.tick()
    self.assertTrue(self.sys.ran(["ip", "-4", "addr", "add", "10.9.0.7/32", "dev", rules.IFACE]))

  def test_a_replaced_peer_file_is_loaded_and_the_interface_rebuilt(self):
    self.d.tick()
    self.files.version = 2
    self.files.files[D.CONF_NAME] = PEER.replace("10.9.0.2/32", "10.9.0.7/32")
    self.sys.calls.clear()
    self.d.tick()
    self.assertTrue(self.sys.ran(["ip", "-4", "addr", "add", "10.9.0.7/32", "dev", rules.IFACE]))
    self.assertTrue(self.sys.guard_complete())


class TestGuard(Base):
  def test_tunnel_or_nothing_guard_stays_when_the_interface_dies(self):
    self.d.tick()
    self.sys(["ip", "link", "del", rules.IFACE])
    self.sys.calls.clear()
    self.d.tick()
    self.assertTrue(self.sys.ran(START))
    for argv in rules.guard_down_commands() + rules.firewall_down_commands():
      self.assertFalse(self.sys.ran(argv), argv)

  def test_no_handshake_never_removes_the_guard(self):
    self.run_for(600)
    self.assertEqual(self.state(), rules.TRYING)
    for argv in rules.guard_down_commands():
      self.assertFalse(self.sys.ran(argv), argv)
    self.assertTrue(self.sys.guard_complete())

  def test_a_rule_that_did_not_go_in_is_never_called_connected(self):
    refuse = rules.guard_commands()[1]
    self.sys.fail = lambda argv: argv == refuse
    self.connect()
    self.assertEqual(self.d.tick(), rules.FAULT)
    self.assertEqual(self.d.tick(), rules.FAULT)
    self.sys.fail = lambda argv: False
    self.d.tick()
    self.assertTrue(self.sys.guard_complete())
    self.connect()
    self.assertEqual(self.d.tick(), rules.CONNECTED)
    self.assertEqual(self.sys.count(refuse), 3)   # tried again every tick until it took, then no more

  def test_a_rule_removed_behind_our_back_is_put_back_and_nothing_else_is_touched(self):
    self.d.tick()
    self.sys.rules["-6"] = [r for r in self.sys.rules["-6"] if r[0] != rules.PREF_REFUSE]
    self.sys.calls.clear()
    self.d.tick()
    added = [c for c in self.sys.calls if c[:4] == ["ip", "-6", "rule", "add"] or c[:4] == ["ip", "-4", "rule", "add"]]
    self.assertEqual(added, [["ip", "-6", "rule", "add", "pref", "101", "not", "fwmark", str(rules.MARK), "unreachable"]])
    self.assertFalse(any(c[:4] in (["ip", "-4", "rule", "del"], ["ip", "-6", "rule", "del"]) for c in self.sys.calls))
    self.assertTrue(self.sys.guard_complete())

  def test_a_firewall_rule_removed_behind_our_back_is_restored_within_the_check_interval(self):
    self.d.tick()
    self.sys.fw.remove(["iptables", rules.FW_CHAIN, "-p", "udp", "--dport", "53", "-j", "REJECT"])
    self.run_for(rules.FIREWALL_CHECK_S)
    self.assertTrue(self.sys.guard_complete())
    self.assertEqual(self.sys.fw.count(["iptables", "OUTPUT", "-j", rules.FW_CHAIN]), 1)   # rebuilt, not stacked

  def test_the_firewall_is_not_asked_every_tick(self):
    self.d.tick()
    before = self.sys.count(rules.firewall_check_command())
    self.run_for(rules.FIREWALL_CHECK_S * 4)
    self.assertLessEqual(self.sys.count(rules.firewall_check_command()) - before, 5)

  def test_a_firewall_that_will_not_install_is_a_fault(self):
    self.sys.fail = lambda argv: argv[0] == "ip6tables" and argv[2] == "-I"
    self.connect()
    self.assertEqual(self.d.tick(), rules.FAULT)

  def test_down_that_cannot_finish_says_so_and_tries_again(self):
    self.d.tick()
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.sys.fail = lambda argv: argv[:4] == ["ip", "-4", "rule", "del"]
    self.assertEqual(self.d.tick(), rules.FAULT)
    self.assertTrue(self.d.guard_up)
    self.sys.fail = lambda argv: False
    self.assertEqual(self.d.tick(), rules.LOCAL)
    self.assertTrue(self.sys.clean())

  def test_switch_off_with_a_stuck_guard_is_a_fault_not_off(self):
    self.d.tick()
    self.params.values[D.ENABLED_KEY] = False
    self.sys.fail = lambda argv: argv[0] == "iptables" and argv[2] == "-X"
    self.assertEqual(self.d.tick(), rules.FAULT)
    self.sys.fail = lambda argv: False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())

  def test_down_removes_second_copies_too(self):
    self.d.tick()
    for fam in ("-4", "-6"):
      self.sys(["ip", fam, "rule", "add", "pref", "100", "not", "fwmark", str(rules.MARK), "lookup", str(rules.TABLE)])
    self.sys.fw.append(["iptables", "OUTPUT", "-j", rules.FW_CHAIN])
    self.params.values[D.ENABLED_KEY] = False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())

  def test_start_removes_a_leftover_interface_but_keeps_the_guard(self):
    self.d.tick()
    self.sys.calls.clear()
    fresh = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, wall_clock=lambda: self.wall,
                               mono_clock=lambda: self.mono, plain=self.sys.plain)
    fresh.start()
    self.assertFalse(self.sys.iface)
    self.assertTrue(fresh.guard_up)
    self.assertTrue(self.sys.guard_complete())
    fresh.tick()
    for argv in [c for c in rules.guard_down_commands() + rules.firewall_down_commands() if c not in rules.ssh_down_commands()]:   # those only shut a door
      self.assertFalse(self.sys.ran(argv), argv)   # a restart with the tunnel wanted has no moment without the guard
    self.assertTrue(self.sys.iface)

  def test_start_with_a_leftover_guard_and_the_switch_off_cleans_up(self):
    self.d.tick()
    self.params.values[D.ENABLED_KEY] = False
    fresh = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, plain=self.sys.plain)
    fresh.start()
    self.assertEqual(fresh.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())

  def test_start_on_a_clean_device_changes_nothing(self):
    self.d.start()
    self.assertFalse(self.d.guard_up)
    self.assertTrue(self.sys.clean())

  def test_start_with_the_switch_off_changes_nothing_not_even_a_tunnel_started_by_hand(self):
    self.params.values[D.ENABLED_KEY] = False
    self.sys.iface = True   # somebody's own interface, none of our guard around it
    self.d.start()
    self.assertEqual(self.sys.root_calls, [rules.firewall_any_command()])   # one look, nothing changed
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.iface)

  def test_down_with_the_interface_still_there_is_not_done(self):
    self.d.tick()
    self.params.values[D.ENABLED_KEY] = False
    self.sys.fail = lambda argv: argv[:3] == ["ip", "link", "del"]
    self.assertEqual(self.d.tick(), rules.FAULT)
    self.assertTrue(self.d.guard_up)
    self.sys.fail = lambda argv: False
    self.assertEqual(self.d.tick(), rules.OFF)
    self.assertTrue(self.sys.clean())


class TestInterface(Base):
  def test_a_half_built_interface_is_removed_and_rebuilt(self):
    configure = rules.configure_command("/x", "/x/tunnel.conf")
    self.sys.fail = lambda argv: argv == configure
    self.d.tick()
    self.assertFalse(self.sys.iface)             # never left standing without its key
    self.assertTrue(self.sys.guard_complete())   # and the guard refuses meanwhile
    self.sys.fail = lambda argv: False
    self.run_for(rules.RETRY_MIN_S)
    self.assertTrue(self.sys.iface and self.sys.peer)

  def test_an_interface_that_will_not_start_is_retried_with_a_growing_pause(self):
    self.sys.fail = lambda argv: argv == START
    self.d.tick()
    self.run_for(600)
    tries = self.sys.count(START)
    self.assertGreaterEqual(tries, 600 // rules.RETRY_MAX_S)
    self.assertLessEqual(tries, 600 // rules.RETRY_MAX_S + 6)
    self.assertEqual(self.state(), rules.TRYING)

  def test_the_pause_resets_once_it_works(self):
    self.sys.fail = lambda argv: argv == START
    self.d.tick()
    self.run_for(300)
    self.sys.fail = lambda argv: False
    self.run_for(rules.RETRY_MAX_S)
    self.assertTrue(self.sys.iface)
    self.assertEqual(self.d.retry_s, 0.0)

  def test_an_interface_that_lost_its_peer_is_rebuilt(self):
    self.d.tick()
    self.sys.peer = False
    self.sys.calls.clear()
    self.d.tick()
    self.assertTrue(self.sys.ran(START))
    self.assertTrue(self.sys.peer)

  def test_an_interface_that_lost_a_route_is_rebuilt(self):
    self.d.tick()
    self.sys.table["-6"] = []
    self.sys.calls.clear()
    self.d.tick()
    self.assertTrue(self.sys.ran(START))
    self.assertEqual(len(self.sys.table["-6"]), 1)

  def test_connection_change_points_the_tunnel_at_its_endpoint_again(self):
    configure = rules.configure_command("/x", "/x/tunnel.conf")   # the address comes from the peer file, in a root shell
    self.d.tick()
    self.d.tick()
    self.assertEqual(self.sys.count(configure), 1)
    self.sys.route = MOBILE_ROUTE.replace("10.0.0.9", "10.0.7.7")
    self.d.tick()
    self.assertEqual(self.sys.count(configure), 2)
    self.assertFalse(self.sys.count(START) > 1)   # the interface itself stays
    self.d.tick()
    self.assertEqual(self.sys.count(configure), 2)

  def test_no_command_line_names_home_and_no_root_one_names_the_peer(self):
    # root command lines are logged by the system and every process's command line is sampled into drive logs
    self.assertIn(HOME_ADDRESS, PEER)
    self.d.tick()
    self.sys.route = MOBILE_ROUTE.replace("10.0.0.9", "10.0.7.7")
    self.run_for(120)
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.d.tick()
    self.assertTrue(any(c[:4] == ["ip", "-4", "route", "get"] for c in self.sys.calls))
    for argv in self.sys.calls:
      self.assertNotIn(HOME_ADDRESS, " ".join(argv))
    for argv in self.sys.root_calls:
      self.assertNotIn(PEER_KEY, " ".join(argv))

  def test_reads_that_need_no_root_do_not_use_it(self):
    self.run_for(60)
    plain_only = [rules.wifi_name_command(), rules.interface_link_command(), rules.clock_sync_command(), *rules.guard_check_commands()]
    for argv in self.sys.root_calls:
      self.assertNotIn(argv, plain_only)
      self.assertNotEqual(argv[:4], ["ip", "-4", "route", "get"])

  def test_secret_never_reaches_commands_logs_or_params(self):
    self.files.files[D.CONF_NAME] = f"[Interface]\nPrivateKey = {SECRET}\n" + PEER
    self.connect()
    self.run_for(60)
    self.assertNotIn(D.CONF_NAME, self.files.reads)   # the manager itself never opens the peer file
    blob = json.dumps(self.sys.calls) + json.dumps(self.logs) + json.dumps(self.params.values)
    self.assertNotIn(SECRET, blob)
    self.assertEqual(self.state(), rules.CONNECTED)


class TestClock(Base):
  def test_clock_is_put_forward_before_the_tunnel_starts_and_flagged_first(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    seen = []
    real = self.sys.root

    def root(argv):
      if argv[0] == "date":
        seen.append(self.params.values.get(D.CLOCK_GUESS_KEY))
      return real(argv)
    self.d.run = root
    self.d.tick()
    setter = ["date", "-u", "-s", f"@{200000 + rules.CLOCK_AHEAD_S}"]
    self.assertLess(self.sys.index(setter), self.sys.index(START))
    self.assertEqual(seen, [True])   # the GPS daemon never sees the guessed clock without the flag
    self.assertIs(self.params.blocking[D.CLOCK_GUESS_KEY], True)   # ... and the write is on disk before the clock moves

  def test_clock_is_left_alone_when_already_later(self):
    self.files.files[D.CLOCK_NAME] = "50000\n"
    self.d.tick()
    self.assertFalse(any(c[0] == "date" for c in self.sys.calls))
    self.assertNotIn(D.CLOCK_GUESS_KEY, self.params.values)

  def test_a_confirmed_clock_is_never_moved(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    self.sys.synced = True
    self.d.tick()
    self.assertFalse(any(c[0] == "date" for c in self.sys.calls))

  def test_the_clock_is_put_forward_once_per_run(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    self.d.tick()
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.d.tick()
    self.files.files[D.CLOCK_NAME] = "900000\n"
    self.sys.wifi = None
    self.d.tick()
    self.assertEqual(sum(1 for c in self.sys.calls if c[0] == "date"), 1)

  def test_a_broken_saved_time_is_ignored(self):
    for text in ("inf\n", "nan\n", "1e30\n", "soon\n", ""):
      self.setUp()
      self.files.files[D.CLOCK_NAME] = text
      self.assertEqual(self.d.tick(), rules.TRYING, text)
      self.assertFalse(any(c[0] == "date" for c in self.sys.calls), text)

  def test_guess_flag_clears_once_the_time_service_confirms(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    self.d.tick()
    self.assertTrue(self.params.values[D.CLOCK_GUESS_KEY])
    self.sys.synced = True
    self.mono += rules.CLOCK_SAVE_S + 1
    self.d.tick()
    self.assertFalse(self.params.values[D.CLOCK_GUESS_KEY])

  def test_guess_flag_clears_with_the_switch_off_too(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    self.d.tick()
    self.assertTrue(self.params.values[D.CLOCK_GUESS_KEY])
    self.params.values[D.ENABLED_KEY] = False
    self.run_for(120)
    self.assertTrue(self.params.values[D.CLOCK_GUESS_KEY])    # the clock is still only the guess
    self.sys.synced = True
    self.run_for(rules.CLOCK_SAVE_S + 5)
    self.assertFalse(self.params.values[D.CLOCK_GUESS_KEY])

  def test_guess_flag_clears_without_the_device_files_too(self):
    self.files.files[D.CLOCK_NAME] = "200000\n"
    self.d.tick()
    self.files.is_installed = False
    self.sys.synced = True
    self.run_for(rules.CLOCK_SAVE_S + 5)
    self.assertFalse(self.params.values[D.CLOCK_GUESS_KEY])

  def test_a_guess_flag_left_by_a_run_before_is_cleared_by_this_one(self):
    self.params.values[D.CLOCK_GUESS_KEY] = True
    self.sys.synced = True
    self.d.start()
    self.run_for(rules.CLOCK_SAVE_S + 5)
    self.assertFalse(self.params.values[D.CLOCK_GUESS_KEY])

  def test_a_clock_put_right_by_hours_does_not_age_the_handshake(self):
    # a boot away from home: the tunnel connects on the guessed clock, then network time arrives through it
    self.d.tick()
    self.mono, self.wall = self.mono + 5, self.wall + 5
    self.connect()
    self.assertEqual(self.d.tick(), rules.CONNECTED)
    self.wall += 6 * 3600
    for _ in range(20):   # 100 s: the same handshake, not renewed yet
      self.mono, self.wall = self.mono + 5, self.wall + 5
      self.assertEqual(self.d.tick(), rules.CONNECTED)
    self.assertEqual(self.sys.count(rules.probe_command()), 0)
    self.assertLess(self.published()["handshake_age_s"], rules.HANDSHAKE_FRESH_S)

  def test_a_handshake_that_is_not_renewed_still_goes_stale(self):
    self.d.tick()
    self.mono, self.wall = self.mono + 5, self.wall + 5
    self.connect()
    self.assertEqual(self.d.tick(), rules.CONNECTED)
    self.run_for(rules.HANDSHAKE_FRESH_S + 10)
    self.assertEqual(self.state(), rules.TRYING)

  def test_saved_time_moves_forward_only(self):
    self.d.tick()
    self.assertEqual(self.files.files[D.CLOCK_NAME], "100000\n")
    self.wall, self.mono = 90000.0, self.mono + rules.CLOCK_SAVE_S + 1
    self.d.tick()
    self.assertEqual(self.files.files[D.CLOCK_NAME], "100000\n")
    self.wall, self.mono = 100100.0, self.mono + rules.CLOCK_SAVE_S + 1
    self.d.tick()
    self.assertEqual(self.files.files[D.CLOCK_NAME], "100100\n")


class TestDirectCheck(Base):
  def pings(self):
    return self.sys.count(rules.probe_command())

  def test_no_ping_while_connected(self):
    for _ in range(40):
      self.mono += 5
      self.wall += 5
      self.connect()
      self.d.tick()
    self.assertEqual(self.state(), rules.CONNECTED)
    self.assertEqual(self.pings(), 0)

  def test_no_ping_when_off_or_on_trusted_wifi_or_not_set_up(self):
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.run_for(300)
    self.params.values[D.ENABLED_KEY] = False
    self.run_for(300)
    self.params.values[D.ENABLED_KEY], self.files.is_installed = True, False
    self.run_for(300)
    self.assertEqual(self.pings(), 0)

  def test_no_ping_in_the_first_seconds_down(self):
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S - 5)
    self.assertEqual(self.pings(), 0)
    self.assertIsNone(self.published()["internet"])

  def test_ping_once_down_for_a_while_then_once_per_interval(self):
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S)
    self.assertEqual(self.pings(), 1)
    self.run_for(rules.PROBE_EVERY_S - 5)
    self.assertEqual(self.pings(), 1)
    self.run_for(5)
    self.assertEqual(self.pings(), 2)
    self.run_for(600)
    self.assertEqual(self.pings(), 2 + 600 // rules.PROBE_EVERY_S)

  def test_answer_is_published_at_once(self):
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S)
    self.assertEqual(self.state(), rules.TRYING)
    self.assertIs(self.published()["internet"], True)

  def test_no_answer_reads_as_no_service(self):
    self.sys.internet = False
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S)
    self.assertIs(self.published()["internet"], False)
    self.sys.internet = True
    self.run_for(rules.PROBE_EVERY_S)
    self.assertIs(self.published()["internet"], True)

  def test_reconnecting_forgets_the_answer_and_restarts_the_wait(self):
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S)
    self.connect()
    self.run_for(5)
    self.assertEqual(self.state(), rules.CONNECTED)
    self.assertIsNone(self.published()["internet"])
    before = self.pings()
    self.sys.handshake = 0
    self.run_for(rules.PROBE_AFTER_S - 5)
    self.assertEqual(self.pings(), before)

  def test_no_ping_without_the_interface(self):
    # the answer could not come back in, so nothing is sent and the answer is "not known"
    self.sys.fail = lambda argv: argv == START
    self.d.tick()
    self.run_for(rules.PROBE_AFTER_S + rules.PROBE_EVERY_S * 3)
    self.assertEqual(self.pings(), 0)
    self.assertIsNone(self.published()["internet"])

  def test_no_ping_while_the_guard_is_at_fault(self):
    refuse = rules.guard_commands()[1]
    self.sys.fail = lambda argv: argv == refuse
    self.d.tick()
    self.run_for(120)
    self.assertEqual(self.state(), rules.FAULT)
    self.assertEqual(self.pings(), 0)

  def test_the_ping_is_the_only_command_that_sends_to_an_outside_address(self):
    self.d.tick()
    self.run_for(120)
    lookup = rules.underlay_command(self.d.cfg)   # asks the device's own tables where such a packet would go; sends nothing
    outside = [c for c in self.sys.calls if rules.PROBE_ADDR in c]
    self.assertIn(rules.probe_command(), outside)
    for c in outside:
      self.assertIn(c, (rules.probe_command(), lookup))
    self.assertNotIn(lookup, self.sys.root_calls)

  def test_the_state_is_renewed_at_least_every_heartbeat(self):
    self.d.tick()
    first = self.published()["t"]
    self.run_for(D.HEARTBEAT_S + 5)
    self.assertGreater(self.published()["t"], first)
    self.assertLess(D.HEARTBEAT_S * 2, rules.STATE_STALE_S)


class TestSshFromHome(Base):
  """who gets in through the tunnel, judged by the first firewall rule that fits, as the device does"""
  NET = "192.168.7.0/24"

  def lets_in(self, src="192.168.7.9", port=22, tool="iptables", proto="tcp"):
    import ipaddress

    def fits(rule):
      opts = dict(zip(rule[::2], rule[1::2], strict=False))
      return (opts.get("-i", rules.IFACE) == rules.IFACE and opts.get("-p", proto) == proto and opts.get("--dport", str(port)) == str(port)
              and ("-s" not in opts or ipaddress.ip_address(src) in ipaddress.ip_network(opts["-s"])))

    def walk(chain):
      for r in self.sys.fw:
        if r[0] == tool and r[1] == chain and fits(r[2:]):
          verdict = r[r.index("-j") + 1]
          if verdict in ("ACCEPT", "DROP"):
            return verdict
          inner = walk(verdict)
          if inner:
            return inner
      return None
    return walk("INPUT") != "DROP"

  def allow(self, text):
    self.files.files[D.SSH_NAME] = text

  def test_without_the_file_nobody_gets_in(self):
    self.run_for(60)
    self.assertFalse(self.lets_in())
    self.assertNotIn(("iptables", rules.SSH_CHAIN), self.sys.chains)
    self.assertTrue(self.d.guard_ok)

  def test_only_ssh_and_only_from_the_listed_network(self):
    self.allow(f"# home\n{self.NET}\n")
    self.run_for(10)
    self.assertTrue(self.lets_in() and self.d.guard_ok and self.sys.guard_complete())
    self.assertFalse(self.lets_in(src="192.168.8.9"))
    self.assertFalse(self.lets_in(port=5555))
    self.assertFalse(self.lets_in(proto="udp"))
    self.assertFalse(self.lets_in(tool="ip6tables"))

  def test_a_changed_or_emptied_list_counts_at_the_next_look(self):
    self.allow(self.NET)
    self.run_for(10)
    self.allow("192.168.8.0/24")
    self.run_for(5)
    self.assertFalse(self.lets_in())
    self.assertTrue(self.lets_in(src="192.168.8.9"))
    self.allow("")
    self.run_for(5)
    self.assertFalse(self.lets_in(src="192.168.8.9"))
    self.assertNotIn(("iptables", rules.SSH_CHAIN), self.sys.chains)

  def test_what_a_run_before_left_behind_goes(self):
    self.allow(self.NET)
    self.run_for(10)
    del self.files.files[D.SSH_NAME]
    self.d = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, wall_clock=lambda: self.wall, mono_clock=lambda: self.mono,
                                log=self.logs.append, plain=self.sys.plain)
    self.d.start()
    self.run_for(5)
    self.assertFalse(self.lets_in())

  def test_put_back_within_the_check_interval_and_never_stacked(self):
    self.allow(self.NET)
    self.run_for(10)
    self.sys.fw.remove(["iptables", *rules._SSH_JUMP])
    self.run_for(rules.FIREWALL_CHECK_S + 5)
    self.assertTrue(self.lets_in())
    self.sys.fw.remove(["iptables", rules.FW_CHAIN, "-p", "udp", "--dport", "53", "-j", "REJECT"])     # the guard is built again
    self.run_for(rules.FIREWALL_CHECK_S + 5)
    self.assertTrue(self.lets_in() and self.sys.guard_complete())
    self.assertEqual(self.sys.fw.count(["iptables", *rules._SSH_JUMP]), 1)

  def test_when_it_cannot_be_put_in_place_the_door_stays_shut_and_the_guard_is_fine(self):
    self.allow(self.NET)
    self.sys.fail = lambda argv: argv[0] == "iptables" and argv[2] == "-I" and rules.SSH_CHAIN in argv
    self.run_for(40)
    self.assertFalse(self.lets_in())
    self.assertTrue(self.d.guard_ok)
    self.sys.fail = lambda argv: False
    self.run_for(rules.FIREWALL_CHECK_S + 5)
    self.assertTrue(self.lets_in())

  def test_at_home_and_switched_off_nothing_of_it_is_left(self):
    self.allow(self.NET)
    for leave in ("wifi", "switch"):
      self.sys.wifi, self.sys.route = None, MOBILE_ROUTE
      self.params.values[D.ENABLED_KEY] = True
      self.run_for(10)
      self.assertTrue(self.lets_in())
      if leave == "wifi":
        self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
      else:
        self.params.values[D.ENABLED_KEY] = False
      self.run_for(10)
      self.assertTrue(self.sys.clean(), leave)

  def nothing_of_ssh_works(self, argv):
    return any(rules.SSH_CHAIN in a for a in argv)

  def test_a_closing_that_fails_is_tried_until_it_is_closed(self):
    self.allow(self.NET)
    self.run_for(10)
    self.sys.fail = self.nothing_of_ssh_works
    self.allow("")
    self.run_for(20)
    self.assertTrue(self.lets_in())        # it could not be closed ...
    self.assertEqual(sum("COULD NOT BE CLOSED" in x for x in self.logs), 1)
    self.sys.fail = lambda argv: False
    self.run_for(5)
    self.assertFalse(self.lets_in())       # ... and is at the first chance
    n = self.sys.count(rules.ssh_gone_command())
    self.run_for(60)
    self.assertEqual(self.sys.count(rules.ssh_gone_command()), n)

  def test_left_by_a_run_before_and_the_first_try_fails(self):
    self.allow(self.NET)
    self.run_for(10)
    del self.files.files[D.SSH_NAME]
    self.d = D.HomeTunnelDaemon(self.params, self.sys.root, self.files, wall_clock=lambda: self.wall, mono_clock=lambda: self.mono,
                                log=self.logs.append, plain=self.sys.plain)
    self.d.start()
    self.sys.fail = self.nothing_of_ssh_works
    self.run_for(5)
    self.sys.fail = lambda argv: False
    self.run_for(5)
    self.assertFalse(self.lets_in())

  def test_not_closed_at_home_is_closed_when_the_tunnel_comes_back(self):
    self.allow(self.NET)
    self.run_for(10)
    self.sys.fail = lambda argv: argv[0] == "iptables" and rules.SSH_CHAIN in argv
    self.sys.wifi, self.sys.route = "Home Net", WIFI_ROUTE
    self.run_for(5)
    self.allow("")
    self.sys.wifi, self.sys.route = None, MOBILE_ROUTE
    self.run_for(5)
    self.sys.fail = lambda argv: False
    self.run_for(10)
    self.assertFalse(self.lets_in())

  def test_a_failing_start_is_not_tried_every_tick(self):
    self.allow(self.NET)
    self.sys.fail = lambda argv: argv[0] == "iptables" and argv[2] == "-I" and rules.SSH_CHAIN in argv
    self.run_for(120)
    self.assertLessEqual(self.sys.count(rules.ssh_commands((self.NET,))[-1]), 5)

  def test_a_line_that_is_no_network_is_said_once_and_not_repeated_in_the_log(self):
    self.allow(f"{self.NET}\n192.168.9.1/24\n")
    self.run_for(60)
    self.assertTrue(self.lets_in())
    said = [x for x in self.logs if D.SSH_NAME in x]
    self.assertEqual(len(said), 1)
    self.assertNotIn("192.168", said[0])

  def test_it_is_not_asked_every_tick(self):
    self.allow(self.NET)
    self.run_for(10)
    n = self.sys.count(rules.ssh_check_command((self.NET,)))
    self.run_for(120)
    self.assertLessEqual(self.sys.count(rules.ssh_check_command((self.NET,))) - n, 5)


if __name__ == "__main__":
  unittest.main()
