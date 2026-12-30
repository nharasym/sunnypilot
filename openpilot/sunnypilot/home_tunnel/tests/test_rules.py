"""HL-FEAT(home-tunnel): the pure rules. Plain unittest; no network, no real params. The root shell snippet is run
for real against a fake `wg` in a temporary folder."""
import math
import os
import signal
import stat
import subprocess
import tempfile
import time
import unittest

from openpilot.sunnypilot.home_tunnel import rules

PEER = """[Interface]
Address = 10.9.0.2/32, fd00:9::2/128
DNS = 10.9.0.1

[Peer]
PublicKey = cHVibGljLWtleS1mb3ItdGVzdHMtb25seS0wMDAwMDA=
AllowedIPs = 0.0.0.0/0, ::/0
Endpoint = 192.0.2.10:51821
"""
TRUSTED = frozenset({"Home Net"})

# as the device prints them (kernel 4.9, with the guard installed and no interface)
RULES_UP = """0:\tfrom all lookup local
90:\tfrom all lookup main suppress_prefixlength 0
100:\tnot from all fwmark 0xca6c lookup 51820
101:\tnot from all fwmark 0xca6c unreachable
32765:\tfrom 10.0.0.9 lookup 1000
32766:\tfrom all lookup main
32767:\tfrom all lookup default
"""
RULES_NONE = "0:\tfrom all lookup local\n32766:\tfrom all lookup main\n32767:\tfrom all lookup default\n"
TABLE_UP = "default dev wg0 scope link \n"


class TestParse(unittest.TestCase):
  def setUp(self):
    self.cfg = rules.parse_public_fields(PEER)

  def test_public_fields(self):
    self.assertEqual(self.cfg.addresses, ("10.9.0.2/32", "fd00:9::2/128"))
    self.assertEqual(self.cfg.dns, ("10.9.0.1",))
    self.assertEqual(self.cfg.endpoint, "192.0.2.10:51821")
    self.assertEqual(rules.endpoint_host(self.cfg), "192.0.2.10")

  def test_secret_line_is_refused(self):
    for line in ("PrivateKey = abc", "  privatekey=abc", "PresharedKey = abc"):
      with self.assertRaises(ValueError):
        rules.parse_public_fields(f"[Interface]\n{line}\n" + PEER)

  def test_incomplete_is_refused(self):
    with self.assertRaises(ValueError):
      rules.parse_public_fields("[Interface]\nAddress = 10.9.0.2/32\n")

  def test_a_named_endpoint_is_refused(self):
    # a name could not be looked up once the guard is in place
    with self.assertRaises(ValueError):
      rules.parse_public_fields(PEER.replace("192.0.2.10:51821", "home.example.org:51821"))

  def test_endpoint_needs_a_port(self):
    with self.assertRaises(ValueError):
      rules.parse_public_fields(PEER.replace("192.0.2.10:51821", "192.0.2.10"))

  def test_v6_endpoint_host(self):
    cfg = rules.parse_public_fields(PEER.replace("192.0.2.10:51821", "[2001:db8::2]:51821"))
    self.assertEqual(rules.endpoint_host(cfg), "2001:db8::2")
    self.assertEqual(rules.underlay_command(cfg), ["ip", "-6", "route", "get", rules.ROUTE_CHECK6, "mark", str(rules.MARK)])

  def test_trusted_list(self):
    self.assertEqual(rules.parse_trusted("# names\nHome Net\n\n  Cabin  \n"), frozenset({"Home Net", "Cabin"}))

  def test_wifi_name(self):
    self.assertEqual(rules.wifi_name("no:Other\nyes:Home Net\n"), "Home Net")
    self.assertEqual(rules.wifi_name("yes:a\\:b\n"), "a:b")
    self.assertIsNone(rules.wifi_name("no:Other\n"))


class TestDecisions(unittest.TestCase):
  def test_want_tunnel(self):
    self.assertTrue(rules.want_tunnel(True, True, None, TRUSTED))
    self.assertTrue(rules.want_tunnel(True, True, "Cafe", TRUSTED))
    self.assertFalse(rules.want_tunnel(True, True, "Home Net", TRUSTED))
    self.assertFalse(rules.want_tunnel(False, True, None, TRUSTED))
    self.assertFalse(rules.want_tunnel(True, False, None, TRUSTED))

  def test_trusted_wifi_must_also_carry_the_traffic(self):
    # joined but no route yet: everything would go over mobile data directly
    self.assertTrue(rules.want_tunnel(True, True, "Home Net", TRUSTED, wifi_is_route=False))
    self.assertFalse(rules.want_tunnel(True, True, "Home Net", TRUSTED, wifi_is_route=True))

  def test_state(self):
    self.assertEqual(rules.state(False, True, False, None), rules.OFF)
    self.assertEqual(rules.state(True, False, False, None), rules.NOT_SET_UP)
    self.assertEqual(rules.state(True, True, False, None), rules.LOCAL)
    self.assertEqual(rules.state(True, True, True, None), rules.TRYING)
    self.assertEqual(rules.state(True, True, True, 20.0), rules.CONNECTED)
    self.assertEqual(rules.state(True, True, True, float(rules.HANDSHAKE_FRESH_S)), rules.TRYING)
    self.assertEqual(rules.state(True, True, True, -5.0), rules.TRYING)

  def test_a_broken_guard_is_never_called_connected_or_off(self):
    self.assertEqual(rules.state(True, True, True, 20.0, guard_ok=False), rules.FAULT)
    self.assertEqual(rules.state(False, True, False, None, guard_ok=False), rules.FAULT)
    self.assertEqual(rules.state(True, True, False, None, guard_ok=False), rules.FAULT)

  def test_retry_pause_grows_to_a_cap(self):
    pauses, p = [], 0.0
    for _ in range(8):
      p = rules.retry_pause(p)
      pauses.append(p)
    self.assertEqual(pauses[:4], [5.0, 10.0, 20.0, 40.0])
    self.assertEqual(pauses[-1], float(rules.RETRY_MAX_S))

  def test_route_is_wifi(self):
    self.assertTrue(rules.route_is_wifi("192.0.2.10 via 10.0.0.1 dev wlan0 src 10.0.0.9 mark 0xca6c uid 1000"))
    self.assertFalse(rules.route_is_wifi("192.0.2.10 via 10.64.64.64 dev ppp0 src 10.0.0.9"))
    self.assertFalse(rules.route_is_wifi(""))

  def test_underlay_key(self):
    self.assertEqual(rules.underlay_key("192.0.2.10 via 10.0.0.1 dev wlan0 src 10.0.0.9 mark 0xca6c"), "wlan0|10.0.0.9")
    self.assertEqual(rules.underlay_key(""), "|")

  def test_handshake_stamp(self):
    self.assertEqual(rules.handshake_stamp("key\t1000\n"), 1000)
    self.assertIsNone(rules.handshake_stamp("key\t0\n"))
    self.assertIsNone(rules.handshake_stamp(""))

  def test_a_new_handshake_is_placed_on_the_steady_clock(self):
    # wall 1030, stamp 1000: 30 s old by the wall clock, but the last look was 5 s ago and it was not there then
    self.assertEqual(rules.handshake_seen(None, None, 1000, 1030.0, 500.0, 495.0), (1000, 495.0))
    self.assertEqual(rules.handshake_seen(None, None, 1000, 1003.0, 500.0, 495.0), (1000, 497.0))
    # never looked before (an interface found, not built): the wall clock is all there is
    self.assertEqual(rules.handshake_seen(None, None, 1000, 1030.0, 500.0, None), (1000, 470.0))

  def test_a_handshake_seen_before_does_not_age_with_the_wall_clock(self):
    stamp, at = rules.handshake_seen(None, None, 1000, 1003.0, 500.0, 495.0)
    # the clock is put forward by six hours: the same handshake is still where it was on the steady clock
    self.assertEqual(rules.handshake_seen(stamp, at, 1000, 1003.0 + 6 * 3600, 505.0, 500.0), (1000, 497.0))

  def test_a_stamp_from_ahead_of_the_clock_is_new_not_negative(self):
    self.assertEqual(rules.handshake_seen(None, None, 5000, 1000.0, 500.0, 495.0), (5000, 500.0))

  def test_no_handshake_forgets_the_last_one(self):
    self.assertEqual(rules.handshake_seen(1000, 497.0, None, 1030.0, 500.0, 495.0), (None, None))


class TestRespawn(unittest.TestCase):
  def test_only_the_processes_that_run_while_parked(self):
    self.assertEqual(set(rules.RESPAWN_PARKED), {"ubloxd", "pigeond", "home_tunneld", "car_routerd"})
    self.assertFalse(rules.respawn_parked("modeld", False, True, 1e9))

  def test_only_a_dead_one_only_while_parked_and_not_in_a_loop(self):
    self.assertTrue(rules.respawn_parked("pigeond", False, True, rules.RESPAWN_PARKED_S))
    self.assertFalse(rules.respawn_parked("pigeond", False, False, 1e9))                       # alive, or never started
    self.assertFalse(rules.respawn_parked("pigeond", True, True, 1e9))                         # driving: as stock
    self.assertFalse(rules.respawn_parked("pigeond", False, True, rules.RESPAWN_PARKED_S - 1))
    self.assertGreaterEqual(rules.RESPAWN_PARKED_S, 10)


class TestClock(unittest.TestCase):
  def test_put_forward_only_when_behind(self):
    self.assertEqual(rules.clock_target(100.0, 5000.0), 5000.0 + rules.CLOCK_AHEAD_S)
    self.assertIsNone(rules.clock_target(6000.0, 5000.0))
    self.assertIsNone(rules.clock_target(100.0, None))

  def test_a_saved_time_from_the_far_future_is_not_believed(self):
    self.assertIsNone(rules.clock_target(100.0, 1e30, max_s=2e9))
    self.assertIsNone(rules.clock_target(100.0, 2e9 - 10, max_s=2e9))
    self.assertIsNone(rules.clock_target(100.0, math.inf))
    self.assertIsNone(rules.clock_target(100.0, math.nan))

  def test_saved_time_moves_forward(self):
    self.assertEqual(rules.clock_to_save(200.0, 100.0), 200.0)
    self.assertEqual(rules.clock_to_save(200.0, None), 200.0)
    self.assertIsNone(rules.clock_to_save(100.0, 200.0))

  def test_saved_time_moves_back_only_when_confirmed_and_clearly_earlier(self):
    self.assertIsNone(rules.clock_to_save(100.0, 1000.0, synced=False))
    self.assertEqual(rules.clock_to_save(100.0, 1000.0, synced=True), 100.0)
    self.assertIsNone(rules.clock_to_save(1000.0 - rules.CLOCK_BACK_S + 1, 1000.0, synced=True))

  def test_a_far_future_clock_is_never_saved(self):
    self.assertIsNone(rules.clock_to_save(1e30, 100.0, max_s=2e9))
    self.assertEqual(rules.clock_to_save(200.0, math.nan), 200.0)


class TestGuard(unittest.TestCase):
  def test_three_rules_per_family_and_no_route(self):
    cmds = rules.guard_commands()
    self.assertEqual(len(cmds), 6)
    for fam in ("-4", "-6"):
      local = cmds.index(["ip", fam, "rule", "add", "pref", "90", "lookup", "main", "suppress_prefixlength", "0"])
      refuse = cmds.index(["ip", fam, "rule", "add", "pref", "101", "not", "fwmark", str(rules.MARK), "unreachable"])
      tunnel = cmds.index(["ip", fam, "rule", "add", "pref", "100", "not", "fwmark", str(rules.MARK), "lookup", str(rules.TABLE)])
      self.assertLess(local, refuse)    # the local network first, then refuse, then open the tunnel's table
      self.assertLess(refuse, tunnel)
    self.assertFalse(any("route" in c for c in cmds))

  def test_the_refusal_comes_after_the_tunnels_table(self):
    self.assertLess(rules.PREF_LOCAL, rules.PREF_TUNNEL)
    self.assertLess(rules.PREF_TUNNEL, rules.PREF_REFUSE)

  def test_nothing_missing_on_the_devices_own_output(self):
    self.assertEqual(rules.guard_missing(RULES_UP, "", RULES_UP, ""), [])
    self.assertEqual(rules.guard_missing(RULES_UP, TABLE_UP, RULES_UP, TABLE_UP), [])

  def test_everything_missing_on_a_clean_device(self):
    self.assertEqual(rules.guard_missing(RULES_NONE, "", RULES_NONE, ""), rules.guard_commands())
    self.assertEqual(rules.guard_missing("", "", "", ""), rules.guard_commands())

  def test_one_missing_rule_is_the_only_one_added(self):
    for pref, word in ((90, "suppress_prefixlength"), (100, "lookup"), (101, "unreachable")):
      cut = "".join(line + "\n" for line in RULES_UP.splitlines() if not line.startswith(f"{pref}:"))
      missing = rules.guard_missing(RULES_UP, "", cut, "")
      self.assertEqual(len(missing), 1, pref)
      self.assertEqual(missing[0][:5], ["ip", "-6", "rule", "add", "pref"])
      self.assertEqual(missing[0][5], str(pref))
      self.assertIn(word, missing[0])

  def test_a_strangers_rule_at_our_number_does_not_count(self):
    other = RULES_UP.replace("100:\tnot from all fwmark 0xca6c lookup 51820", "100:\tfrom all fwmark 0x1 lookup 7")
    self.assertEqual(len(rules.guard_missing(other, "", RULES_UP, "")), 1)
    wrong_mark = RULES_UP.replace("101:\tnot from all fwmark 0xca6c unreachable", "101:\tnot from all fwmark 0x2 unreachable")
    self.assertEqual(len(rules.guard_missing(wrong_mark, "", RULES_UP, "")), 1)

  def test_present_while_anything_is_left(self):
    self.assertFalse(rules.guard_present(RULES_NONE, "", RULES_NONE, ""))
    self.assertTrue(rules.guard_present(RULES_UP, "", RULES_NONE, ""))
    self.assertTrue(rules.guard_present(RULES_NONE, "", RULES_NONE, TABLE_UP))
    self.assertTrue(rules.guard_present(RULES_NONE, "", "0:\tfrom all lookup local\n101:\tnot from all fwmark 0xca6c unreachable\n", ""))

  def test_the_stock_default_table_rule_is_not_ours(self):
    self.assertFalse(rules.guard_present("32767:\tfrom all lookup default\n", "", "", ""))

  def test_down_undoes_up(self):
    down = rules.guard_down_commands()
    for fam in ("-4", "-6"):
      for pref in ("90", "100", "101"):
        self.assertIn(["ip", fam, "rule", "del", "pref", pref], down)
      self.assertIn(["ip", fam, "route", "flush", "table", str(rules.TABLE)], down)


class TestFirewall(unittest.TestCase):
  def setUp(self):
    self.up = rules.firewall_commands()

  def test_names_only_through_the_tunnel_or_on_the_device(self):
    for tool in ("iptables", "ip6tables"):
      own = [c for c in self.up if c[0] == tool and rules.FW_CHAIN in c[:4] and c[2] == "-A"]
      self.assertEqual(own[0][4:], ["-o", "lo", "-j", "RETURN"])
      self.assertEqual(own[1][4:], ["-o", rules.IFACE, "-j", "RETURN"])
      for proto, port in (("udp", "53"), ("tcp", "53"), ("tcp", "853")):
        self.assertIn([tool, "-w", "-A", rules.FW_CHAIN, "-p", proto, "--dport", port, "-j", "REJECT"], self.up)
      self.assertIn([tool, "-w", "-I", "OUTPUT", "-j", rules.FW_CHAIN], self.up)

  def test_mobile_data_carries_only_the_tunnels_own_packets(self):
    for tool in ("iptables", "ip6tables"):
      for mobile in ("ppp+", "wwan+"):
        rule = [tool, "-w", "-A", rules.FW_CHAIN, "-o", mobile, "-m", "mark", "!", "--mark", str(rules.MARK), "-j", "REJECT"]
        self.assertIn(rule, self.up)

  def test_inbound_from_the_tunnel_is_dropped(self):
    self.assertIn(["iptables", "-w", "-A", "INPUT", "-i", rules.IFACE, "-j", "DROP"], self.up)
    self.assertIn(["ip6tables", "-w", "-A", "INPUT", "-i", rules.IFACE, "-m", "state", "--state", "NEW", "-j", "DROP"], self.up)

  def test_who_may_open_ssh_from_home(self):
    parse = rules.parse_ssh_from
    self.assertEqual(parse("192.168.9.0/24\n10.4.0.0/16  # note\n192.168.7.5\n192.168.9.0/24\n"), ("10.4.0.0/16", "192.168.7.5/32", "192.168.9.0/24"))
    for bad in ("", "0.0.0.0/0", "8.8.8.0/24", "10.0.0.0/8", "192.168.0.0/15", "192.168.9.1/24", "fd00::/64", "home", "192.168.9.0/24; reboot"):
      self.assertEqual(parse(bad), (), bad)

  def test_ssh_is_let_in_last_and_in_front(self):
    up = rules.ssh_commands(("192.168.9.0/24",))
    self.assertEqual([c[2] for c in up], ["-N", "-A", "-I"])
    self.assertEqual(up[1], ["iptables", "-w", "-A", rules.SSH_CHAIN, "-s", "192.168.9.0/24", "-j", "ACCEPT"])
    self.assertEqual(up[2], ["iptables", "-w", "-I", "INPUT", "-i", rules.IFACE, "-p", "tcp", "--dport", "22", "-j", rules.SSH_CHAIN])
    down = rules.firewall_down_commands()
    self.assertEqual([down.index(c) for c in rules.ssh_down_commands()], [0, 1, 2])
    self.assertIn(f"iptables -w -S {rules.SSH_CHAIN}", rules.firewall_any_command()[2])

  def shell(self, argv, jump=0, listing="", code=0):
    """the root shell text for real, with an `iptables` that answers -C with `jump` and -S with `listing` and `code`"""
    with tempfile.TemporaryDirectory() as d:
      with open(os.path.join(d, "listing"), "w") as f:
        f.write(listing)
      tool = os.path.join(d, "iptables")
      with open(tool, "w") as f:
        f.write(f'#!/bin/sh\n[ "$1" = -w ] || exit 9\ncase "$2" in -C) exit {jump};; -S) cat "{d}/listing"; exit {code};; esac\nexit 9\n')
      os.chmod(tool, 0o755)
      p = subprocess.run(argv, capture_output=True, text=True, timeout=20, check=False, env={**os.environ, "PATH": d + ":" + os.environ["PATH"]})
      return p.returncode, p.stdout

  def test_the_ssh_check_wants_exactly_the_list(self):
    nets = ("10.4.0.0/16", "192.168.9.0/24")
    lines = [f"-N {rules.SSH_CHAIN}"] + [f"-A {rules.SSH_CHAIN} -s {n} -j ACCEPT" for n in nets]
    argv = rules.ssh_check_command(nets)
    self.assertEqual(self.shell(argv, listing="\n".join(lines) + "\n")[0], 0)
    self.assertNotEqual(self.shell(argv, jump=1, listing="\n".join(lines) + "\n")[0], 0)
    self.assertNotEqual(self.shell(argv, listing="\n".join(lines[:2]) + "\n")[0], 0)
    self.assertNotEqual(self.shell(argv, listing="\n".join(lines + [f"-A {rules.SSH_CHAIN} -j ACCEPT"]) + "\n")[0], 0)
    self.assertNotEqual(self.shell(argv, code=1)[0], 0)

  def test_ssh_counts_as_closed_only_when_the_chain_is_known_to_be_gone(self):
    argv = rules.ssh_gone_command()
    self.assertEqual(self.shell(argv, code=1)[1].strip(), "gone")
    for code in (0, 4, 124, 137):       # there, no lock, ended by the time limit
      self.assertEqual(self.shell(argv, code=code)[1], "", code)

  def test_lines_left_out_are_counted(self):
    self.assertEqual(rules.ssh_lines_left_out("# home\n\n192.168.9.0/24  # note\n"), 0)
    self.assertEqual(rules.ssh_lines_left_out("192.168.9.0/24\n192.168.9.1/24\n0.0.0.0/0\n"), 2)

  def test_every_command_waits_for_the_lock(self):
    for c in self.up + rules.firewall_down_commands():
      self.assertEqual(c[1], "-w", c)

  def test_the_chain_exists_before_anything_uses_it(self):
    for tool in ("iptables", "ip6tables"):
      mine = [c for c in self.up if c[0] == tool]
      self.assertEqual(mine[0], [tool, "-w", "-N", rules.FW_CHAIN])

  def test_the_check_covers_every_rule(self):
    script = rules.firewall_check_command()[2]
    self.assertEqual(rules.firewall_check_command()[:2], ["sh", "-c"])
    added = [c for c in self.up if c[2] in ("-A", "-I")]
    self.assertEqual(script.count(" && ") + 1, len(added))
    for c in added:
      self.assertIn(" ".join([c[0], "-w", "-C", *c[3:]]), script)
    self.assertNotIn("||", script)

  def test_the_leftover_check_is_an_or_and_sees_an_empty_chain(self):
    script = rules.firewall_any_command()[2]
    self.assertNotIn("&&", script)
    for tool in ("iptables", "ip6tables"):
      self.assertIn(f"{tool} -w -S {rules.FW_CHAIN}", script)

  def test_down_removes_every_jump_and_the_chain(self):
    down = rules.firewall_down_commands()
    for c in self.up:
      if c[2] in ("-A", "-I") and c[3] != rules.FW_CHAIN:
        self.assertIn([c[0], "-w", "-D", *c[3:]], down)
    for tool in ("iptables", "ip6tables"):
      self.assertLess(down.index([tool, "-w", "-F", rules.FW_CHAIN]), down.index([tool, "-w", "-X", rules.FW_CHAIN]))
      self.assertLess(down.index([tool, "-w", "-D", "OUTPUT", "-j", rules.FW_CHAIN]), down.index([tool, "-w", "-F", rules.FW_CHAIN]))


class TestInterface(unittest.TestCase):
  def setUp(self):
    self.cfg = rules.parse_public_fields(PEER)
    self.cmds = rules.interface_commands(self.cfg, "/x", "/x/tunnel.conf")
    self.flat = " ".join(" ".join(c) for c in self.cmds)

  def test_started_in_its_own_session_and_silent(self):
    self.assertEqual(self.cmds[0], ["setsid", "-w", "env", "LOG_LEVEL=silent", "/x/wireguard-go", rules.IFACE])

  def test_addresses_routes_and_names(self):
    self.assertIn(["ip", "-4", "addr", "add", "10.9.0.2/32", "dev", rules.IFACE], self.cmds)
    self.assertIn(["ip", "-6", "addr", "add", "fd00:9::2/128", "dev", rules.IFACE], self.cmds)
    self.assertIn(["ip", "link", "set", "mtu", "1280", "up", "dev", rules.IFACE], self.cmds)
    for fam in ("-4", "-6"):
      self.assertIn(["ip", fam, "route", "add", "default", "dev", rules.IFACE, "table", str(rules.TABLE)], self.cmds)
    self.assertIn(["resolvectl", "dns", rules.IFACE, "10.9.0.1"], self.cmds)

  def test_no_key_and_no_home_address_in_any_command_line(self):
    self.assertNotIn(self.cfg.peer_public_key, self.flat)
    self.assertNotIn("192.0.2.10", self.flat)
    self.assertNotIn("PrivateKey =", self.flat)
    lookup = rules.underlay_command(self.cfg)
    self.assertNotIn("192.0.2.10", " ".join(lookup))   # every command line is sampled into drive logs, root or not

  def test_the_route_lookup_uses_a_public_address_in_place_of_home(self):
    self.assertEqual(rules.underlay_command(self.cfg), ["ip", "-4", "route", "get", rules.PROBE_ADDR, "mark", str(rules.MARK)])

  def test_the_firewall_is_not_part_of_the_interface(self):
    self.assertFalse(any(c[0] in ("iptables", "ip6tables") for c in self.cmds + rules.interface_down_commands()))

  def test_down(self):
    self.assertIn(["ip", "link", "del", rules.IFACE], rules.interface_down_commands())
    self.assertIn(["pkill", "-x", "wireguard-go"], rules.interface_down_commands())

  def test_healthy_needs_the_link_both_routes_and_a_peer(self):
    self.assertTrue(rules.interface_healthy(True, TABLE_UP, TABLE_UP, "key\t0\n"))
    self.assertFalse(rules.interface_healthy(False, TABLE_UP, TABLE_UP, "key\t0\n"))
    self.assertFalse(rules.interface_healthy(True, "", TABLE_UP, "key\t0\n"))
    self.assertFalse(rules.interface_healthy(True, TABLE_UP, "", "key\t0\n"))
    self.assertFalse(rules.interface_healthy(True, TABLE_UP, TABLE_UP, ""))      # the key never reached it
    self.assertFalse(rules.interface_healthy(True, TABLE_UP, TABLE_UP, None))    # could not be asked

  def test_public_fields_command_hides_the_key(self):
    self.assertEqual(rules.public_fields_command("/x/tunnel.conf")[:2], ["grep", "-viE"])
    self.assertIn("PrivateKey", rules.public_fields_command("/x/tunnel.conf")[2])


FAKE_WG = """#!/bin/sh
D=$(dirname "$0")
echo "$@" >> "$D/calls"
[ "$1" = show ] && [ "$3" = peers ] && cat "$D/peers"
if [ "$1" = setconf ]; then cp "$3" "$D/seen.conf"; echo "$3" > "$D/tmpname"; exit "$(cat "$D/setconf_rc")"; fi
exit 0
"""
HANGING_WG = """#!/bin/sh
D=$(dirname "$0")
if [ "$1" = setconf ]; then touch "$D/hung"; sleep 30; fi
exit 0
"""
FULL_FILE = """[Interface]
PrivateKey = ZmFrZS1wcml2YXRlLWtleS1mb3ItdGVzdHMtb25seS0wMDA=
Address = 10.9.0.2/32
  address = fd00:9::2/128
DNS = 10.9.0.1
\tdns=10.9.0.9
MTU = 1280
Table = off
PostUp = touch /nowhere
SaveConfig = true

[Peer]
PublicKey = cHVibGljLWtleS1mb3ItdGVzdHMtb25seS0wMDAwMDA=
AllowedIPs = 0.0.0.0/0, ::/0
  endpoint =   192.0.2.10:51821\x20\x20
"""


class TestRootSnippets(unittest.TestCase):
  """The root shell, run as written (without root) against a fake `wg` that records what it was given."""

  def _folder(self, d, setconf_rc="0", peers="cHVibGljLWtleS1mb3ItdGVzdHMtb25seS0wMDAwMDA=\n"):
    tools, tmp = os.path.join(d, "t ools"), os.path.join(d, "tmp")   # a space in the path: the quoting must hold
    os.mkdir(tools)
    os.mkdir(tmp)
    wg = os.path.join(tools, "wg")
    with open(wg, "w") as f:
      f.write(FAKE_WG)
    os.chmod(wg, os.stat(wg).st_mode | stat.S_IXUSR)
    for name, text in (("setconf_rc", setconf_rc), ("peers", peers), ("calls", "")):
      with open(os.path.join(tools, name), "w") as f:
        f.write(text)
    conf = os.path.join(tools, "tunnel.conf")
    with open(conf, "w") as f:
      f.write(FULL_FILE)
    return tools, tmp, conf

  def _read(self, *parts):
    with open(os.path.join(*parts)) as f:
      return f.read()

  def test_configure_strips_helper_lines_keeps_the_keys_and_removes_its_file(self):
    with tempfile.TemporaryDirectory() as d:
      tools, tmp, conf = self._folder(d)
      p = subprocess.run(rules.configure_command(tools, conf, tmp), capture_output=True, text=True, check=False)
      self.assertEqual(p.returncode, 0, p.stderr)
      seen = self._read(tools, "seen.conf")
      for gone in ("Address", "address", "DNS", "dns", "MTU", "Table", "PostUp", "SaveConfig"):
        self.assertNotIn(gone, seen)
      for kept in ("PrivateKey = ", "PublicKey = ", "AllowedIPs", "endpoint"):
        self.assertIn(kept, seen)
      self.assertEqual(os.listdir(tmp), [])
      self.assertTrue(self._read(tools, "tmpname").startswith(tmp))
      calls = self._read(tools, "calls").splitlines()
      self.assertEqual(calls[-1], f"set wg0 fwmark {rules.MARK} peer cHVibGljLWtleS1mb3ItdGVzdHMtb25seS0wMDAwMDA= persistent-keepalive 25")
      self.assertNotIn("ZmFrZS1wcml2YXRl", p.stdout + p.stderr + "\n".join(calls))

  def test_configure_fails_when_the_key_is_refused_and_still_removes_its_file(self):
    with tempfile.TemporaryDirectory() as d:
      tools, tmp, conf = self._folder(d, setconf_rc="3")
      p = subprocess.run(rules.configure_command(tools, conf, tmp), capture_output=True, text=True, check=False)
      self.assertEqual(p.returncode, 3)
      self.assertEqual(os.listdir(tmp), [])
      self.assertFalse(any(line.startswith("set ") for line in self._read(tools, "calls").splitlines()))

  def test_configure_fails_without_a_peer(self):
    with tempfile.TemporaryDirectory() as d:
      tools, tmp, conf = self._folder(d, peers="")
      self.assertNotEqual(subprocess.run(rules.configure_command(tools, conf, tmp), capture_output=True, check=False).returncode, 0)

  def test_configure_fails_without_a_place_for_its_file(self):
    with tempfile.TemporaryDirectory() as d:
      tools, _tmp, conf = self._folder(d)
      p = subprocess.run(rules.configure_command(tools, conf, os.path.join(d, "missing")), capture_output=True, check=False)
      self.assertNotEqual(p.returncode, 0)
      self.assertEqual(self._read(tools, "calls"), "")

  def test_run_again_it_sets_the_whole_file_again_and_never_names_the_endpoint(self):
    # this is how the tunnel is pointed at its endpoint again after the connection changed
    with tempfile.TemporaryDirectory() as d:
      tools, tmp, conf = self._folder(d)
      for _ in range(2):
        p = subprocess.run(rules.configure_command(tools, conf, tmp), capture_output=True, text=True, check=False)
        self.assertEqual(p.returncode, 0, p.stderr)
      calls = self._read(tools, "calls")
      self.assertEqual(sum(1 for line in calls.splitlines() if line.startswith("setconf ")), 2)
      self.assertIn("192.0.2.10:51821", self._read(tools, "seen.conf"))
      self.assertNotIn("192.0.2.10", calls)
      self.assertEqual(os.listdir(tmp), [])

  def test_a_configure_stopped_half_way_does_not_leave_the_key_behind(self):
    # the root-side timeout stops a hung command with a signal to the whole group
    with tempfile.TemporaryDirectory() as d:
      tools, tmp, conf = self._folder(d)
      with open(os.path.join(tools, "wg"), "w") as f:
        f.write(HANGING_WG)
      p = subprocess.Popen(rules.configure_command(tools, conf, tmp), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                           start_new_session=True)
      for _ in range(100):
        if os.path.exists(os.path.join(tools, "hung")):
          break
        time.sleep(0.05)
      self.assertEqual(len(os.listdir(tmp)), 1)   # the key file exists while the command hangs
      os.killpg(p.pid, signal.SIGTERM)
      self.assertNotEqual(p.wait(timeout=10), 0)
      self.assertEqual(os.listdir(tmp), [])


class TestProbe(unittest.TestCase):
  def test_one_marked_ping_to_the_probe_address(self):
    cmd = rules.probe_command()
    self.assertEqual(cmd[0], "ping")
    self.assertEqual(cmd[cmd.index("-m") + 1], str(rules.MARK))   # the mark is what lets it past the guard
    self.assertEqual(cmd[cmd.index("-c") + 1], "1")
    self.assertEqual(cmd[-1], rules.PROBE_ADDR)

  def test_not_before_the_tunnel_has_been_down_a_while(self):
    self.assertFalse(rules.probe_due(None, None))
    self.assertFalse(rules.probe_due(0.0, None))
    self.assertFalse(rules.probe_due(rules.PROBE_AFTER_S - 0.1, None))
    self.assertTrue(rules.probe_due(rules.PROBE_AFTER_S, None))

  def test_then_once_per_interval(self):
    self.assertFalse(rules.probe_due(500.0, 0.0))
    self.assertFalse(rules.probe_due(500.0, rules.PROBE_EVERY_S - 0.1))
    self.assertTrue(rules.probe_due(500.0, rules.PROBE_EVERY_S))

  def test_first_answer_is_there_before_the_screen_would_show_it(self):
    from openpilot.sunnypilot.home_tunnel import status_text
    self.assertLess(rules.PROBE_AFTER_S + rules.PROBE_WAIT_S, status_text.ICON_AFTER_S)


if __name__ == "__main__":
  unittest.main()
