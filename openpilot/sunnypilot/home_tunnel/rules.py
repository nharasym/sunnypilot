"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(home-tunnel): pure decisions and command lists for the home tunnel. No I/O here.

The tunnel is a userspace WireGuard interface (the kernel has none). Off a trusted Wi-Fi network the policy is
"tunnel or nothing": the routing rules stay installed whenever the feature wants the tunnel, and a rule of last
resort refuses traffic while the interface is missing, so nothing leaves directly.

Known limits:
  - a program running as root that ties its traffic to the Wi-Fi interface itself can still send IPv4 to that network.
    Ordinary programs cannot tie traffic to an interface on this kernel, IPv6 is refused by the last-resort rule, and on
    mobile data the firewall refuses everything but the tunnel's own packets;
  - the guard goes in at the manager's next look (TICK_S), so in the seconds after a trusted Wi-Fi is left, and in the
    first moments after the process starts, traffic can still leave directly;
  - a Wi-Fi network's own routes (anything but a default route) are honoured: local networks stay direct;
  - IPv6 is always sent into the tunnel, also with a peer file that has no IPv6 address (it then goes nowhere).

The private key is never handled here or in the daemon: the peer file is readable by root only, and only the root
shell commands touch it (public_fields_command, configure_command). The home address is in NO command line, root or
not: root command lines are logged, and every process's command line is sampled into drive logs. The root shell reads
it from the peer file, and the route lookups use a public address in its place.
"""
import dataclasses
import ipaddress
import math

IFACE = "wg0"
WIFI_IFACE = "wlan0"
MARK = 51820                  # fwmark on the tunnel's own packets: they use the real connection
TABLE = 51820                 # everything else is looked up here
PREF_LOCAL = 90               # main table, connected networks only (prefix length > 0)
PREF_TUNNEL = 100
PREF_REFUSE = 101             # what the tunnel's table did not take is refused, never sent directly
MOBILE_IFACES = ("ppp+", "wwan+")   # mobile data has no local network: only the tunnel's own packets may leave on it
FW_CHAIN = "HOMETUNNEL"       # names are looked up through the tunnel or not at all
SSH_CHAIN = "HOMETUNNELSSH"   # who at home may open ssh to the device through the tunnel; everybody else is dropped as before
SSH_PORT = 22
SSH_MIN_PREFIX = 16           # a home network, not half the internet
FIREWALL_CHECK_S = 30         # the firewall part of the guard needs root to read, so it is checked less often
MTU = 1280
KEEPALIVE_S = 25
HANDSHAKE_FRESH_S = 180       # a handshake is renewed every 2 minutes while traffic flows
RETRY_MIN_S = 5               # an interface that will not start is retried with a growing pause
RETRY_MAX_S = 60
CLOCK_SAVE_S = 30
CLOCK_AHEAD_S = 60
CLOCK_BACK_S = 120
STATE_STALE_S = 90            # the manager publishes at least every 30 s; older than this, the UI knows nothing
# The one check that leaves outside the tunnel (owner's call): while the tunnel is down, one ping to a public address
# tells "the connection works but home does not answer" from "no service". Home itself does not answer ping.
PROBE_ADDR = "8.8.8.8"
ROUTE_CHECK6 = "2000::"       # any public IPv6 address: only ever looked up in the device's own tables, nothing is sent to it
PROBE_AFTER_S = 20            # the tunnel must have been down this long before the first check
PROBE_EVERY_S = 30
PROBE_WAIT_S = 3

OFF = "off"                   # switch off
LOCAL = "trusted_wifi"        # switch on, on a trusted Wi-Fi network: no tunnel by design
NOT_SET_UP = "not_set_up"     # switch on, device files missing: behaves as off
TRYING = "trying"
CONNECTED = "connected"
FAULT = "fault"               # the guard could not be put in place: "tunnel or nothing" is not assured

_HELPER_KEYS = "Address|DNS|MTU|Table|PreUp|PostUp|PreDown|PostDown|SaveConfig"   # wg-quick's, not the interface's


@dataclasses.dataclass(frozen=True)
class Config:
  addresses: tuple[str, ...]
  dns: tuple[str, ...]
  peer_public_key: str
  endpoint: str               # address:port, never a name: a name could not be looked up with the guard in place


def _split(value: str) -> tuple[str, ...]:
  return tuple(part.strip() for part in value.split(",") if part.strip())


def parse_public_fields(text: str) -> Config:
  """Parse the peer file with its PrivateKey line already removed. Raises ValueError when a needed field is missing."""
  fields: dict[str, str] = {}
  for raw in text.splitlines():
    line = raw.strip()
    if not line or line.startswith(("#", "[")) or "=" not in line:
      continue
    key, value = line.split("=", 1)
    key = key.strip().lower()
    if key in ("privatekey", "presharedkey"):
      raise ValueError("secret line present")
    fields[key] = value.strip()
  addresses, dns = _split(fields.get("address", "")), _split(fields.get("dns", ""))
  public_key, endpoint = fields.get("publickey", ""), fields.get("endpoint", "")
  host, _, port = endpoint.rpartition(":")
  if not addresses or not public_key or not host or not port.isdigit():
    raise ValueError("peer file incomplete")
  ipaddress.ip_address(host.strip("[]"))   # ValueError for a name
  return Config(addresses, dns, public_key, endpoint)


def parse_trusted(text: str) -> frozenset[str]:
  return frozenset(line.strip() for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#"))


def parse_ssh_from(text: str) -> tuple[str, ...]:
  """The home networks that may open ssh to the device through the tunnel, one a line. Anything but a private IPv4 network of a sensible
  size is left out, and an empty list lets nobody in."""
  out = set()
  for line in text.splitlines():
    try:
      net = ipaddress.IPv4Network(line.split("#", 1)[0].strip())
    except ValueError:
      continue
    if net.is_private and net.prefixlen >= SSH_MIN_PREFIX:
      out.add(net)
  return tuple(str(net) for net in sorted(out))


def ssh_lines_left_out(text: str) -> int:
  """how many lines of the list say something that is no such network: for one line in the log, without the text"""
  said = [line for line in text.splitlines() if line.split("#", 1)[0].strip()]
  return sum(not parse_ssh_from(line) for line in said)


def want_tunnel(enabled: bool, installed: bool, wifi_name: str | None, trusted: frozenset[str], wifi_is_route: bool = True) -> bool:
  """No tunnel only on a trusted Wi-Fi that also carries the traffic: associated but still without a route (the first
  seconds at home) would otherwise send everything over mobile data directly."""
  on_trusted = wifi_name is not None and wifi_name in trusted and wifi_is_route
  return bool(enabled and installed and not on_trusted)


def state(enabled: bool, installed: bool, want: bool, handshake_age_s: float | None, guard_ok: bool = True) -> str:
  """guard_ok: wanted, every part of the guard is in place; not wanted, nothing of it is left."""
  if not guard_ok:
    return FAULT
  if not enabled:
    return OFF
  if not installed:
    return NOT_SET_UP
  if not want:
    return LOCAL
  if handshake_age_s is not None and 0 <= handshake_age_s < HANDSHAKE_FRESH_S:
    return CONNECTED
  return TRYING


def retry_pause(previous_s: float) -> float:
  return float(min(RETRY_MAX_S, max(RETRY_MIN_S, previous_s * 2)))


# -- the clock ----------------------------------------------------------------------------------------------------------
def clock_target(now_s: float, saved_s: float | None, max_s: float = math.inf) -> float | None:
  """A handshake timestamp must be newer than the last accepted one. The device boots at a fixed past date. A saved time
  past max_s is not believed: one handshake from the far future and home refuses every later one."""
  if saved_s is None or not math.isfinite(saved_s) or now_s >= saved_s or saved_s + CLOCK_AHEAD_S > max_s:
    return None
  return saved_s + CLOCK_AHEAD_S


def clock_to_save(now_s: float, saved_s: float | None, synced: bool = False, max_s: float = math.inf) -> float | None:
  """The saved time moves forward. It only moves back when the network time service has confirmed an earlier time."""
  if not math.isfinite(now_s) or now_s > max_s:
    return None
  if saved_s is None or not math.isfinite(saved_s) or now_s > saved_s:
    return now_s
  if synced and now_s < saved_s - CLOCK_BACK_S:
    return now_s
  return None


def clock_sync_command() -> list[str]:
  return ["timedatectl", "show", "-p", "NTPSynchronized", "--value"]


def clock_synced(output: str) -> bool:
  return output.strip() == "yes"


# -- the peer file ------------------------------------------------------------------------------------------------------
def is_v6(addr: str) -> bool:
  return ":" in addr


def endpoint_host(cfg: Config) -> str:
  return cfg.endpoint.rsplit(":", 1)[0].strip("[]")


def public_fields_command(conf_path: str) -> list[str]:
  return ["grep", "-viE", "^[[:space:]]*(PrivateKey|PresharedKey)", conf_path]


def configure_command(tool_dir: str, conf_path: str, tmp_dir: str = "/dev/shm") -> list[str]:
  """Root shell: the key goes peer file -> root-only tmpfs file -> the interface, and the tmpfs file is removed. Then the
  mark and the keepalive, with the peer's key read back from the interface so it is in no command line.
  Run again, it points the tunnel at its endpoint again (the tunnel program sticks to the connection it first used): the
  address comes from the peer file, never from a command line."""
  script = " ".join([
    'T=$(mktemp "$6/ht.XXXXXX") || exit 1;',
    # a command stopped half way (the root-side timeout) must not leave the key behind
    """trap 'rm -f "$T"' EXIT; trap 'exit 1' HUP INT TERM;""",
    'chmod 600 "$T" || exit 1;',
    f'grep -viE "^[[:space:]]*({_HELPER_KEYS})[[:space:]]*=" "$1" > "$T";',
    '"$2/wg" setconf "$3" "$T"; RC=$?; rm -f "$T"; [ $RC = 0 ] || exit $RC;',
    'PK=$("$2/wg" show "$3" peers | head -n 1); [ -n "$PK" ] || exit 1;',
    'exec "$2/wg" set "$3" fwmark "$4" peer "$PK" persistent-keepalive "$5"',
  ])
  return ["sh", "-c", script, "sh", conf_path, tool_dir, IFACE, str(MARK), str(KEEPALIVE_S), tmp_dir]


# -- the guard: routing -------------------------------------------------------------------------------------------------
def _guard_parts(fam: str) -> list[list[str]]:
  # a rule, not a route in the tunnel's table, refuses: a route there is skipped by traffic tied to another interface
  return [
    ["ip", fam, "rule", "add", "pref", str(PREF_LOCAL), "lookup", "main", "suppress_prefixlength", "0"],
    ["ip", fam, "rule", "add", "pref", str(PREF_REFUSE), "not", "fwmark", str(MARK), "unreachable"],
    ["ip", fam, "rule", "add", "pref", str(PREF_TUNNEL), "not", "fwmark", str(MARK), "lookup", str(TABLE)],
  ]


def guard_commands() -> list[list[str]]:
  """Installed first: from here on traffic uses the tunnel or is refused."""
  return _guard_parts("-4") + _guard_parts("-6")


def guard_check_commands() -> list[list[str]]:
  """No root needed. Output order: IPv4 rules, IPv4 table, IPv6 rules, IPv6 table."""
  out = []
  for fam in ("-4", "-6"):
    out.append(["ip", fam, "rule", "show"])
    out.append(["ip", fam, "route", "show", "table", str(TABLE)])
  return out


def _rules_at(rule_text: str, pref: int) -> list[list[str]]:
  out = []
  for line in rule_text.splitlines():
    number, sep, rest = line.partition(":")
    if sep and number.strip() == str(pref):
      out.append(rest.split())
  return out


def _after(words: list[str], name: str) -> str:
  return words[words.index(name) + 1] if name in words and words.index(name) + 1 < len(words) else ""


def _is_local_rule(words: list[str]) -> bool:
  return _after(words, "lookup") == "main" and _after(words, "suppress_prefixlength") == "0"


def _not_our_mark(words: list[str]) -> bool:
  try:
    return "not" in words and int(_after(words, "fwmark").split("/")[0], 0) == MARK
  except ValueError:
    return False


def _is_tunnel_rule(words: list[str]) -> bool:
  return _not_our_mark(words) and _after(words, "lookup") == str(TABLE)


def _is_refuse_rule(words: list[str]) -> bool:
  return _not_our_mark(words) and "unreachable" in words


def _has_tunnel_route(route_text: str) -> bool:
  return any(line.split()[:3] == ["default", "dev", IFACE] for line in route_text.splitlines())


def guard_missing(rules4: str, table4: str, rules6: str, table6: str) -> list[list[str]]:
  """The guard commands still needed, in install order. Adding only these leaves no moment without the guard."""
  out = []
  for fam, rule_text in (("-4", rules4), ("-6", rules6)):
    local, refuse, tunnel = _guard_parts(fam)
    if not any(_is_local_rule(w) for w in _rules_at(rule_text, PREF_LOCAL)):
      out.append(local)
    if not any(_is_refuse_rule(w) for w in _rules_at(rule_text, PREF_REFUSE)):
      out.append(refuse)
    if not any(_is_tunnel_rule(w) for w in _rules_at(rule_text, PREF_TUNNEL)):
      out.append(tunnel)
  return out


def guard_present(rules4: str, table4: str, rules6: str, table6: str) -> bool:
  """Anything of the guard still there (a second copy of a rule counts): the network is not back to normal."""
  for rule_text, table_text in ((rules4, table4), (rules6, table6)):
    if any(_rules_at(rule_text, pref) for pref in (PREF_LOCAL, PREF_TUNNEL, PREF_REFUSE)) or table_text.strip():
      return True
  return False


def guard_down_commands() -> list[list[str]]:
  out = []
  for fam in ("-4", "-6"):
    out.append(["ip", fam, "rule", "del", "pref", str(PREF_TUNNEL)])
    out.append(["ip", fam, "rule", "del", "pref", str(PREF_REFUSE)])
    out.append(["ip", fam, "rule", "del", "pref", str(PREF_LOCAL)])
    out.append(["ip", fam, "route", "flush", "table", str(TABLE)])
  return out


# -- the guard: firewall ------------------------------------------------------------------------------------------------
def _firewall_rules() -> list[list[str]]:
  """Each as [tool, chain, *match]. On mobile data only the tunnel's own packets leave. Names are refused unless they go
  through the tunnel or stay on the device: the resolver of an untrusted Wi-Fi sits on the local network, which the
  routing guard lets through by design. New inbound connections from the tunnel side are dropped, but for ssh from the
  networks in ssh_commands."""
  out = []
  for tool in ("iptables", "ip6tables"):
    out.append([tool, FW_CHAIN, "-o", "lo", "-j", "RETURN"])
    out.append([tool, FW_CHAIN, "-o", IFACE, "-j", "RETURN"])
    for mobile in MOBILE_IFACES:
      out.append([tool, FW_CHAIN, "-o", mobile, "-m", "mark", "!", "--mark", str(MARK), "-j", "REJECT"])
    out.append([tool, FW_CHAIN, "-p", "udp", "--dport", "53", "-j", "REJECT"])
    out.append([tool, FW_CHAIN, "-p", "tcp", "--dport", "53", "-j", "REJECT"])
    out.append([tool, FW_CHAIN, "-p", "tcp", "--dport", "853", "-j", "REJECT"])
    out.append([tool, "OUTPUT", "-j", FW_CHAIN])
  out.append(["iptables", "INPUT", "-i", IFACE, "-j", "DROP"])   # after the stock "accept established" rule
  out.append(["ip6tables", "INPUT", "-i", IFACE, "-m", "state", "--state", "NEW", "-j", "DROP"])
  return out


def firewall_commands() -> list[list[str]]:
  out = [[tool, "-w", "-N", FW_CHAIN] for tool in ("iptables", "ip6tables")]
  for tool, chain, *match in _firewall_rules():
    out.append([tool, "-w", "-I" if chain == "OUTPUT" else "-A", chain, *match])
  return out


def _firewall_tests() -> list[str]:
  return [" ".join([tool, "-w", "-C", chain, *match, "2>/dev/null"]) for tool, chain, *match in _firewall_rules()]


def firewall_check_command() -> list[str]:
  """Root shell, exit 0 when every rule is in place."""
  return ["sh", "-c", " && ".join(_firewall_tests())]


def firewall_any_command() -> list[str]:
  """Root shell, exit 0 when anything of it is still there."""
  chains = [f"{tool} -w -S {chain} >/dev/null 2>&1" for tool, chain in (("iptables", FW_CHAIN), ("ip6tables", FW_CHAIN), ("iptables", SSH_CHAIN))]
  return ["sh", "-c", " || ".join(_firewall_tests() + chains)]


def firewall_down_commands() -> list[list[str]]:
  out = ssh_down_commands()
  for tool, chain, *match in _firewall_rules():
    if chain != FW_CHAIN:
      out.append([tool, "-w", "-D", chain, *match])
  for tool in ("iptables", "ip6tables"):
    out.append([tool, "-w", "-F", FW_CHAIN])
    out.append([tool, "-w", "-X", FW_CHAIN])
  return out


# -- ssh from home ------------------------------------------------------------------------------------------------------
# A chain of its own in front of the drop rule: whatever goes wrong with it, the drop rule is what is left.
_SSH_JUMP = ["INPUT", "-i", IFACE, "-p", "tcp", "--dport", str(SSH_PORT), "-j", SSH_CHAIN]


def ssh_commands(networks: tuple[str, ...]) -> list[list[str]]:
  out = [["iptables", "-w", "-N", SSH_CHAIN]]
  out += [["iptables", "-w", "-A", SSH_CHAIN, "-s", net, "-j", "ACCEPT"] for net in networks]
  return out + [["iptables", "-w", "-I", *_SSH_JUMP]]   # last, and at the top: the drop rule is appended


def ssh_check_command(networks: tuple[str, ...]) -> list[str]:
  """Root shell, exit 0 when exactly this is in place."""
  want = "\n".join([f"-N {SSH_CHAIN}"] + [f"-A {SSH_CHAIN} -s {net} -j ACCEPT" for net in networks])
  return ["sh", "-c", f'{" ".join(["iptables", "-w", "-C", *_SSH_JUMP])} 2>/dev/null && [ "$(iptables -w -S {SSH_CHAIN} 2>/dev/null)" = "$1" ]', "sh", want]


def ssh_down_commands() -> list[list[str]]:
  return [["iptables", "-w", "-D", *_SSH_JUMP], ["iptables", "-w", "-F", SSH_CHAIN], ["iptables", "-w", "-X", SSH_CHAIN]]


def ssh_gone_command() -> list[str]:
  """Root shell, prints "gone" when there is no such chain (one that a rule still leads to cannot be deleted). In words, because a command
  that could not be run, or did not end, also has an exit code: iptables says 1 for "no such chain", 4 for a lock it did not get."""
  return ["sh", "-c", f"iptables -w -S {SSH_CHAIN} >/dev/null 2>&1; [ $? -eq 1 ] && echo gone"]


# -- the interface ------------------------------------------------------------------------------------------------------
def interface_commands(cfg: Config, tool_dir: str, conf_path: str) -> list[list[str]]:
  # setsid: the tunnel program backgrounds itself and must not hang off the terminal of the command that started it
  out = [
    ["setsid", "-w", "env", "LOG_LEVEL=silent", f"{tool_dir}/wireguard-go", IFACE],
    configure_command(tool_dir, conf_path),
  ]
  for addr in cfg.addresses:
    out.append(["ip", "-6" if is_v6(addr) else "-4", "addr", "add", addr, "dev", IFACE])
  out.append(["ip", "link", "set", "mtu", str(MTU), "up", "dev", IFACE])
  for fam in ("-4", "-6"):
    out.append(["ip", fam, "route", "add", "default", "dev", IFACE, "table", str(TABLE)])
  if cfg.dns:
    out.append(["resolvectl", "dns", IFACE, *cfg.dns])
    out.append(["resolvectl", "domain", IFACE, "~."])
    out.append(["resolvectl", "default-route", IFACE, "true"])
  return out


def interface_down_commands() -> list[list[str]]:
  return [
    ["ip", "link", "del", IFACE],
    ["pkill", "-x", "wireguard-go"],
    ["rm", "-f", f"/var/run/wireguard/{IFACE}.sock"],
  ]


def interface_link_command() -> list[str]:
  return ["ip", "link", "show", IFACE]


def interface_healthy(link_present: bool, table4: str, table6: str, handshake_output: str | None) -> bool:
  """Built all the way: the link, its two default routes, and a peer on it. Anything less is torn down and rebuilt."""
  if not link_present or handshake_output is None:
    return False
  has_peer = any(len(line.split()) == 2 for line in handshake_output.splitlines())
  return has_peer and _has_tunnel_route(table4) and _has_tunnel_route(table6)


def underlay_command(cfg: Config) -> list[str]:
  """Which connection the tunnel's own packets take (the tunnel program sticks to the first one it used). A public
  address stands in for the home one, which must be in no command line; the answer is the same, since nothing but the
  default route leads to either. A lookup in the device's own tables: nothing is sent. No root."""
  v6 = is_v6(endpoint_host(cfg))
  return ["ip", "-6" if v6 else "-4", "route", "get", ROUTE_CHECK6 if v6 else PROBE_ADDR, "mark", str(MARK)]


def underlay_key(route_get_output: str) -> str:
  words = route_get_output.split()
  return f"{_after(words, 'dev')}|{_after(words, 'src')}"


def route_is_wifi(route_get_output: str) -> bool:
  return _after(route_get_output.split(), "dev") == WIFI_IFACE


def handshake_command(tool_dir: str) -> list[str]:
  return [f"{tool_dir}/wg", "show", IFACE, "latest-handshakes"]


def handshake_stamp(output: str) -> int | None:
  """The tunnel program's own time of the last handshake (its wall clock, whole seconds), or None for none yet."""
  for line in output.splitlines():
    parts = line.split()
    if len(parts) == 2 and parts[1].isdigit() and int(parts[1]) > 0:
      return int(parts[1])
  return None


def handshake_seen(prev_stamp: int | None, prev_at: float | None, stamp: int | None, wall_now_s: float, mono_now_s: float,
                   last_look_s: float | None) -> tuple[int | None, float | None]:
  """-> (stamp, when that handshake happened on the steady clock). Freshness is judged on the steady clock because the
  wall clock is stepped (the saved guess, then network time) while the first handshake of a boot is still fresh, and the
  stamp does not move with it: by the wall clock a working tunnel would read as hours old.
  A stamp not seen before is a handshake made since the last look, so it is never older than that look."""
  if stamp is None:
    return None, None
  if stamp == prev_stamp and prev_at is not None:
    return prev_stamp, prev_at
  age = max(wall_now_s - stamp, 0.0)
  if last_look_s is not None:
    age = min(age, max(mono_now_s - last_look_s, 0.0))
  return stamp, mono_now_s - age


# -- the direct check ---------------------------------------------------------------------------------------------------
def probe_command() -> list[str]:
  """One ping carrying the tunnel's mark, so it takes the real connection like the tunnel's own packets do. It needs the
  tunnel interface to exist: with only the backstop route the answer is refused on its way in (reverse-path check)."""
  return ["ping", "-n", "-m", str(MARK), "-c", "1", "-W", str(PROBE_WAIT_S), PROBE_ADDR]


def probe_due(down_for_s: float | None, since_last_s: float | None) -> bool:
  if down_for_s is None or down_for_s < PROBE_AFTER_S:
    return False
  return since_last_s is None or since_last_s >= PROBE_EVERY_S


# -- Wi-Fi --------------------------------------------------------------------------------------------------------------
def wifi_name_command() -> list[str]:
  return ["nmcli", "-t", "-f", "ACTIVE,SSID", "dev", "wifi", "list", "--rescan", "no"]


def wifi_name(output: str) -> str | None:
  for line in output.splitlines():
    if line.startswith("yes:"):
      return line[4:].replace("\\:", ":")
  return None



# -- processes that run while parked ---------------------------------------------------------------------------------------
RESPAWN_PARKED = ("ubloxd", "pigeond", "home_tunneld", "car_routerd")
RESPAWN_PARKED_S = 30.0


def respawn_parked(name: str, started: bool, dead: bool, since_last_s: float) -> bool:
  """The manager never starts a dead process again; the start of each drive did that for the GPS processes, which now
  stay up between drives. One of these that died while parked is started again, at most every RESPAWN_PARKED_S.
  While driving nothing changes."""
  return name in RESPAWN_PARKED and not started and dead and since_last_s >= RESPAWN_PARKED_S
