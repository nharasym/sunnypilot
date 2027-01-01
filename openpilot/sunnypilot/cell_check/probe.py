"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(cell-check): the part that talks to the network. cell_checkd.py starts it once per drive, as root and without the rest of openpilot
(python -I -S): only root may tie a connection to the Wi-Fi and mark it past the home tunnel. It does one thing for each word it reads and
answers with one line of JSON; it decides nothing. When its input ends, because cell_checkd has gone, it ends too. A word that hangs is ended
by the alarm, and the program with it.

  line    how long a connection to a public address takes
  hop     the second router on the way out: the modem's address, or another one
  signal  what the modem says of its signal (Netgear Nighthawk M6 family; needs its admin password in the owner's file)
  upload  how long BYTES of noise take to a public speed test, if the way out leads over the modem before and after it

What goes out: nothing about the car, the owner or the place. What comes back from the modem is cut down here to signal, band and cell; its
serial numbers, phone number and address never leave this file, and no error text does either, only the kind of error.
"""
import base64
import http.client
import json
import os
import signal
import socket
import ssl
import struct
import subprocess
import sys
import time
import urllib.parse

ADDR = "1.1.1.1"              # answers the connection, the hop and, over https, the name question: the home tunnel refuses port 53 to everybody
CA_FILE = "/etc/ssl/certs/ca-certificates.crt"
SPEED_HOST = "speed.cloudflare.com"
SPEED_PATH = "/__up"
BYTES = 1_000_000
LINE_S, HOP_S, MODEM_S = 3, 2, 4
MODEM_ALL_S = 15              # all the modem's pages for one look together
UPLOAD_S = 20                 # the noise and its answer together
ALARM_S = {"line": 6, "hop": 6, "signal": 30, "upload": 60}
CHUNK = 16384
NOT_MODEM = "NotModem"
NO_VALUE = -32768             # the modem's word for "none"
REDIRECTS = (301, 302, 303, 307, 308)


def conf(path: str) -> dict[str, str]:
  """one "name = value" a line: modem = its address, password = its admin password"""
  got = {}
  with open(path, encoding="utf-8") as f:
    for row in f.read(4096).splitlines():
      name, sep, value = row.partition("=")
      if sep and not row.lstrip().startswith("#"):
        got[name.strip()] = value.strip()
  return got


class Net:
  """connections over the Wi-Fi only, past the home tunnel"""

  def __init__(self, iface: str, mark: int):
    self.iface, self.mark = iface, mark

  def _tie(self, s: socket.socket) -> None:
    s.setsockopt(socket.SOL_SOCKET, 25, self.iface.encode() + b"\0")     # SO_BINDTODEVICE
    s.setsockopt(socket.SOL_SOCKET, 36, self.mark)                       # SO_MARK

  def connect(self, host: str, port: int, timeout: float) -> socket.socket:
    s = socket.socket()
    try:
      s.settimeout(timeout)
      self._tie(s)
      s.connect((host, port))
    except BaseException:
      s.close()
      raise
    return s


# -- line, hop -------------------------------------------------------------------------------------------------------------------------
def line(net) -> dict:
  t = time.monotonic()
  net.connect(ADDR, 443, LINE_S).close()
  return {"ms": (time.monotonic() - t) * 1e3}


def hop_address(output: str) -> str:
  """`ping` with a life of two routers: "From 192.0.2.1 icmp_seq=1 Time to live exceeded" names the second. One that has no network itself says
  "Destination Net Unreachable" in the same place: the way out leads over it all the same"""
  for row in output.splitlines():
    words = row.split()
    if len(words) > 1 and words[0] == "From" and ("live exceeded" in row or "Unreachable" in row):
      return words[1].strip(":")
  return ""


def hop(net, run=subprocess.run) -> dict:
  p = run(["ping", "-n", "-I", net.iface, "-m", str(net.mark), "-t", "2", "-c", "1", "-W", str(HOP_S), ADDR], capture_output=True, text=True,
          timeout=HOP_S + 2, check=False)
  return {"hop": hop_address(p.stdout)}


# -- upload ----------------------------------------------------------------------------------------------------------------------------
def name_question(host: str, number: int) -> bytes:
  return struct.pack(">6H", number, 0x0100, 1, 0, 0, 0) + b"".join(bytes([len(p)]) + p.encode() for p in host.split(".")) + b"\0" + struct.pack(">2H", 1, 1)


def _past_name(d: bytes, i: int) -> int:
  while d[i]:
    if d[i] >= 0xC0:
      return i + 2
    i += d[i] + 1
  return i + 1


def name_answer(d: bytes, number: int) -> str:
  """the first IPv4 address in the answer; raises without one"""
  got, flags, questions, answers = struct.unpack(">4H", d[:8])
  if got != number or not flags & 0x8000:
    raise ValueError
  i = 12
  for _ in range(questions):
    i = _past_name(d, i) + 4
  for _ in range(answers):
    i = _past_name(d, i)
    kind, _, _, size = struct.unpack(">2HIH", d[i:i + 10])
    i += 10
    if kind == 1 and size == 4:
      return socket.inet_ntoa(d[i:i + 4])
    i += size
  raise ValueError


def context() -> ssl.SSLContext:
  c = ssl.create_default_context()
  if not c.cert_store_stats()["x509_ca"] and os.path.exists(CA_FILE):
    c.load_verify_locations(CA_FILE)
  return c


def _https(net, address: str, name: str, wrap) -> http.client.HTTPConnection:
  """a connection whose every step ends after LINE_S; it checks that the other side is `name`"""
  raw = net.connect(address, 443, LINE_S)
  try:
    c = http.client.HTTPConnection(name, timeout=LINE_S)
    c.sock = wrap(raw, server_hostname=name)
    c.sock.settimeout(LINE_S)
  except BaseException:
    raw.close()
    raise
  return c


def address_of(net, host: str, wrap) -> str:
  number = int.from_bytes(os.urandom(2), "big")
  question = base64.urlsafe_b64encode(name_question(host, number)).decode().rstrip("=")
  c = _https(net, ADDR, ADDR, wrap)
  try:
    c.request("GET", f"/dns-query?dns={question}", headers={"Accept": "application/dns-message"})
    return name_answer(c.getresponse().read(4096), number)
  finally:
    c.close()


def upload(net, modem: str, size: int = BYTES, wrap=None, look=hop) -> dict:
  """from the first byte of the noise until the test has answered for all of it. The time to connect is not in it"""
  if not modem or look(net)["hop"] != modem:
    return {"error": NOT_MODEM}
  wrap = wrap or context().wrap_socket
  noise = os.urandom(size)
  c = _https(net, address_of(net, SPEED_HOST, wrap), SPEED_HOST, wrap)

  def left() -> float:
    s = UPLOAD_S - (time.monotonic() - t)
    if s <= 0:
      raise TimeoutError
    return s

  try:
    t = time.monotonic()
    c.putrequest("POST", SPEED_PATH)
    c.putheader("Content-Type", "application/octet-stream")
    c.putheader("Content-Length", str(size))
    c.endheaders()
    for i in range(0, size, CHUNK):
      c.sock.settimeout(left())
      c.sock.sendall(noise[i:i + CHUNK])
    c.sock.settimeout(left())
    status = c.getresponse().status
    s = time.monotonic() - t
  finally:
    c.close()
  if look(net)["hop"] != modem:
    return {"error": NOT_MODEM}                  # the router changed its way out meanwhile
  return {"bytes": size, "s": s} if status == 200 else {"error": f"status {status}"}


# -- signal ----------------------------------------------------------------------------------------------------------------------------
class Refused(Exception):
  """the modem does not take the password, or takes it and lets nobody in"""


class Modem:
  """Netgear Nighthawk M6 family, by its own web page's address (github.com/pschmitt/homeassistant-netgear-m6, docs/protocol.md). It knows one
  admin at a time: cell_checkd asks rarely after it had to log in again, so that the owner can use the page."""

  def __init__(self, net, host: str, password: str):
    self.net, self.host, self.password = net, host, password
    self.cookies: dict[str, str] = {}
    self.until = float("inf")

  def _wait(self) -> float:
    left = self.until - time.monotonic()
    if left <= 0:
      raise TimeoutError
    return min(MODEM_S, left)

  def _ask(self, method: str, path: str, form: dict | None = None) -> tuple[int, str, bytes]:
    c = http.client.HTTPConnection(self.host, timeout=MODEM_S)
    c.sock = self.net.connect(self.host, 80, self._wait())
    try:
      head = {"Cookie": "; ".join(f"{k}={v}" for k, v in self.cookies.items())} if self.cookies else {}
      body = None
      if form is not None:
        body, head["Content-Type"] = urllib.parse.urlencode(form), "application/x-www-form-urlencoded"
      c.request(method, path, body, head)
      r = c.getresponse()
      for name, value in r.getheaders():
        if name.lower() == "set-cookie":
          k, sep, v = value.split(";")[0].partition("=")
          if sep:
            self.cookies[k.strip()] = v.strip()
      return r.status, r.getheader("Location") or "", r.read(1_000_000)
    finally:
      c.close()

  def _model(self) -> dict:
    path = "/model.json?internalapi=1"
    for _ in range(5):
      status, where, body = self._ask("GET", path)
      if status in REDIRECTS and where:
        to = urllib.parse.urlsplit(urllib.parse.urljoin(f"http://{self.host}{path}", where))
        if to.hostname != self.host:
          raise ValueError                       # the cookie and the password go to the modem alone
        path = to.path + (f"?{to.query}" if to.query else "")
        continue
      got = json.loads(body)
      if status != 200 or not isinstance(got, dict):
        raise ValueError
      return got
    raise ValueError

  @staticmethod
  def _admin(model: dict) -> bool:
    return model["session"].get("userRole") == "Admin"

  def read(self) -> dict:
    self.until = time.monotonic() + MODEM_ALL_S
    model, logged_in = self._model(), False
    if not self._admin(model):
      _, where, _ = self._ask("POST", "/Forms/config", {"ok_redirect": "/index.html", "err_redirect": "/index.html?loginFailed",
                                                        "session.password": self.password, "token": model["session"]["secToken"]})
      if "loginFailed" in where:
        raise Refused
      model, logged_in = self._model(), True
      if not self._admin(model):
        raise Refused                            # locked, or somebody else is its admin: the password is not sent again and again
    return {**signal_of(model), "login": logged_in}


def _section(d, name: str) -> dict:
  got = d.get(name)
  return got if isinstance(got, dict) else {}


def _number(value) -> int | None:
  try:
    n = int(value)
  except (TypeError, ValueError):
    return None
  return None if n == NO_VALUE else n


def _bands(rows) -> list[int]:
  """the main one first"""
  rows = [r for r in rows if isinstance(r, dict) and _number(r.get("band"))] if isinstance(rows, list) else []
  return [int(r["band"]) for r in sorted(rows, key=lambda r: not r.get("isPcc"))]


def signal_of(model: dict) -> dict:
  """only what is named here goes on"""
  w = _section(model, "wwan")
  s = _section(w, "signalStrength")
  out = {"tech": str(w.get("connectionText") or "")[:16], "operator": str(w.get("registerNetworkDisplay") or "")[:32],
         "lte": _bands(w.get("lteBandInfo")), "nr": _bands(w.get("nr5gBandInfo")), "cell": _number(_section(model, "wwanadv").get("cellId")),
         "temp": _number(_section(model, "general").get("devTemperature"))}
  for name, key in (("bars", "bars"), ("rsrp", "rsrp"), ("rsrq", "rsrq"), ("sinr", "sinr"), ("nrRsrp", "nr5gRsrp"), ("nrRsrq", "nr5gRsrq"),
                    ("nrSinr", "nr5gSinr")):
    out[name] = _number(s.get(key))
  return out


# -- the loop --------------------------------------------------------------------------------------------------------------------------
def answer(word: str, net, modem, address: str = "") -> dict:
  try:
    if word == "signal":
      got = modem.read() if modem is not None else {"error": "no password"}
    elif word == "upload":
      got = upload(net, address)
    else:
      got = {"line": line, "hop": hop}[word](net)
  except Exception as e:
    got = {"error": type(e).__name__}            # the kind alone: a text could carry an address
  return {"word": word, **got}


def main(argv: list[str]) -> None:
  iface, mark, path = argv
  net = Net(iface, int(mark))
  try:
    got = conf(path)
  except (OSError, ValueError):
    got = {}
  address = got.get("modem", "")
  modem = Modem(net, address, got["password"]) if address and got.get("password") else None
  for row in sys.stdin:
    word = row.strip()
    if word in ALARM_S:
      signal.alarm(ALARM_S[word])
      got = answer(word, net, modem, address)
      signal.alarm(0)
      print(json.dumps(got), flush=True)


if __name__ == "__main__":
  main(sys.argv[1:])
