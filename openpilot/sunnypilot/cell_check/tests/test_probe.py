"""HL-FEAT(cell-check): the network part, against servers on this machine. Nothing leaves it."""
import http.server
import io
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import types
import unittest
import urllib.parse
from unittest import mock

from openpilot.sunnypilot.cell_check import probe as P

PASSWORD = "se=cret & pw"
MODEL = {
  "general": {"IMEI": "350000000000001", "FSN": "FSN1", "devTemperature": 53},
  "sim": {"iccid": "8949000000000000001", "phoneNumber": "15550001111"},
  "wwan": {"connectionText": "LTE", "registerNetworkDisplay": "Test Telecom", "IP": "10.1.2.3",
           "signalStrength": {"bars": 4, "rsrp": -102, "rsrq": -16, "sinr": 5, "nr5gRsrp": -32768, "nr5gRsrq": "-11", "nr5gSinr": None},
           "lteBandInfo": [{"band": 12, "isPcc": False}, {"band": 66, "isPcc": True}, {"band": None}], "nr5gBandInfo": [{"band": None}]},
  "wwanadv": {"cellId": 1234567},
}


class FakeModem(http.server.BaseHTTPRequestHandler):
  """the documented steps: a cookie by way of a redirect, Guest without a login, a redirect after the login"""
  admin: set[str] = set()
  logins: list[dict] = []
  away = None

  def log_message(self, *a):
    pass

  def _send(self, status, body=b"", **head):
    self.send_response(status)
    for k, v in head.items():
      self.send_header(k.replace("_", "-"), v)
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def _session(self):
    return dict(p.strip().partition("=")[::2] for p in (self.headers.get("Cookie") or "").split(";")).get("sessionId")

  def do_GET(self):
    if self.away:
      return self._send(302, Location=self.away)
    if self.path.startswith("/sess_cd_tmp"):
      return self._send(302, Location="/model.json?internalapi=1", Set_Cookie="sessionId=s1; path=/; HttpOnly")
    if self._session() is None:
      return self._send(302, Location="/sess_cd_tmp?op=%2F&oq=internalapi%3D1")
    if self._session() in self.admin:
      return self._send(200, json.dumps({"session": {"userRole": "Admin", "secToken": "t1"}, **MODEL}).encode())
    return self._send(200, json.dumps({"session": {"userRole": "Guest", "secToken": "t1"}}).encode())

  def do_POST(self):
    form = dict(urllib.parse.parse_qsl(self.rfile.read(int(self.headers["Content-Length"])).decode()))
    self.logins.append({"path": self.path, **form})
    if form.get("session.password") == PASSWORD and form.get("token") == "t1":
      self.admin.add(self._session())
      return self._send(302, Location=form["ok_redirect"])
    return self._send(302, Location=form["err_redirect"])


class FakeSpeed(http.server.BaseHTTPRequestHandler):
  status, got = 200, []

  def log_message(self, *a):
    pass

  def do_POST(self):
    body = self.rfile.read(int(self.headers["Content-Length"]))
    self.got.append((self.path, len(body), {k.lower(): v for k, v in self.headers.items()}))
    self.send_response(self.status)
    self.send_header("Content-Length", "0")
    self.end_headers()


def serve(case, handler):
  s = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
  threading.Thread(target=s.serve_forever, daemon=True).start()
  case.addCleanup(s.server_close)
  case.addCleanup(s.shutdown)
  return s.server_address[1]


class HereNet:
  """every connection goes to a server of the test"""
  iface, mark = "wlan0", 51820

  def __init__(self, port, answer=b""):
    self.port, self.answer, self.asked = port, answer, []

  def connect(self, host, port, timeout):
    self.asked.append((host, port))
    return socket.create_connection(("127.0.0.1", self.port), timeout)

  def ask(self, host, port, question, timeout):
    self.asked.append((host, port))
    return question[:2] + b"\x81\x80" + b"\0\1\0\2\0\0\0\0" + question[12:] + self.answer


CNAME = b"\xc0\x0c" + struct.pack(">2HIH", 5, 1, 60, 4) + b"\1a\xc0\x0c"
A = b"\xc0\x0c" + struct.pack(">2HIH", 1, 1, 60, 4) + bytes([192, 0, 2, 7])


class TestModem(unittest.TestCase):
  def setUp(self):
    self.handler = type("H", (FakeModem,), {"admin": set(), "logins": [], "away": None})
    self.net = HereNet(serve(self, self.handler))

  def test_it_logs_in_once_and_keeps_only_what_is_wanted(self):
    m = P.Modem(self.net, "192.0.2.1", PASSWORD)
    got = m.read()
    self.assertEqual(got, {"tech": "LTE", "operator": "Test Telecom", "lte": [66, 12], "nr": [], "cell": 1234567, "temp": 53, "bars": 4, "rsrp": -102,
                           "rsrq": -16, "sinr": 5, "nrRsrp": None, "nrRsrq": -11, "nrSinr": None, "login": True})
    for secret in ("350000000000001", "FSN1", "8949", "1555", "10.1.2.3", PASSWORD):
      self.assertNotIn(secret, json.dumps(got))
    self.assertFalse(m.read()["login"])
    self.assertEqual([(x["path"], x["token"]) for x in self.handler.logins], [("/Forms/config", "t1")])
    self.handler.admin.clear()                                  # the owner opened the page
    self.assertTrue(m.read()["login"])

  def test_a_wrong_password(self):
    m = P.Modem(self.net, "192.0.2.1", "nope")
    self.assertRaises(P.Refused, m.read)
    self.assertEqual(P.answer("signal", self.net, m), {"word": "signal", "error": "Refused"})

  def test_it_never_follows_to_another_host_or_forever(self):
    for away in ("http://198.51.100.9/model.json", "/model.json?internalapi=1"):
      self.handler.away = away
      self.net.asked.clear()
      self.assertRaises(ValueError, P.Modem(self.net, "192.0.2.1", PASSWORD).read)
      self.assertEqual({h for h, _ in self.net.asked}, {"192.0.2.1"})
      self.assertEqual(self.handler.logins, [])

  def test_a_bare_document(self):
    self.assertEqual(P.signal_of({"wwan": {"signalStrength": 3, "lteBandInfo": "x"}, "general": None})["lte"], [])


class TestLine(unittest.TestCase):
  def test_line(self):
    net = HereNet(serve(self, FakeSpeed))
    self.assertGreater(P.line(net)["ms"], 0)
    self.assertEqual(net.asked, [("1.1.1.1", 443)])
    net.port = 1                                                # nobody there
    self.assertEqual(P.answer("line", net, None), {"word": "line", "error": "ConnectionRefusedError"})

  def test_hop(self):
    gone = "PING 1.1.1.1 (1.1.1.1) 56(84) bytes of data.\nFrom 192.0.2.1 icmp_seq=1 %s\n\n--- 1.1.1.1 ping statistics ---\n"
    for text, want in ((gone % "Time to live exceeded", "192.0.2.1"), (gone % "Destination Net Unreachable", "192.0.2.1"),
                       ("64 bytes from 1.1.1.1: icmp_seq=1 ttl=58 time=9 ms", ""), ("", "")):
      self.assertEqual(P.hop_address(text), want)
    run = mock.Mock(return_value=types.SimpleNamespace(stdout=gone % "Time to live exceeded"))
    self.assertEqual(P.hop(HereNet(0), run), {"hop": "192.0.2.1"})
    self.assertEqual(run.call_args.args[0], ["ping", "-n", "-I", "wlan0", "-m", "51820", "-t", "2", "-c", "1", "-W", "2", "1.1.1.1"])

  def test_names(self):
    q = P.name_question("speed.cloudflare.com", 7)
    self.assertEqual(q[12:], b"\5speed\x0acloudflare\3com\0\0\1\0\1")
    head = struct.pack(">6H", 7, 0x8180, 1, 2, 0, 0)
    self.assertEqual(P.name_answer(head + q[12:] + CNAME + A, 7), "192.0.2.7")
    for bad in (struct.pack(">6H", 8, 0x8180, 1, 2, 0, 0) + q[12:] + CNAME + A, head + q[12:] + CNAME, struct.pack(">6H", 7, 0x8183, 1, 0, 0, 0) + q[12:]):
      self.assertRaises((ValueError, IndexError, struct.error), P.name_answer, bad, 7)


class TestUpload(unittest.TestCase):
  def setUp(self):
    self.handler = type("S", (FakeSpeed,), {"status": 200, "got": []})
    self.net = HereNet(serve(self, self.handler), CNAME + A)

  def test_noise_and_nothing_else(self):
    got = P.upload(self.net, 50_000, wrap=lambda s, server_hostname: s)
    self.assertEqual(got["bytes"], 50_000)
    self.assertGreater(got["s"], 0)
    self.assertEqual(self.net.asked, [("1.1.1.1", 53), ("192.0.2.7", 443)])
    [(path, size, head)] = self.handler.got
    self.assertEqual((path, size), ("/__up", 50_000))
    self.assertEqual(set(head), {"host", "accept-encoding", "content-type", "content-length"})

  def test_it_says_no(self):
    self.handler.status = 429
    self.assertEqual(P.upload(self.net, 1000, wrap=lambda s, server_hostname: s), {"error": "status 429"})

  def test_the_real_one_checks_who_it_talks_to(self):
    self.assertIn("error", P.answer("upload", self.net, None))           # no TLS here
    self.assertEqual(self.handler.got, [])


class TestProgram(unittest.TestCase):
  def test_it_ends_with_its_input_and_says_nothing_it_was_not_asked(self):
    """as it is started on the device, without root: every look fails there, and it still answers every word"""
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "conf")
      with open(path, "w") as f:
        f.write(f"# mine\nmodem = 192.0.2.1\npassword = {PASSWORD}\n")
      self.assertEqual(P.conf(path), {"modem": "192.0.2.1", "password": PASSWORD})
      p = subprocess.run([sys.executable, "-I", "-S", P.__file__, "no-such-if0", "51820", path], input="line\nwhat\n\nsignal\n", capture_output=True,
                         text=True, timeout=20, check=True)
    rows = [json.loads(r) for r in p.stdout.splitlines()]
    self.assertEqual([r["word"] for r in rows], ["line", "signal"])
    self.assertTrue(all("error" in r for r in rows))
    self.assertNotIn(PASSWORD, p.stdout + p.stderr)

  def test_no_file(self):
    with mock.patch.object(P.sys, "stdin", io.StringIO("signal\n")), mock.patch("builtins.print") as say, mock.patch.object(P.signal, "alarm"):
      P.main(["wlan0", "51820", "/no/such/file"])
    self.assertEqual(json.loads(say.call_args.args[0]), {"word": "signal", "error": "no password"})

  def test_every_wait_ends_before_the_alarm_and_the_alarm_before_it_is_given_up(self):
    from openpilot.sunnypilot.cell_check import cell_checkd as D
    self.assertLess(P.LINE_S, P.ALARM_S["line"])
    self.assertLess(P.HOP_S + 2, P.ALARM_S["hop"])
    self.assertLess(max(P.ALARM_S.values()), D.ANSWER_S)


if __name__ == "__main__":
  unittest.main()
