"""A pretend dash cam for the tests: RTSP over TCP on a free port, one viewer at a time, and the settings page. It plays given pictures."""
import base64
import functools
import http.server
import pathlib
import shutil
import socket
import tempfile
import threading
import time


def in_a_folder(test):
  """gives the test a folder of its own; the release gate runs plain functions, without pytest"""
  @functools.wraps(test)
  def run():
    folder = pathlib.Path(tempfile.mkdtemp())
    try:
      test(folder)
    finally:
      shutil.rmtree(folder, ignore_errors=True)
  del run.__wrapped__                                   # or its signature would still ask for the folder
  return run


OTHER_VIEW = b"\xeeFRONT!\xee"


def picture(i: int, key: bool, size: int) -> list[bytes]:
  """something with the shape of H.264: parameter sets and a complete picture, or a small following one"""
  body = bytes((i * 7 + k) % 251 + 1 for k in range(size))
  return [b"\x67\x64\x00\x33" + b"\x01" * 12, b"\x68\xee\x3c\x80", b"\x65" + body] if key else [b"\x21" + body]


class FakeDashCam:
  def __init__(self, pictures, fps=200.0, view="2", mtu=1400, drop=(), cut_after=None, silent_after=None, chatter=True, lag=0.0, obeys=True):
    self.pictures, self.fps, self.view, self.mtu, self.drop = pictures, fps, view, mtu, set(drop)
    self.cut_after, self.silent_after, self.chatter = cut_after, silent_after, chatter
    self.obeys = obeys                                 # does it take a new view
    self.lag, self.shown = lag, []                     # the pictures show what the settings said this long ago
    self.asked, self.web, self.viewers, self.stop = [], [], 0, threading.Event()
    self.sock = socket.create_server(("127.0.0.1", 0))
    self.sock.settimeout(0.1)
    self.port = self.sock.getsockname()[1]
    fake = self

    class Page(http.server.BaseHTTPRequestHandler):
      def log_message(self, *a):
        pass

      def do_GET(self):
        fake.web.append(self.path)
        if self.path != "/?custom=1&cmd=3014":
          assert self.path == "/?custom=1&cmd=3028&par=2", self.path     # the one thing that may be changed
          if fake.obeys:
            fake.view = "2"
          body = f"<Function>\n<Cmd>3028</Cmd>\n<Status>{0 if fake.obeys else -256}</Status>\n</Function>".encode()
          self.send_response(200)
          self.end_headers()
          self.wfile.write(body)
          return
        body = f"<Function>\n<Cmd>2016</Cmd>\n<Status>1</Status>\n<Cmd>3028</Cmd>\n<Status>{fake.view}</Status>\n</Function>".encode()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(body)

    self.http = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Page)
    self.web_port = self.http.server_address[1]
    self.threads = [threading.Thread(target=self.http.serve_forever, daemon=True), threading.Thread(target=self._serve, daemon=True)]
    for t in self.threads:
      t.start()

  def close(self):
    self.stop.set()
    self.http.shutdown()
    self.http.server_close()
    self.sock.close()

  def _serve(self):
    while not self.stop.is_set():
      try:
        c, _ = self.sock.accept()
      except TimeoutError:
        continue
      except OSError:
        return
      self.viewers += 1
      try:
        self._viewer(c)
      except OSError:
        pass
      finally:
        c.close()

  def _viewer(self, c):
    c.settimeout(2.0)
    buf = b""
    while not self.stop.is_set():
      while b"\r\n\r\n" not in buf:
        d = c.recv(4096)
        if not d:
          return
        buf += d
      head, buf = buf.split(b"\r\n\r\n", 1)
      text = head.decode()
      method, cseq = text.split(" ", 1)[0], next(x for x in text.splitlines() if x.startswith("CSeq")).split(":")[1].strip()
      self.asked.append(method)
      extra, body = "", b""
      if method == "DESCRIBE":
        sets = ",".join(base64.b64encode(n).decode() for n in picture(0, True, 1)[:2])
        body = ("v=0\r\nm=audio 0 RTP/AVP 97\r\na=control:track2\r\nm=video 0 RTP/AVP 96\r\na=rtpmap:96 H264/90000\r\n"
                f"a=fmtp:96 packetization-mode=1;sprop-parameter-sets={sets}\r\na=control:track1\r\n").encode()
        extra = f"Content-Base: rtsp://127.0.0.1/xxx.mov/\r\nContent-Type: application/sdp\r\nContent-Length: {len(body)}\r\n"
      elif method == "SETUP":
        assert "track1" in text.splitlines()[0]
        extra = "Transport: RTP/AVP/TCP;unicast;interleaved=0-1\r\nSession: 1234ABCD;timeout=65\r\n"
      c.sendall(f"RTSP/1.0 200 OK\r\nCSeq: {cseq}\r\n{extra}\r\n".encode() + body)
      if method == "PLAY":
        self._play(c)
        return

  def _play(self, c):
    seq, n = 65530, 0                                  # runs over its 16 bits early on
    for i, (key, nals) in enumerate(self.pictures):
      self.shown.append((time.monotonic(), self.view))
      if next((v for t, v in reversed(self.shown) if t <= time.monotonic() - self.lag), self.shown[0][1]) != "2":
        nals = [x if x[0] & 31 > 5 else x[:1] + OTHER_VIEW * (len(x) // len(OTHER_VIEW)) for x in nals]
      if self.stop.is_set() or i == self.cut_after:
        return
      if i == self.silent_after:
        self.stop.wait(30)
        return
      packets = []
      for nal in nals:
        if len(nal) <= self.mtu:
          packets.append(nal)
        else:
          for at in range(1, len(nal), self.mtu):
            piece = nal[at:at + self.mtu]
            packets.append(bytes([nal[0] & 0xE0 | 28, (128 if at == 1 else 0) | (64 if at + self.mtu >= len(nal) else 0) | nal[0] & 31]) + piece)
      if key and self.chatter:                         # parameter sets together in one packet, and an answer in between
        sets = packets[:2]
        packets = [b"\x78" + b"".join(len(p).to_bytes(2, "big") + p for p in sets), *packets[2:]]
        c.sendall(b"RTSP/1.0 200 OK\r\nCSeq: 999\r\n\r\n")
        c.sendall(b"$\x01\x00\x04RTCP")
      stamp = (0xFFFFF000 + i * 3750) & 0xFFFFFFFF     # 24 a second, and over its 32 bits
      for k, p in enumerate(packets):
        head = bytes([0x80, (128 if k == len(packets) - 1 else 0) | 96]) + (seq & 0xFFFF).to_bytes(2, "big") + stamp.to_bytes(4, "big") + b"\0\0\0\1"
        if n not in self.drop:
          c.sendall(b"$\x00" + (len(head) + len(p)).to_bytes(2, "big") + head + p)
        seq, n = seq + 1, n + 1
      time.sleep(1 / self.fps)
