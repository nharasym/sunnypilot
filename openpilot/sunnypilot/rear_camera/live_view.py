"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-camera): the dash cam's live rear view, read over its own Wi-Fi (RTSP over TCP, H.264). Standard library only, and no
decoding: what comes out are the compressed pictures as the dash cam made them.

Measured on the car's dash cam (Viofo A229 Pro, 2026-12-29): 640 x 360, 24 pictures a second, a complete picture every 30, 0.5 Mbit/s
standing, about 1 s late, longest gap 0.24 s. It serves one viewer at a time.
"""
import base64
import re
import socket
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass, field

HOST = "192.168.1.254"         # the dash cam's address on its own Wi-Fi
URL = f"rtsp://{HOST}/xxx.mov"
PORT = 554
CONNECT_S = 4.0
OPEN_S = 8.0                   # for one answer while opening
SILENCE_S = 4.0                # no data for this long: the stream is gone
STEP_S = 0.5                   # how often a waiting read looks whether it should stop
KEEPALIVE_S = 20.0
MAX_HEAD = 16384               # bytes of an answer's head, and of its body
CLOCK = 90000                  # RTP clock of H.264 video
IDR, SPS, PPS = 5, 7, 8


class StreamError(Exception):
  """the live view cannot be opened, or has ended"""


@dataclass
class Picture:
  rtp_time: int                # 90 kHz, 32 bits, wraps
  arrived: float               # s, monotonic: when its last packet came
  nals: list[bytes]            # without start codes
  key: bool                    # a complete picture by itself
  damaged: bool                # a packet of it, or before it, was lost


@dataclass
class Depacketizer:
  """RTP packets of one H.264 stream (RFC 6184: single, STAP-A, FU-A) -> pictures"""
  _nals: list[bytes] = field(default_factory=list)
  _part: bytearray | None = None
  _seq: int | None = None
  _time: int | None = None
  _damaged: bool = False
  lost: int = 0

  def push(self, packet: bytes, now: float) -> list[Picture]:
    if len(packet) < 13 or packet[0] >> 6 != 2:
      return []
    csrc, extension, padding = packet[0] & 15, packet[0] & 16, packet[0] & 32
    marker, seq = bool(packet[1] & 128), int.from_bytes(packet[2:4], "big")
    rtp_time, at = int.from_bytes(packet[4:8], "big"), 12 + 4 * csrc
    if extension:
      if len(packet) < at + 4:
        return []
      at += 4 + 4 * int.from_bytes(packet[at + 2:at + 4], "big")
    end = len(packet) - (packet[-1] if padding else 0)
    out = []
    if self._time is not None and rtp_time != self._time:
      out += self._finish(now)                      # the picture before had no marker
    if self._seq is not None and seq != (self._seq + 1) & 0xFFFF:
      self.lost += 1
      self._damaged, self._part = True, None
    self._seq, self._time = seq, rtp_time
    body = packet[at:end]
    if body:
      self._nal(body)
    if marker:
      out += self._finish(now)
    return out

  def _nal(self, b: bytes) -> None:
    kind = b[0] & 31
    if 1 <= kind <= 23:
      self._nals.append(b)
    elif kind == 24:                                # several small ones in one packet
      i = 1
      while i + 2 <= len(b):
        n = int.from_bytes(b[i:i + 2], "big")
        if n == 0 or i + 2 + n > len(b):
          self._damaged = True
          break
        self._nals.append(b[i + 2:i + 2 + n])
        i += 2 + n
    elif kind == 28 and len(b) > 2:                 # one large one in several packets
      if b[1] & 128:
        self._part = bytearray([(b[0] & 0xE0) | (b[1] & 31)])
      if self._part is None:
        self._damaged = True
        return
      self._part += b[2:]
      if b[1] & 64:
        self._nals.append(bytes(self._part))
        self._part = None

  def _finish(self, now: float) -> list[Picture]:
    nals, damaged, rtp_time = self._nals, self._damaged or self._part is not None, self._time
    self._nals, self._part, self._damaged, self._time = [], None, False, None
    if not nals or rtp_time is None:
      self._damaged = damaged                       # a picture lost whole: the next one, which builds on it, carries the mark
      return []
    return [Picture(rtp_time, now, nals, any(n[0] & 31 == IDR for n in nals), damaged)]


def parse_sdp(text: str) -> tuple[str, list[bytes]]:
  """(the video track's control address, its parameter sets)"""
  part = next((p for p in re.split(r"(?m)^(?=m=)", text) if p.startswith("m=video")), None)
  if part is None or "H264" not in part.upper():
    raise StreamError("no H.264 video in the live view")
  control = re.search(r"(?m)^a=control:(\S+)", part)
  sets = re.search(r"sprop-parameter-sets=([^;\s]+)", part)
  try:
    nals = [base64.b64decode(s) for s in sets.group(1).split(",") if s] if sets else []
  except ValueError:
    nals = []
  return control.group(1) if control else "", [n for n in nals if n]


class LiveView:
  """One viewing. open() once, then pictures() until it ends (StreamError) or stop() says so."""

  def __init__(self, url: str = URL, host: str = HOST, port: int = PORT, stop: Callable[[], bool] = lambda: False,
               clock: Callable[[], float] = time.monotonic):
    self.url, self.host, self.port, self.stop, self.clock = url, host, port, stop, clock
    self.parameter_sets: list[bytes] = []
    self.depacketizer = Depacketizer()
    self._sock: socket.socket | None = None
    self._buf = bytearray()
    self._cseq = 0
    self._session = ""

  def open(self) -> None:
    try:
      self._sock = socket.create_connection((self.host, self.port), CONNECT_S)
      self._sock.settimeout(STEP_S)
      self._ask("OPTIONS", self.url)
      head, body = self._ask("DESCRIBE", self.url, "Accept: application/sdp")
      control, self.parameter_sets = parse_sdp(body)
      base = (re.search(r"(?im)^Content-Base:\s*(\S+)", head) or [None, self.url])[1]
      track = control if control.startswith("rtsp://") else (base.rstrip("/") + "/" + control if control and control != "*" else self.url)
      head, _ = self._ask("SETUP", track, "Transport: RTP/AVP/TCP;unicast;interleaved=0-1")
      session = re.search(r"(?im)^Session:\s*([^;\s]+)", head)
      self._session = session.group(1) if session else ""
      self._ask("PLAY", base, "Range: npt=0.000-")
    except StreamError:
      self.close()
      raise
    except (OSError, ValueError) as e:
      self.close()
      raise StreamError(f"cannot open the live view: {e!r}") from e

  def close(self) -> None:
    sock, self._sock = self._sock, None
    if sock is None:
      return
    try:
      if self._session:                             # frees the dash cam's one place for a viewer at once
        sock.sendall(self._request("TEARDOWN", self.url))
    except OSError:
      pass
    sock.close()

  def pictures(self) -> Iterator[Picture]:
    alive = self.clock()
    try:
      while not self.stop():
        if self.clock() - alive > KEEPALIVE_S:
          alive = self.clock()
          self._send("OPTIONS", self.url)           # its answer is skipped by _packet
        got = self._packet()
        if got is not None and got[0] == 0:
          yield from self.depacketizer.push(got[1], self.clock())
    except OSError as e:
      raise StreamError(f"the live view broke off: {e!r}") from e
    finally:
      self.close()

  # -- bytes -----------------------------------------------------------------------------------------------------------------------

  def _request(self, method: str, url: str, *headers: str) -> bytes:
    self._cseq += 1
    lines = [f"{method} {url} RTSP/1.0", f"CSeq: {self._cseq}", "User-Agent: rear_camerad"]
    if self._session:
      lines.append(f"Session: {self._session}")
    return ("\r\n".join([*lines, *headers]) + "\r\n\r\n").encode()

  def _send(self, method: str, url: str, *headers: str) -> None:
    if self._sock is None:
      raise StreamError("closed")
    self._sock.sendall(self._request(method, url, *headers))

  def _ask(self, method: str, url: str, *headers: str) -> tuple[str, str]:
    self._send(method, url, *headers)
    until = self.clock() + OPEN_S
    while True:
      if self.stop() or self.clock() > until:
        raise StreamError(f"no answer to {method}")
      self._need(1)
      if self._buf[0] == 0x24:                      # video already running past an answer
        self._packet()
        continue
      head, body = self._answer()
      if f"CSeq: {self._cseq}".lower() not in head.lower():
        continue
      status = head.split(" ", 2)
      if len(status) < 2 or status[1] != "200":
        raise StreamError(f"{method} refused: {head.splitlines()[0][:80]}")
      return head, body

  def _answer(self) -> tuple[str, str]:
    while (i := self._buf.find(b"\r\n\r\n")) < 0:
      if len(self._buf) > MAX_HEAD:
        raise StreamError("not an RTSP answer")
      self._need(len(self._buf) + 1)
    head = bytes(self._buf[:i]).decode("utf-8", "replace")
    length = re.search(r"(?im)^Content-Length:\s*(\d+)", head)
    n = int(length.group(1)) if length else 0
    if n > MAX_HEAD:
      raise StreamError("answer too long")
    self._need(i + 4 + n)
    body = bytes(self._buf[i + 4:i + 4 + n]).decode("utf-8", "replace")
    del self._buf[:i + 4 + n]
    return head, body

  def _packet(self) -> tuple[int, bytes] | None:
    """(channel, packet), or None for an answer in between or when it is time to stop"""
    if not self._fill(4):
      return None
    if self._buf[0] != 0x24:
      if self._buf[:4] == b"RTSP":
        self._answer()
        return None
      raise StreamError("lost the place in the stream")
    n = int.from_bytes(self._buf[2:4], "big")
    if not self._fill(4 + n):
      return None
    channel, packet = self._buf[1], bytes(self._buf[4:4 + n])
    del self._buf[:4 + n]
    return channel, packet

  def _need(self, n: int) -> None:
    if not self._fill(n):
      raise StreamError("stopped")

  def _fill(self, n: int) -> bool:
    """at least n bytes in the buffer; False when stop() said so while waiting"""
    quiet = self.clock()
    while len(self._buf) < n:
      if self._sock is None:
        raise StreamError("closed")
      try:
        data = self._sock.recv(65536)
      except TimeoutError:
        if self.stop():
          return False
        if self.clock() - quiet > SILENCE_S:
          raise StreamError("the live view went silent") from None
        continue
      if not data:
        raise StreamError("the dash cam closed the live view")
      self._buf += data
      quiet = self.clock()
    return True
