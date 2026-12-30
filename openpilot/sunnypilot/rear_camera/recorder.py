"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-camera): writes the rear view into the drive's one-minute folders as rcamera.ts, next to qcamera.ts, exactly as it came
(nothing is decoded or compressed again). The archive treats it as low-res video (log_archive/archiver.py, LOWRES_NAMES).

The time stamps in the file ARE the log's clock: PTS = logMonoTime x 90 kHz, modulo 2^33 (26.5 h), so a picture and the drive log
need no matching. The dash cam's picture is about a second old when it arrives; the stamp is the arrival.
"""
import os
import re
from collections.abc import Callable

from openpilot.sunnypilot.rear_camera.live_view import CLOCK, IDR, PPS, SPS, Picture

NAME = "rcamera.ts"
PACKET = 188
PID_PAT, PID_PMT, PID_VIDEO = 0, 0x1000, 0x100
WRAP = 1 << 33
HELD_MAX = 1200                 # pictures, 50 s: the program lets go of the view long before
START = b"\x00\x00\x00\x01"
_SEGMENT = re.compile(r"^(?P<route>.+)--(?P<seg>\d+)$")


def _crc(data: bytes) -> bytes:
  c = 0xFFFFFFFF
  for b in data:
    c ^= b << 24
    for _ in range(8):
      c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if c & 0x80000000 else (c << 1) & 0xFFFFFFFF
  return c.to_bytes(4, "big")


def _table(body: bytes) -> bytes:
  data = b"\x00" + body + _crc(body)
  return data + b"\xff" * (PACKET - 4 - len(data))


_PAT = _table(bytes([0x00, 0xB0, 13, 0, 1, 0xC1, 0, 0, 0, 1, 0xE0 | PID_PMT >> 8, PID_PMT & 0xFF]))
_PMT = _table(bytes([0x02, 0xB0, 18, 0, 1, 0xC1, 0, 0, 0xE0 | PID_VIDEO >> 8, PID_VIDEO & 0xFF, 0xF0, 0, 0x1B, 0xE0 | PID_VIDEO >> 8, PID_VIDEO & 0xFF, 0xF0, 0]))


class TsWriter:
  """compressed H.264 pictures -> MPEG-TS packets"""

  def __init__(self) -> None:
    self._count = {PID_PAT: 0, PID_PMT: 0, PID_VIDEO: 0}

  def _head(self, pid: int, start: bool, adaptation: bool) -> bytes:
    n = self._count[pid]
    self._count[pid] = (n + 1) & 15
    return bytes([0x47, (0x40 if start else 0) | pid >> 8, pid & 0xFF, (0x30 if adaptation else 0x10) | n])

  def picture(self, nals: list[bytes], pts: int, key: bool) -> bytes:
    out = bytearray()
    if key:
      out += self._head(PID_PAT, True, False) + _PAT + self._head(PID_PMT, True, False) + _PMT
    pts %= WRAP
    stamp = bytes([0x21 | (pts >> 29) & 0x0E, (pts >> 22) & 0xFF, 1 | (pts >> 14) & 0xFE, (pts >> 7) & 0xFF, 1 | (pts << 1) & 0xFE])
    pes = b"\x00\x00\x01\xe0\x00\x00\x80\x80\x05" + stamp + START + b"\x09\xf0" + b"".join(START + n for n in nals)
    pcr = max(pts - CLOCK // 10, 0)
    first, at = True, 0
    while at < len(pes):
      field = bytes([0x50 if key else 0x10]) + (pcr << 15 | 0x7E00).to_bytes(6, "big") if first else b""
      room = PACKET - 4 - (len(field) + 1 if field else 0)
      left = len(pes) - at
      if left < room:                                             # the last packet is filled up in its adaptation field
        fill = room - left
        field = field + b"\xff" * fill if field else (b"" if fill == 1 else b"\x00" + b"\xff" * (fill - 2))
        out += self._head(PID_VIDEO, first, True) + bytes([len(field)]) + field + pes[at:]
        at = len(pes)
      else:
        out += self._head(PID_VIDEO, first, bool(field)) + (bytes([len(field)]) + field if field else b"") + pes[at:at + room]
        at += room
      first = False
    return bytes(out)


class Stamps:
  """the dash cam's 90 kHz times -> this device's clock. The quickest arrivals set the offset; it may creep by 0.5 ms a picture."""

  def __init__(self) -> None:
    self._last_rtp: int | None = None
    self._time = 0.0
    self._offset: float | None = None
    self._last = -1

  def pts(self, p: Picture) -> int:
    if self._last_rtp is not None:
      step = (p.rtp_time - self._last_rtp) & 0xFFFFFFFF
      if step > 5 * CLOCK:                                        # the dash cam's clock jumped
        self._offset = None
      else:
        self._time += step / CLOCK
    self._last_rtp = p.rtp_time
    delta = p.arrived - self._time
    self._offset = delta if self._offset is None else min(delta, self._offset + 0.0005)
    self._last = max(int((self._time + self._offset) * CLOCK), self._last + 1)
    return self._last


def newest_segment(root: str, route: str | None) -> str | None:
  """the folder loggerd writes to now: the route's highest number"""
  if not route:
    return None
  best = -1
  try:
    names = os.listdir(root)
  except OSError:
    return None
  for n in names:
    m = _SEGMENT.match(n)
    if m and m["route"] == route:
      best = max(best, int(m["seg"]))
  return os.path.join(root, f"{route}--{best}") if best >= 0 else None


class Recorder:
  """add() every picture, then sure() when the dash cam has said that it shows the rear camera alone: only then is it written. What
  was never vouched for is dropped, also when the power goes. A new minute starts at the first complete picture after loggerd's
  folder changed; the end of the old one is written up to a few seconds late, which the archive's wait for a quiet file covers."""

  def __init__(self, segment: Callable[[], str | None]):
    self._segment = segment
    self._stamps, self._ts = Stamps(), TsWriter()
    self._path: str | None = None
    self._held: list[tuple[str, bytes]] = []
    self._sets: dict[int, bytes] = {}
    self._wait_key = True
    self._key: tuple[bytes, float] | None = None
    self.vouched_key: tuple[bytes, float] | None = None    # HL-FEAT(rear-truck): the newest picture that is complete by itself, with its time
    self.pictures = self.bytes = self.skipped = 0    # written, written, not usable

  @property
  def holding(self) -> int:
    return len(self._held)

  def parameter_sets(self, nals: list[bytes]) -> None:
    for n in nals:
      if n and n[0] & 31 in (SPS, PPS):
        self._sets[n[0] & 31] = n

  def add(self, p: Picture) -> None:
    pts = self._stamps.pts(p)
    self.parameter_sets(p.nals)
    if p.key and not p.damaged:
      folder = self._segment()
      # never makes a folder: loggerd's own only
      self._path = os.path.join(folder, NAME) if folder is not None and os.path.isdir(folder) else None
      self._wait_key = False
    elif p.damaged:
      self._wait_key = True                                       # what follows builds on it: wait for a complete picture
    if self._wait_key or self._path is None or len(self._held) >= HELD_MAX:
      self._wait_key = True                                       # nor can anything follow one that is left out
      self.skipped += 1
      return
    nals = [n for n in p.nals if n[0] & 31 not in (SPS, PPS, 9)]
    if p.key:
      nals = [self._sets[k] for k in (SPS, PPS) if k in self._sets] + nals
    self._held.append((self._path, self._ts.picture(nals, pts, p.key)))
    if p.key:
      self._key = (self._held[-1][1], p.arrived)

  def sure(self) -> None:
    """write what is held. OSError: the disk is full or the folder is gone, and what was held is lost"""
    held, self._held = self._held, []
    self.vouched_key, self._key = self._key, None      # None: no new one since the last time
    for path in dict.fromkeys(path for path, _ in held):
      data = [d for at, d in held if at == path]
      with open(path, "ab") as f:
        f.write(b"".join(data))
      self.pictures += len(data)
      self.bytes += sum(map(len, data))

  def drop(self) -> None:
    self._held, self._wait_key = [], True
    self._key = self.vouched_key = None


assert IDR == 5
