"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-truck): hands single pictures of the dash cam's rear view from the recorder (rear_camera/) to the truck finder.

The dash cam serves one viewer, and that is the recorder. About every 1.25 s its video has a picture that is complete by itself. The recorder
leaves the newest one, once the dash cam has vouched that it shows the rear camera alone, in a small file in memory: 8 bytes with the time it
arrived, then the picture as the recorder wrote it (MPEG-TS). Only the newest matters, nobody waits for anybody.

It is decoded by openpilot's own ffmpeg as a program of its own: whatever a broken picture does to it, it does not do to us.
"""
import math
import os
import struct
import subprocess
import sys

PATH = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "rear_key_picture")
WIDTH, HEIGHT = 640, 360        # the dash cam's live view. Another size is another view: not looked at
MAX_BYTES = 1 << 20
DECODE_S = 1.0
_HEAD = struct.Struct("<d")


def put(picture: bytes, arrived: float, path: str = PATH) -> None:
  """never raises: the recorder does not depend on it"""
  try:
    with open(path + ".tmp", "wb") as f:
      f.write(_HEAD.pack(arrived) + picture)
    os.replace(path + ".tmp", path)
  except Exception:
    pass


class Taker:
  """take() gives every picture once: (arrived, picture), or None when there is no new one"""

  def __init__(self, path: str = PATH):
    self._path, self._seen = path, None

  def take(self) -> tuple[float, bytes] | None:
    try:
      s = os.stat(self._path)
      mark = (s.st_ino, s.st_mtime_ns)
      if mark == self._seen:
        return None
      with open(self._path, "rb") as f:
        s = os.fstat(f.fileno())     # of the one that is read: it may have been replaced just now
        self._seen = (s.st_ino, s.st_mtime_ns)
        data = f.read(MAX_BYTES + 1)
    except OSError:
      return None
    if not _HEAD.size < len(data) <= MAX_BYTES:
      return None
    arrived = _HEAD.unpack_from(data)[0]
    return (arrived, data[_HEAD.size:]) if math.isfinite(arrived) else None


def decode(picture: bytes):
  """the brightness of one complete picture, [HEIGHT, WIDTH] in 0..255 (numpy), or None"""
  import ffmpeg                 # here, not above: the recorder has no use for either
  import numpy as np
  try:
    r = subprocess.run([os.path.join(ffmpeg.BIN_DIR, "ffmpeg"), "-v", "quiet", "-nostdin", "-threads", "1", "-f", "mpegts", "-i", "pipe:0",
                        "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "yuv420p", "pipe:1"], input=picture, stdout=subprocess.PIPE,
                       stderr=subprocess.DEVNULL, timeout=DECODE_S, check=False)
  except (OSError, subprocess.SubprocessError):
    return None
  if r.returncode != 0 or len(r.stdout) != WIDTH * HEIGHT * 3 // 2:
    return None
  return np.frombuffer(r.stdout, dtype=np.uint8, count=WIDTH * HEIGHT).reshape(HEIGHT, WIDTH)
