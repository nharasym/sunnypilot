import io
import os

from openpilot.sunnypilot.rear_camera.live_view import Picture
from openpilot.sunnypilot.rear_camera.recorder import NAME, Recorder, Stamps, TsWriter, newest_segment
from openpilot.sunnypilot.rear_camera.tests.fake_dash_cam import in_a_folder, picture


def pic(i, key=False, damaged=False, t=None, size=700):
  return Picture((i * 3750) & 0xFFFFFFFF, 100.0 + i / 24 if t is None else t, picture(i, key, size), key, damaged)


def unpack(data):
  """a small reader of its own: (pts, elementary stream bytes) per picture, and the counters checked"""
  assert len(data) % 188 == 0
  out, count = [], {}
  for a in range(0, len(data), 188):
    p = data[a:a + 188]
    assert p[0] == 0x47
    pid, start = (p[1] & 31) << 8 | p[2], p[1] & 0x40
    assert count.get(pid, p[3] & 15) == p[3] & 15
    count[pid] = (p[3] + 1) & 15
    if pid != 0x100:
      continue
    at = 4 + (1 + p[4] if p[3] & 0x20 else 0)
    if start:
      h = p[at:]
      s = h[9:14]
      out.append([(s[0] >> 1 & 7) << 30 | s[1] << 22 | (s[2] >> 1) << 15 | s[3] << 7 | s[4] >> 1, bytearray(h[14:])])
    else:
      out[-1][1] += p[at:]
  return out


def test_ts_holds_exactly_what_went_in():
  w, data, want = TsWriter(), b"", []
  for i in range(60):
    nals = picture(i, i % 30 == 0, 1 + i * 37)           # every fill of the last packet comes up
    data += w.picture(nals, 1000 + i * 3750, i % 30 == 0)
    want.append((1000 + i * 3750, b"\x00\x00\x00\x01\x09\xf0" + b"".join(b"\x00\x00\x00\x01" + n for n in nals)))
  assert [(p, bytes(b)) for p, b in unpack(data)] == want


@in_a_folder
def test_a_new_minute_starts_with_a_complete_picture(tmp_path):
  a, b = tmp_path / "r--0", tmp_path / "r--1"
  a.mkdir()
  now = [str(a)]
  r = Recorder(lambda: now[0])
  for i in range(45):
    if i == 35:
      b.mkdir()
      now[0] = str(b)
    r.add(pic(i, key=i % 10 == 0))
  r.sure()
  one, two = (unpack((d / NAME).read_bytes()) for d in (a, b))
  assert (len(one), len(two)) == (40, 5) and two[0][1][6:].startswith(b"\x00\x00\x00\x01\x67")
  assert abs(one[0][0] / 90000 - 100.0) < 0.01           # the stamp is this device's clock


@in_a_folder
def test_after_damage_it_waits_for_a_complete_picture(tmp_path):
  (tmp_path / "r--0").mkdir()
  r = Recorder(lambda: str(tmp_path / "r--0"))
  for i in range(30):
    r.add(pic(i, key=i % 10 == 0, damaged=i == 13))
  r.sure()
  assert r.pictures == 13 + 10 and r.skipped == 7


@in_a_folder
def test_no_folder_no_file(tmp_path):
  r = Recorder(lambda: str(tmp_path / "gone--0"))
  r.add(pic(0, key=True))
  r.sure()
  assert r.pictures == 0 and not os.listdir(tmp_path)
  r = Recorder(lambda: None)
  r.add(pic(0, key=True))
  r.sure()
  assert r.pictures == 0


@in_a_folder
def test_a_second_connection_adds_to_the_same_minute(tmp_path):
  (tmp_path / "r--0").mkdir()
  for k in range(2):
    r = Recorder(lambda: str(tmp_path / "r--0"))
    r.add(pic(k * 100, key=True))
    r.sure()
  data = (tmp_path / "r--0" / NAME).read_bytes()
  assert len(data) % 188 == 0 and data.count(b"\x00\x00\x00\x01\x67") == 2


def test_stamps_follow_the_quickest_arrivals_and_never_go_back():
  s, last = Stamps(), -1
  for i in range(500):
    p = s.pts(Picture((0xFFFFF000 + i * 3750) & 0xFFFFFFFF, 50 + i / 24 + (0.4 if i % 7 else 0.0), [], False, False))
    assert p > last and abs(p / 90000 - (50 + i / 24)) < 0.06
    last = p
  assert s.pts(Picture(5, 500.0, [], False, False)) > last  # its clock jumped


@in_a_folder
def test_newest_segment(tmp_path):
  for n in ("a--b--2", "a--b--10", "a--c--99", "boot", "a--b--x"):
    (tmp_path / n).mkdir()
  assert newest_segment(str(tmp_path), "a--b") == str(tmp_path / "a--b--10")
  assert newest_segment(str(tmp_path), "zz") is None and newest_segment(str(tmp_path), None) is None and newest_segment("/nope", "a--b") is None


@in_a_folder
def test_the_real_dash_cam_plays_back(tmp_path):
  """the live view recorded from the car's dash cam: read by a real decoder, every picture and its time"""
  src = os.getenv("REAR_CAMERA_SAMPLE", "")                 # a recording of the dash cam's live view, only on the developer's computer
  try:
    import av
  except ImportError:
    return                                                  # on the device there is no such decoder, and no recording
  if not os.path.exists(src):
    return
  box = av.open(src)
  v = box.streams.video[0]
  size = 4
  sets = v.codec_context.extradata
  n = int.from_bytes(sets[6:8], "big")
  sps, pps = sets[8:8 + n], sets[8 + n + 3:8 + n + 3 + int.from_bytes(sets[8 + n + 1:8 + n + 3], "big")]
  (tmp_path / "r--0").mkdir()
  r, k = Recorder(lambda: str(tmp_path / "r--0")), 0
  r.parameter_sets([sps, pps])
  for p in box.demux(v):
    if p.dts is None:
      continue
    raw, nals, at = bytes(p), [], 0
    while at < len(raw):
      m = int.from_bytes(raw[at:at + size], "big")
      nals.append(raw[at + size:at + size + m])
      at += size + m
    r.add(Picture((k * 3750) & 0xFFFFFFFF, 1000 + k / 24, nals, p.is_keyframe, False))
    k += 1
  r.sure()
  out = av.open(io.BytesIO((tmp_path / "r--0" / NAME).read_bytes()), format="mpegts")
  got = list(out.decode(out.streams.video[0]))
  first = next(i for i, p in enumerate(q for q in av.open(src).demux(video=0) if q.dts is not None) if p.is_keyframe)  # it starts in mid-second
  assert len(got) == k - first == r.pictures and r.skipped == first and got[0].width == 640
  t = [float(f.pts * f.time_base) for f in got]
  assert abs(t[0] - 1000 - first / 24) < 0.01 and all(b > a for a, b in zip(t, t[1:], strict=False))
