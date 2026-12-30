import openpilot.sunnypilot.rear_camera.live_view as V
from openpilot.sunnypilot.rear_camera.live_view import Depacketizer, LiveView, StreamError, parse_sdp
from openpilot.sunnypilot.rear_camera.tests.fake_dash_cam import FakeDashCam, picture

FILM = [(i % 10 == 0, picture(i, i % 10 == 0, 5000 if i % 10 == 0 else 300 + i)) for i in range(40)]


def watch(cam, **kw):
  view, got = LiveView(url="rtsp://127.0.0.1/xxx.mov", host="127.0.0.1", port=cam.port, **kw), []
  try:
    view.open()
    got.extend(view.pictures())
  except StreamError as e:
    return view, got, str(e)
  return view, got, ""


class Cams:
  """pretend dash cams, all closed at the end"""
  def __enter__(self):
    self.made = []
    return self

  def __call__(self, *a, **kw):
    self.made.append(FakeDashCam(*a, **kw))
    return self.made[-1]

  def __exit__(self, *a):
    for c in self.made:
      c.close()


def raises(f):
  try:
    f()
  except StreamError:
    return True
  return False


def test_every_picture_comes_out_byte_for_byte():
  with Cams() as cam:
    c = cam(FILM)
    view, got, end = watch(c)
  assert [p.nals for p in got] == [n for _, n in FILM]
  assert [p.key for p in got] == [k for k, _ in FILM] and not any(p.damaged for p in got)
  assert view.depacketizer.lost == 0 and "closed" in end          # over the 16 bit and 32 bit ends
  assert [n[0] & 31 for n in view.parameter_sets] == [7, 8]
  assert c.asked == ["OPTIONS", "DESCRIBE", "SETUP", "PLAY"]


def test_a_lost_packet_marks_its_picture():
  with Cams() as cam:
    _, got, _ = watch(cam(FILM, drop={7}))
  assert sum(p.damaged for p in got) == 1


def test_a_picture_whose_first_piece_is_lost_marks_the_next_one():
  """the first packet of a large picture in several pieces: nothing of it is left, and what follows builds on it"""
  d, out = Depacketizer(), []

  def packet(seq, t, body, last):
    return bytes([0x80, (128 if last else 0) | 96]) + seq.to_bytes(2, "big") + t.to_bytes(4, "big") + b"\0\0\0\1" + body
  out += d.push(packet(1, 0, b"\x65abc", True), 0.0)
  out += d.push(packet(3, 9000, b"\x7c\x05" + b"m" * 50, False), 0.1)      # packet 2 had the start
  out += d.push(packet(4, 9000, b"\x7c\x45" + b"e" * 50, True), 0.1)
  out += d.push(packet(5, 18000, b"\x21next", True), 0.2)
  out += d.push(packet(6, 27000, b"\x65new", True), 0.3)
  assert [p.damaged for p in out] == [False, True, False]


def test_a_camera_that_takes_the_call_but_does_not_answer():
  import socket
  import time
  for answer in (b"", b"RTSP/1.0 200 OK\r\nCSe", b"$\x00\x00\x02ab" * 50):
    with socket.create_server(("127.0.0.1", 0)) as s:
      s.settimeout(2)
      t0 = time.monotonic()
      view = LiveView(host="127.0.0.1", port=s.getsockname()[1], stop=lambda t0=t0: time.monotonic() - t0 > 0.7)
      import threading
      threading.Thread(target=lambda s=s, a=answer: s.accept()[0].sendall(a) or time.sleep(3), daemon=True).start()
      assert raises(view.open) and time.monotonic() - t0 < 2.0, answer[:10]


def test_a_silent_camera_ends_the_view():
  was, V.SILENCE_S = V.SILENCE_S, 0.6
  try:
    with Cams() as cam:
      _, got, end = watch(cam(FILM, silent_after=12))
  finally:
    V.SILENCE_S = was
  assert len(got) >= 11 and "silent" in end


def test_stop_is_heard_while_waiting():
  calls = []
  with Cams() as cam:
    view, got, end = watch(cam(FILM, silent_after=5), stop=lambda: calls.append(1) or len(calls) > 12)
  assert end == "" and view._sock is None


def test_nobody_there():
  assert raises(LiveView(host="127.0.0.1", port=1).open)


def test_junk_never_raises_anything_else():
  d = Depacketizer()
  for b in (b"", b"\x80", b"\x80" * 12, b"\x90" + b"\x00" * 13, b"\x80\x60" + b"\x00" * 10 + b"\x7c", b"\x80\x60" + b"\x00" * 10 + b"\x78\xff\xff\x01"):
    d.push(b, 0.0)
  assert raises(lambda: parse_sdp("v=0\r\nm=audio 0 RTP/AVP 0\r\n"))
