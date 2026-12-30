"""HL-FEAT(rear-truck): single pictures on their way from the recorder to the truck finder."""
import base64
import os
import tempfile

from openpilot.sunnypilot.rear_camera.live_view import Picture
from openpilot.sunnypilot.rear_camera.recorder import Recorder, TsWriter
from openpilot.sunnypilot.rear_truck import key_picture as K

# one H.264 picture each, made with x264: brightness 60, and 200 in the lower left quarter
FULL = ["Z2QAH6xyBECgL/lhAAADAAEAAAMAMA8YMYRg", "aOhDhEsiwA==", "ZYiBAAVf/u3P4FLp9OyWSnoRR2sIwwlGDrwmAAADAAADAAAGWxISdcjdXQFAAAAJKAKgEjEn",
        "ZQGSIgQAFX/+7c/gUun07JZKehFHawjDCUYOvCYAAAMAAAMAAAZbEhJ1yN1dAUAAAAkoAqAa0Q==",
        "ZQC0iIEABV/+7c/gUun07JZKehFHawjDCUYOvCYAAAMAAAMAAAZbEhJ1yN1dAUAAAAopABvwXq15WxLNz9KT4euiOz4BngCKBQ0=",
        "ZQBGIiBAAVf//u3P4FLwJ2yWSnoRR2sIwwlGDrwmAADi2X/bdYAAAAMCIckJOuRuroCgAAAFQAEiDWk=",
        "ZQBaIiBAAVf//u3P4FLwJ2yWSnoRR2sIwwlGDrwmAADi2X/bdYAAAAMCIckJOuRuroCgAAAFQAEiCRiTgQ=="]
SMALL = ["Z2QAFaxyBEFBn54QAAADABAAAAMDAPFi2EY=", "aOhDhEsiwA==", "ZYiBAAVf/u3P4FLp9OyWSnoRR2sIwwlGDrwmAAGZKd4NQS3s5dEBiwAAWgn5",
         "ZQKIiBAAVf/+7c/gUun07JZKehFHawjDCUYOvCYABQb5E7+oAKX53U5RDw+IoA/1YeMjIPxM8l2CBEPjziCd7gAI9YD9/KeB",
         "ZQFCIgQAFX/+7c/gUvAnbJZKehFHawjDCUKLL/t8jc92fYG8O4nUMFvWD2vBZQAAREX9"]


def nals(which):
  return [base64.b64decode(n) for n in which]


def in_a_file(test):
  def run():
    with tempfile.TemporaryDirectory() as d:
      test(os.path.join(d, "p"))
  run.__name__ = test.__name__
  return run


def test_a_picture_is_read():
  y = K.decode(TsWriter().picture(nals(FULL), 1000, True))
  assert y.shape == (360, 640) and (int(y[50, 50]), int(y[300, 50]), int(y[300, 600])) == (60, 200, 60)


def test_anything_else_is_not():
  whole = TsWriter().picture(nals(FULL), 1000, True)
  assert K.decode(TsWriter().picture(nals(SMALL), 1000, True)) is None      # another size is another view
  assert K.decode(b"") is None and K.decode(os.urandom(5000)) is None and K.decode(whole[:188]) is None


def test_the_decoder_never_keeps_us_waiting():
  import subprocess

  class Slow:
    PIPE, DEVNULL, SubprocessError = subprocess.PIPE, subprocess.DEVNULL, subprocess.SubprocessError

    @staticmethod
    def run(*a, timeout, **k):
      raise subprocess.TimeoutExpired("ffmpeg", timeout)
  real, K.subprocess = K.subprocess, Slow
  try:
    assert K.decode(b"x") is None
  finally:
    K.subprocess = real


@in_a_file
def test_each_picture_is_taken_once_and_only_the_newest(path):
  t = K.Taker(path)
  assert t.take() is None
  K.put(b"one", 1.5, path)
  assert t.take() == (1.5, b"one") and t.take() is None
  K.put(b"two", 2.5, path)
  K.put(b"three", 3.5, path)
  assert t.take() == (3.5, b"three") and t.take() is None


@in_a_file
def test_a_broken_file_is_nothing(path):
  t = K.Taker(path)
  for data in (b"", b"1234567", K._HEAD.pack(1.0), K._HEAD.pack(float("nan")) + b"x", b"\0" * (K.MAX_BYTES + 9)):
    with open(path + ".new", "wb") as f:
      f.write(data)
    os.replace(path + ".new", path)
    assert t.take() is None, data[:9]


def test_the_recorder_does_not_notice_a_full_or_missing_folder():
  K.put(b"x", 1.0, "/nowhere/at/all")


@in_a_file
def test_only_what_the_dash_cam_vouched_for_is_handed_on(path):
  os.mkdir(path)
  r = Recorder(lambda: path)

  def add(i, key):
    r.add(Picture(i * 3750, 10.0 + i / 24, nals(FULL) if key else [b"\x41" + bytes(50)], key, False))
  for i in range(35):
    add(i, i % 30 == 0)
  assert r.vouched_key is None                          # nobody has said that it is the rear camera
  r.sure()
  data, arrived = r.vouched_key
  assert abs(arrived - (10.0 + 30 / 24)) < 1e-6 and K.decode(data) is not None      # the newer of the two, by itself
  add(35, False)
  r.sure()
  assert r.vouched_key is None                          # no new one
  add(60, True)
  r.drop()                                              # another view, or no answer
  r.sure()
  assert r.vouched_key is None


def test_a_picture_that_was_not_written_is_not_handed_on():
  r = Recorder(lambda: None)
  r.add(Picture(0, 10.0, nals(FULL), True, False))
  r.sure()
  assert r.vouched_key is None
