import contextlib
import os
import time

from openpilot.sunnypilot.rear_camera import link as L
from openpilot.sunnypilot.rear_camera import rear_camerad as R
from openpilot.sunnypilot.rear_camera.link import SETTINGS, Link, pick
from openpilot.sunnypilot.rear_camera.live_view import LiveView
from openpilot.sunnypilot.rear_camera.recorder import NAME
from openpilot.sunnypilot.rear_camera.tests.fake_dash_cam import OTHER_VIEW, FakeDashCam, in_a_folder, picture

SAVED = "sunnypilot connection Home:802-11-wireless\nlo:loopback\nsunnypilot connection My-RearCamera:802-11-wireless\n"


class Nm:
  """NetworkManager's command line, pretended: which network the device is on, and what it was asked"""
  def __init__(self, shown=SAVED, values=("yes", "no", "no"), sight=("Home", "My-RearCamera"), joins=True, on=False):
    self.shown, self.values, self.sight, self.joins, self.on = shown, list(values), sight, joins, on
    self.calls, self.fail = [], set()

  def __call__(self, argv):
    self.calls.append(argv)
    word = next((w for w in ("modify", "up", "down", "rescan", "list", "--active", "-g", "show") if w in argv), "?")
    if word in self.fail:
      return 1, ""
    if word == "modify":
      self.values = [v for _, v in SETTINGS]
    if word == "-g":
      return 0, "\n".join(["My-RearCamera", *self.values]) + "\n"
    if word == "list":
      return 0, "\n".join(self.sight) + "\n"
    if word == "--active":
      return 0, "lo:activated\n" + ("sunnypilot connection My-RearCamera:activated\n" if self.on else "")
    if word == "show":
      return 0, self.shown
    if word == "up":
      assert self.values == [v for _, v in SETTINGS], "joined with a way to the internet"
      self.on = self.joins
    if word == "down":
      was, self.on = self.on, False
      return (0 if was else 10), ""
    return 0, ""

  def did(self, word):
    return sum(word in c for c in self.calls)


def join(link, t=0.0):
  return any(link.up(t + k) for k in range(4))


def test_the_dash_cams_network_is_found_by_its_name():
  assert pick(SAVED) == "sunnypilot connection My-RearCamera"
  assert pick("sunnypilot connection VIOFO_A229P_0000:802-11-wireless") == "sunnypilot connection VIOFO_A229P_0000"
  assert pick("sunnypilot connection Home:802-11-wireless\nx rearcam:ethernet") is None
  assert pick("a\\:b rear-cam\\:1:802-11-wireless") == "a:b rear-cam:1"


def test_joined_only_as_a_network_without_internet():
  nm = Nm()                                                # Nm itself refuses to be joined with a default route
  link = Link(nm)
  assert join(link) and nm.on and nm.did("modify") == 1
  assert link.down(9.0) and not nm.on
  nm.values = ["yes", "no", "no"]                          # saved anew by hand
  assert join(link, 10.0) and nm.did("modify") == 2
  nm = Nm()
  nm.fail = {"modify"}
  assert not join(Link(nm)) and nm.did("up") == 0


def test_in_park_it_is_off_whatever_happened_before():
  for before in ("fresh start", "answers no more", "still joining", "leaving failed once"):
    nm = Nm(on=before == "fresh start")
    link = Link(nm)
    if before != "fresh start":
      link.up(0.0)
      if before != "still joining":
        assert join(link)
      if before == "answers no more":
        link.lost(5.0)
        nm.on = True                                       # NetworkManager is still at it
        link._maybe_on = True
    if before == "leaving failed once":
      nm.fail = {"down"}
      assert not link.down(6.0) and nm.on
      nm.fail = set()
    assert link.down(9.5) and not nm.on, before
    link.down(10.0)                                        # one look for anything joined by hand
    calls = len(nm.calls)
    assert link.down(10.5) and link.down(20.0) and len(nm.calls) == calls, before      # and then it is quiet


def test_lost_really_leaves():
  nm = Nm()
  link = Link(nm)
  assert join(link)
  link.lost(5.0)
  assert not nm.on and not link.up(6.0) and join(link, 10.0)


def test_joined_by_hand_in_park_is_tidied_up():
  nm = Nm(shown="Home:802-11-wireless\n")
  link = Link(nm)
  assert link.down(1.0) and link.saved is False
  nm.shown, nm.on = SAVED, True                            # he saves it on the Wi-Fi page, and is on it now
  assert link.down(40.0) and not nm.on and nm.values == [v for _, v in SETTINGS]


def test_a_network_out_of_sight_is_not_tried():
  nm = Nm(sight=("Home",))
  link = Link(nm)
  assert not join(link) and nm.did("up") == 0 and nm.did("rescan") == 1


def test_gives_up_joining_and_tries_again_later():
  nm = Nm(joins=False)
  link = Link(nm)
  assert not any(link.up(float(t)) for t in range(24)) and nm.did("up") == 1 and link.saved
  nm.joins = True
  assert join(link, 27.0)
  nm = Nm()
  nm.fail = {"show"}                                       # it cannot be asked: that is not "not set up"
  link = Link(nm)
  assert not link.up(0.0) and link.saved is None


def test_an_interrupt_during_a_call_goes_through_at_once():
  """the manager's stop while nmcli hangs: a child that cannot be signalled must not swallow it"""
  import signal
  import subprocess
  import sys
  code = ("import subprocess,sys\nfrom openpilot.sunnypilot.rear_camera import link\n"
          "def no(*a): raise PermissionError(1, 'root child')\n"
          "subprocess.Popen.kill = subprocess.Popen.terminate = subprocess.Popen.send_signal = no\n"
          "print('go', flush=True)\n"
          "try:\n  link.run([], front=('sleep', '4'))\nexcept KeyboardInterrupt:\n  print('heard', flush=True)\n")
  p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True, preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
  assert p.stdout.readline() == "go\n"
  time.sleep(0.4)
  t0 = time.monotonic()
  os.kill(p.pid, signal.SIGINT)
  assert p.stdout.readline() == "heard\n" and time.monotonic() - t0 < 1.5
  p.wait(timeout=8)


def test_driving_needs_a_moment_out_of_park():
  t = [0.0]
  d = R.Driving(clock=lambda: t[0])
  assert not d.update(None)
  for t[0], park, v, want in ((1, True, 0, False), (2, False, 0, False), (4, False, 3, False), (5.1, False, 9, True), (6, None, 0, True), (6.5, True, 0.0, False),
                              (7, False, 1, False), (10.5, False, 9, True), (13, None, 0, False)):   # the last: nothing heard from the car
    assert d.update(park, v) is want, t[0]


FILM = [(i % 10 == 0, picture(i, i % 10 == 0, 900)) for i in range(4000)]


TURN = "/?custom=1&cmd=3028&par=2"


class Rig:
  def __init__(self, tmp_path, **kw):
    self.cam = FakeDashCam(FILM, **kw)
    self.root, self.said, self.shown = tmp_path, [], []
    (tmp_path / "a--b--0").mkdir()
    self.until, self.nm = time.monotonic() + 60, Nm()
    self.nm.on = False
    self.rear = R.RearCamera(lambda: time.monotonic() < self.until, lambda: "a--b", str(tmp_path), Link(self.nm),
                             lambda name, **k: self.said.append((name, k)), show=self.shown.append,
                             make_view=lambda **k: LiveView(url="rtsp://127.0.0.1/xxx.mov", host="127.0.0.1", port=self.cam.port, **k),
                             setting=lambda: R.view_setting(self.at_the_fake(R.STATUS_URL)),
                             turn=lambda: R.turn_to_rear(self.at_the_fake(R.REAR_URL)), sleep=lambda s: time.sleep(0.01))

  def at_the_fake(self, url):
    return url.replace(R.HOST, f"127.0.0.1:{self.cam.web_port}")

  def turned(self):
    return self.cam.web.count(TURN)

  def run(self, seconds):
    self.until = time.monotonic() + seconds
    while time.monotonic() < self.until + 0.05:
      self.rear.step()

  @property
  def file(self):
    return self.root / "a--b--0" / NAME

  def states(self):
    return [k["state"] for n, k in self.said if n == "rear_camera"]


@contextlib.contextmanager
def patched(**names):
  """constants of the program made small for the time of a test"""
  names = {"VIEW_AGAIN_S": 0.2, "VIEW_SILENT_S": 0.5, "SETTLE_S": 0.0, **names}
  was = {k: getattr(R, k) for k in names}
  ask, L.ASK_S = L.ASK_S, 0.0
  for k, v in names.items():
    setattr(R, k, v)
  try:
    yield
  finally:
    L.ASK_S = ask
    for k, v in was.items():
      setattr(R, k, v)


def with_rig(**names):
  """the test gets rig(**settings of the pretend dash cam); everything is closed at the end"""
  def wrap(test):
    @in_a_folder
    def run(folder):
      made = []

      def rig(**kw):
        (folder / str(len(made))).mkdir()
        made.append(Rig(folder / str(len(made)), **kw))
        return made[-1]
      with patched(**names):
        try:
          test(rig)
        finally:
          for r in made:
            r.cam.close()
    run.__name__ = test.__name__
    return run
  return wrap


@with_rig()
def test_a_drive_is_recorded_and_park_lets_go(rig):
  r = rig()
  r.run(1.0)
  assert [x for x in r.states() if x != R.JOINING] == [R.RECORDING, R.PARKED] and r.file.stat().st_size > 50000
  assert not r.nm.on and [x for x in r.shown if x != "looking for the dash cam"] == ["recording", "parked"]
  assert set(r.cam.web) == {"/?custom=1&cmd=3014"}        # nothing else is ever asked of the dash cam


@with_rig()
def test_any_other_view_is_never_recorded(rig):
  for view in ("0", "1", "3", "4", "12", "-1"):
    r = rig(view=view, obeys=False)
    r.run(0.2)
    assert [x for x in r.states() if x != R.JOINING] == [R.NOT_REAR, R.PARKED] and not r.file.exists() and r.cam.viewers == 0, view
    assert any("wrong view" in x for x in r.shown)


@with_rig(TURN_S=(0.1,))
def test_no_picture_of_another_view_is_ever_stored(rig):
  """changed and changed back while it runs: no trace of it. (A change shorter than the time between two looks cannot be noticed.)"""
  for away in (0.3, 0.6):
    r = rig(fps=100.0)
    t0 = time.monotonic()
    r.cam.__class__ = type("Moving", (FakeDashCam,), {"view": property(lambda self: "3" if 0.45 < time.monotonic() - t0 < 0.45 + away else "2",
                                                                       lambda self, v: None)})
    r.cam.__dict__.pop("view", None)
    r.run(1.8)
    data = b"".join(p.read_bytes() for p in r.root.rglob("*.ts"))
    assert R.NOT_REAR in r.states() and len(data) > 20000 and OTHER_VIEW not in data, away


@with_rig()
def test_no_answer_about_the_view_is_not_a_yes(rig):
  r = rig(view="")
  r.run(0.4)
  assert R.NO_ANSWER in r.states() and not r.file.exists() and r.turned() == 0      # and nothing is set blindly


def test_the_one_thing_that_is_ever_set():
  """a neighbour of this command formats the card"""
  import inspect
  assert R.REAR_URL == "http://192.168.1.254/?custom=1&cmd=3028&par=2" and R.STATUS_URL == "http://192.168.1.254/?custom=1&cmd=3014"
  assert inspect.getsource(R).count("cmd=") == 2 and inspect.getsource(R).count("par=") == 1


@with_rig(TURN_S=(0.1,), SETTLE_S=0.5)
def test_a_wrong_view_is_set_back_and_then_recorded(rig):
  for view in ("0", "1", "3"):
    r = rig(view=view, fps=100.0, lag=0.35)                # the first pictures afterwards still show the other camera
    r.run(1.8)
    assert r.turned() == 1 and [x for x in r.states() if x != R.JOINING] == [R.NOT_REAR, R.RECORDING, R.PARKED], (view, r.states())
    assert r.file.stat().st_size > 10000 and OTHER_VIEW not in r.file.read_bytes(), view
    assert [k for n, k in r.said if n == "rear_camera_turn"] == [{"view": view, "answer": "0", "tries": 1}]


@with_rig(TURN_S=(0.1,))
def test_it_is_set_back_every_time_not_only_once(rig):
  r = rig()
  t0 = time.monotonic()
  todo = [(0.5, "0"), (1.1, "3"), (1.7, "1")]
  ask = r.rear._setting

  def setting():
    if todo and time.monotonic() - t0 > todo[0][0]:
      r.cam.view = todo.pop(0)[1]
    return ask()
  r.rear._setting = setting
  r.run(2.6)
  data = r.file.read_bytes()
  assert not todo and r.turned() == 3 and r.states().count(R.RECORDING) == 4 and OTHER_VIEW not in data


@with_rig(TURN_S=(0.1, 0.2, 0.4))
def test_a_dash_cam_that_refuses_is_asked_less_and_less_and_shown_as_wrong(rig):
  r = rig(view="0", obeys=False)
  r.run(1.6)                                               # at 0, 0.1, 0.3, 0.7, 1.1, 1.5
  assert 4 <= r.turned() <= 6 and not r.file.exists() and r.cam.viewers == 0
  assert [x for x in r.states() if x != R.JOINING] == [R.NOT_REAR, R.PARKED]
  assert {k["answer"] for n, k in r.said if n == "rear_camera_turn"} == {"-256"}


@with_rig(TURN_S=(0.1,))
def test_in_park_the_view_is_left_alone(rig):
  r = rig(view="0")
  r.until = 0.0
  for _ in range(30):
    r.rear.step()
  assert r.cam.web == [] and r.cam.view == "0"
  r.until = time.monotonic() + 5                           # into Park just after the look at the view
  ask = r.rear._setting

  def setting():
    r.until = 0.0
    return ask()
  r.rear._setting = setting
  for _ in range(30):
    r.rear.step()
  assert r.turned() == 0 and r.cam.view == "0" and "/?custom=1&cmd=3014" in r.cam.web


class OnRouter(Link):
  """the way over the car's router: there or not, nothing to join"""
  def __init__(self, nm):
    super().__init__(nm)
    self.router, self._there, self.looks = True, False, 0

  @property
  def stays(self):
    return self._there

  def up(self, now):
    return self.up_in_park(now)

  def up_in_park(self, now):
    self.looks += 1
    self._there = self.router
    return self._there

  def down(self, now):
    self._there = False
    return True


def on_router(r, car_on=lambda: True):
  r.rear._link, r.rear._car_on = OnRouter(r.nm), car_on
  return r.rear._link


@with_rig()
def test_on_the_cars_router_it_records_in_park_and_goes_on_into_drive(rig):
  r = rig()
  on_router(r)
  t0 = time.monotonic()
  r.rear._driving = lambda: 0.8 < time.monotonic() - t0 < 1.6         # Park, then Drive
  r.rear._car_on = lambda: time.monotonic() - t0 < 1.6     # then nothing is heard from the car any more
  r.rear.step()                                            # stays in here the whole time
  assert r.states() == [R.RECORDING] and r.file.stat().st_size > 50000
  assert sum(n == "rear_camera_end" for n, _ in r.said) == 1          # one piece through the change of gear
  r.rear.step()
  assert r.states() == [R.RECORDING, R.PARKED] and r.nm.did("up") == 0


@with_rig(TURN_S=(0.1,))
def test_on_the_router_the_view_is_set_back_in_park_too(rig):
  r = rig(view="0")
  on_router(r)
  t0 = time.monotonic()
  r.rear._driving, r.rear._car_on = lambda: False, lambda: time.monotonic() - t0 < 1.2
  while time.monotonic() - t0 < 1.2:
    r.rear.step()
  assert r.turned() == 1 and r.states()[:2] == [R.NOT_REAR, R.RECORDING] and OTHER_VIEW not in r.file.read_bytes()


@with_rig()
def test_a_dash_cam_that_does_not_answer_in_park_is_no_fault(rig):
  r = rig(view="")
  on_router(r)
  r.rear._driving = lambda: False
  for _ in range(12):
    r.rear.step()
  assert set(r.states()) <= {R.PARKED} and not r.file.exists() and r.turned() == 0
  assert any(n == "rear_camera_park" for n, _ in r.said)


@with_rig(RETRY_S=(30.0,))
def test_a_fault_from_the_drive_is_gone_at_once_in_park_and_back_in_drive(rig):
  r = rig(view="")
  on_router(r)
  for driving, want in ((True, R.NO_ANSWER), (False, R.PARKED), (True, R.NO_ANSWER)):     # the long wait holds up neither
    r.rear._driving = lambda d=driving: d
    r.rear.step()
    assert r.states()[-1] == want


@with_rig(TURN_S=(30.0,))
def test_a_wait_from_park_does_not_hold_up_the_drive(rig):
  r = rig(view="0")
  on_router(r)
  r.rear._turn, asked = lambda: "0", []
  r.rear._setting = lambda: asked.append(1) or "0"        # it refuses
  for driving, looks in ((False, 1), (False, 1), (True, 2), (True, 2)):
    r.rear._driving = lambda d=driving: d
    r.rear.step()
    assert len(asked) == looks


@with_rig(UNSAVED_S=0.3, VIEW_SILENT_S=0.9)
def test_a_dash_cam_that_goes_silent_in_the_middle_of_it_is_a_fault_only_out_of_park(rig):
  for driving in (False, True):
    r = rig()
    on_router(r)
    answers = [R.REAR] * 3
    r.rear._driving, r.rear._setting = lambda d=driving: d, lambda a=answers: a.pop() if a else None
    r.rear.step()
    assert (R.NOT_SAVING in r.states()) == driving and r.states()[-1] == (R.NO_ANSWER if driving else R.PARKED)


@with_rig()
def test_in_park_without_the_router_nothing_is_asked_of_the_dash_cam(rig):
  r = rig(view="0")
  on_router(r).router = False
  r.rear._driving = lambda: False
  for _ in range(30):
    r.rear.step()
  assert r.cam.web == [] and r.cam.view == "0" and set(r.states()) == {R.PARKED}


@with_rig()
def test_its_own_network_is_still_left_in_park(rig):
  """Rig's link is the dash cam's own network; the car stays on"""
  r = rig()
  r.rear._car_on = lambda: True
  r.run(1.0)
  assert r.states()[-1] == R.PARKED and not r.nm.on


def test_the_car_counts_as_on_only_while_it_is_heard():
  t = [0.0]
  d = R.Driving(clock=lambda: t[0])
  assert not d.car_on
  for t[0], park, want in ((1, True, True), (2.5, None, True), (3.5, None, False), (4, False, True)):
    d.update(park)
    assert d.car_on is want, t[0]


def test_an_answer_is_never_followed_elsewhere_and_never_waited_for_long():
  import http.server
  import threading
  asked = []

  class Page(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
      pass

    def do_GET(self):
      asked.append(self.path)
      if "3014" in self.path:                              # a byte now and then, for ever
        try:
          self.send_response(200)
          self.end_headers()
          for _ in range(60):
            self.wfile.write(b"x")
            time.sleep(0.1)
        except OSError:
          pass
      else:
        self.send_response(302)
        self.send_header("Location", "/elsewhere")
        self.end_headers()
  s = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Page)
  s.daemon_threads = True
  threading.Thread(target=s.serve_forever, daemon=True).start()
  was, R.ANSWER_S = R.ANSWER_S, 0.4
  try:
    here = f"127.0.0.1:{s.server_address[1]}"
    assert R.turn_to_rear(R.REAR_URL.replace(R.HOST, here)) is None and asked == [TURN]
    t0 = time.monotonic()
    assert R.view_setting(R.STATUS_URL.replace(R.HOST, here)) is None and time.monotonic() - t0 < 1.5
  finally:
    R.ANSWER_S = was
    s.shutdown()
    s.server_close()


def test_a_dash_cam_that_does_not_answer_the_change_is_no_trouble():
  assert R.turn_to_rear("http://127.0.0.1:9/?custom=1&cmd=3028&par=2") is None


@with_rig(RETRY_S=(0.05,))
def test_a_broken_view_is_opened_again(rig):
  r = rig(cut_after=80)
  r.run(1.6)
  assert r.cam.viewers >= 2 and r.file.stat().st_size > 0 and R.RECORDING in r.states()
  assert any(n == "rear_camera_end" and "closed" in k["why"] for n, k in r.said)


@in_a_folder
def test_nothing_is_written_before_the_dash_cam_vouches_for_it(tmp_path):
  from openpilot.sunnypilot.rear_camera.live_view import Picture
  from openpilot.sunnypilot.rear_camera.recorder import Recorder
  for n in (0, 1):
    (tmp_path / f"r--{n}").mkdir()
  now = [0]
  rec = Recorder(lambda: str(tmp_path / f"r--{now[0]}"))

  def add(i):
    rec.add(Picture(i * 3750, 5 + i / 24, picture(i, i % 5 == 0, 200), i % 5 == 0, False))
  for i in range(20):
    now[0] = int(i >= 13)
    add(i)
  assert not list(tmp_path.rglob("*.ts"))                 # as after a power cut
  rec.sure()
  assert rec.pictures == 20 and all((tmp_path / f"r--{n}" / NAME).exists() for n in (0, 1))     # both minutes, late
  sizes = [os.path.getsize(tmp_path / f"r--{n}" / NAME) for n in (0, 1)]
  for i in range(20, 30):
    add(i)
  rec.drop()
  rec.sure()
  assert sizes == [os.path.getsize(tmp_path / f"r--{n}" / NAME) for n in (0, 1)]


@with_rig()
def test_a_dash_cam_that_goes_silent_about_the_view_leaves_nothing_unvouched(rig):
  r = rig()
  size, asked = [], []

  def setting():
    asked.append(1)
    if len(asked) == 3:
      size.append(r.file.stat().st_size)
    return R.REAR if len(asked) in (1, 2, 4) else None    # the first look, one more, and one between two silences
  r.rear._setting = setting
  r.run(1.5)
  end = next(k for n, k in r.said if n == "rear_camera_end")
  assert end["why"] == "view unknown" and size and r.file.stat().st_size == size[0]   # what the second answer vouched for, nothing after


@with_rig()
def test_a_disk_that_cannot_be_written_is_said(rig):
  from openpilot.sunnypilot.rear_camera import recorder
  r = rig()
  was, recorder.NAME = recorder.NAME, "no/such/folder.ts"
  try:
    r.run(0.6)
  finally:
    recorder.NAME = was
  assert R.NOT_SAVING in r.states()


@with_rig(RETRY_S=(0.05,), GOOD_S=0.8)
def test_a_fault_that_keeps_coming_back_stays_on_the_screen(rig):
  r = rig(cut_after=80)                                   # breaks off every 0.4 s, and works in between
  seen = []
  r.rear._tell = lambda state, now: seen.append(state)
  r.rear._told = -9.0
  R_WRITE, R.WRITE_S = R.WRITE_S, 0.0
  try:
    r.run(2.5)
  finally:
    R.WRITE_S = R_WRITE
  steps = [s for i, s in enumerate(seen) if s != R.JOINING and (i == 0 or s != seen[i - 1])]
  second = [i for i, s in enumerate(steps) if s == R.NO_ANSWER][1]     # the first break is forgiven at once, the second is not
  assert R.RECORDING in steps[:second] and R.RECORDING not in steps[second:] and r.file.stat().st_size > 0


@with_rig()
def test_stopping_the_program_leaves_the_network(rig):
  r = rig()
  r.run(0.3)
  r.nm.on = r.rear._link._maybe_on = True
  r.rear.close()
  assert not r.nm.on and r.shown[-1] == "off"


@with_rig(TURN_S=(0.1,), SETTLE_S=0.5)
def test_late_pictures_of_the_other_view_are_not_stored_either(rig):
  """the pictures come about a second after the settings page: the first ones after a "rear" answer are still from before it"""
  r = rig(fps=100.0, lag=0.35)
  t0 = time.monotonic()
  r.rear._setting = lambda: r.cam.view
  r.cam.__class__ = type("Moving", (FakeDashCam,), {"view": property(lambda self: "3" if 0.9 < time.monotonic() - t0 < 1.3 else "2", lambda self, v: None)})
  r.cam.__dict__.pop("view", None)
  r.run(3.0)
  data = b"".join(p.read_bytes() for p in r.root.rglob("*.ts"))
  assert r.cam.viewers >= 2 and len(data) > 20000 and OTHER_VIEW not in data


@with_rig(UNSAVED_S=0.7)
def test_a_dash_cam_that_answers_only_now_and_then_is_a_fault(rig):
  r = rig()
  asked = []
  r.rear._setting = lambda: asked.append(1) or (R.REAR if len(asked) % 2 else None)
  r.run(2.0)
  assert R.NOT_SAVING in r.states() and R.RECORDING not in r.states()


@with_rig(RETRY_S=(0.05,), GOOD_S=5.0)
def test_one_short_break_is_over_when_it_records_again(rig):
  r = rig(cut_after=150)
  r.run(2.2)
  s = [x for x in r.states() if x != R.JOINING]
  assert s[:3] == [R.RECORDING, R.NO_ANSWER, R.RECORDING]


def test_a_network_joined_by_hand_is_left_even_if_its_entry_cannot_be_put_right():
  nm = Nm(shown="Home:802-11-wireless\n")
  link = Link(nm)
  assert link.down(1.0)
  nm.shown, nm.on, nm.fail = SAVED, True, {"modify"}
  assert link.down(40.0) and not nm.on


def test_leaving_that_fails_is_tried_again_with_a_pause():
  nm = Nm(on=True)
  nm.fail = {"down"}
  link = Link(nm)
  assert not any(link.down(t / 2) for t in range(20)) and nm.did("down") == 4       # 10 s
  nm.fail = set()
  assert link.down(12.0) and not nm.on


@with_rig()
def test_a_stop_in_the_middle_of_joining_still_leaves(rig):
  """the join that was cut short takes effect just after the first call to leave"""
  r = rig()
  nm = r.nm

  class Late(Nm):
    def __call__(self, argv):
      if "up" in argv:
        nm.calls.append(argv)
        raise KeyboardInterrupt
      out = nm(argv)
      if "down" in argv and nm.did("down") == 1:
        nm.on = True
      return out
  r.rear._link._run = Late()
  r.until = time.monotonic() + 5
  try:
    r.rear.step()
  except KeyboardInterrupt:
    r.rear.close()
  assert nm.did("up") == 1 and nm.did("down") == 2 and not nm.on
