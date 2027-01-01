"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-camera): records the dash cam's rear view with the drive (process_config: only while the car is on, only with the switch RearCamera).

Joins the dash cam's Wi-Fi once the car is out of Park (link.py), sees to it that its live view is set to the REAR camera, reads it
(live_view.py) and writes it into the drive's folders (recorder.py), from where the archive sends it with the low-res video. In Park
it lets go of all of it at once: the device can be on one Wi-Fi at a time, and the archive needs the one at home.
HL-FEAT(rear-in-park): by way of the car's router both work at the same time, so there it goes on in Park as long as the car is on (owner,
2026-12-31). A dash cam that does not answer in Park is no fault on the screen; it is looked for again every PARK_LOOK_S (link.py).
It controls nothing, nothing waits for it, and selfdrived does not mind when it is not there.
The dash cam is only read, with ONE exception (the owner's rule): while it is recorded its live view belongs to the rear camera, and is set
back whenever it is not. That is REAR_URL, a fixed text: other commands on the same page format its card. In Park without the router nothing
is ever set.
"""
import http.client
import os
import re
import socket
import threading
import time
from collections.abc import Callable

from openpilot.sunnypilot.car_router import rules as car_router
from openpilot.sunnypilot.rear_camera.link import Link, RouterLink
from openpilot.sunnypilot.rear_camera.live_view import HOST, URL, LiveView, StreamError
from openpilot.sunnypilot.rear_camera.recorder import Recorder, newest_segment
from openpilot.sunnypilot.rear_truck.key_picture import put
from openpilot.sunnypilot.rear_camera.status_text import (JOINING, NO_ANSWER, NOT_REAR, NOT_SAVED, NOT_SAVING, PARKED, RECORDING, STATUS_TEXT, WRITE_S,
                                                          write)

NICE = 10
ANSWER_S = 2.5                  # the longest a whole answer may take, however slowly it comes: Park is not heard meanwhile
CORES = (0, 1, 2, 3)            # the small cores; 4 to 7 belong to controls, the screen, the camera and the driving model
STATUS_URL = f"http://{HOST}/?custom=1&cmd=3014"    # all settings, read only
VIEW_CMD, REAR = "3028", "2"    # which camera the live view shows. 2 = the rear camera alone; the front, the cabin and every split or
                                # overlaid view have other numbers. Only this one is ever kept
REAR_URL = f"http://{HOST}/?custom=1&cmd={VIEW_CMD}&par={REAR}"      # the only thing ever changed. One setting by itself: the settings mode
                                # of the dash cam's app, which stops its recording, is not needed for it and never entered
TURN_S = (1.0, 2.0, 5.0, 10.0, 30.0)     # after setting it back: until the next look, longer while it does not take it
VIEW_AGAIN_S = 1.0              # only what lies between two such answers in a row is kept
SETTLE_S = 2.0                  # after a first "rear": the pictures are about a second old, so the next ones may be from before it
VIEW_SILENT_S = 10.0            # without an answer for this long the view is given up; nothing from that time is kept
GOOD_S = 10.0                   # of saving without trouble before a fault counts as over
OUT_OF_PARK_S = 3.0
CAR_FRESH_S = 2.0
RETRY_S = (1.0, 2.0, 5.0, 10.0)
DISK_S = 10.0
REPORT_S = 60.0
UNSAVED_S = 6.0                 # pictures come, but none of them gets into a file: no folder, or the view is not vouched for


def be_polite() -> None:
  for f in (lambda: os.nice(NICE), lambda: os.sched_setaffinity(0, CORES)):   # Linux only
    try:
      f()
    except (AttributeError, OSError, ValueError):
      pass


def _ask(url: str) -> str | None:
  """what the dash cam says about its live view at this address, None when it says nothing. Exactly this address: an answer that points
  somewhere else is not followed"""
  host, path = url.removeprefix("http://").split("/", 1)
  c = http.client.HTTPConnection(host, timeout=1.5)
  end = None
  try:
    c.connect()
    sock = c.sock

    def cut() -> None:
      try:
        sock.shutdown(socket.SHUT_RDWR)
      except OSError:
        pass
    end = threading.Timer(ANSWER_S, cut)
    end.daemon = True
    end.start()
    c.request("GET", "/" + path, headers={"Connection": "close"})
    r = c.getresponse()
    text = r.read(65536).decode("utf-8", "replace") if r.status == 200 else ""
  except (OSError, ValueError, http.client.HTTPException):
    return None
  finally:
    if end is not None:
      end.cancel()
    c.close()
  m = re.search(rf"<Cmd>{VIEW_CMD}</Cmd>\s*<Status>(-?\d+)", text)
  return m.group(1) if m else None


def at(url: str, host: str) -> str:
  """HL-FEAT(car-router): the same page where the dash cam is now (host: car_router/rules.py takes private addresses only)"""
  return url.replace(f"//{HOST}/", f"//{host}/", 1)


def view_setting(url: str = STATUS_URL) -> str | None:
  """which camera the live view shows, or None when the dash cam does not say"""
  return _ask(url)


def turn_to_rear(url: str = REAR_URL) -> str | None:
  """sets the live view to the rear camera; the dash cam's answer ("0" = done), None when there is none. Whether it did is read, not believed"""
  return _ask(url)


class Driving:
  """out of Park for a moment, from fresh carState; in Park (and standing) at once no longer"""

  def __init__(self, clock: Callable[[], float] = time.monotonic):
    self._clock, self._since, self._heard = clock, None, None

  def update(self, park: bool | None, v_ego: float = 0.0) -> bool:
    """park None: nothing new from the car"""
    now = self._clock()
    if park is not None:
      self._heard = now
      if park and v_ego < 0.3:
        self._since = None
      elif self._since is None:
        self._since = now
    if self._heard is None or now - self._heard > CAR_FRESH_S:
      self._since = None
    return self._since is not None and now - self._since >= OUT_OF_PARK_S

  @property
  def car_on(self) -> bool:
    """the car is heard, in whatever gear"""
    return self._heard is not None and self._clock() - self._heard <= CAR_FRESH_S


class RearCamera:
  def __init__(self, driving: Callable[[], bool], route: Callable[[], str | None], root: str, link: Link, report: Callable[..., None],
               show: Callable[[str], None] = lambda text: None, tell: Callable[[str, float], None] = lambda state, now: None,
               make_view: Callable[..., LiveView] = LiveView, setting: Callable[[], str | None] = view_setting,
               turn: Callable[[], str | None] = turn_to_rear, hand_on: Callable[[bytes, float], None] = lambda picture, arrived: None,
               clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
               car_on: Callable[[], bool] = lambda: False):
    self._car_on, self._drove = car_on, False
    self._driving, self._link, self._report, self._make_view, self._setting = driving, link, report, make_view, setting
    self._clock, self._sleep, self._show, self._turn, self._turns = clock, sleep, show, turn, 0
    self._segment = lambda: newest_segment(root, route())
    self._hand_on = hand_on
    self.state, self._next, self._fails = "", 0.0, 0
    self._tell, self._told = tell, -WRITE_S

  def _say(self, state: str, **more) -> None:
    now = self._clock()
    if state != self.state or now - self._told >= WRITE_S:      # for the screen: also how old it is
      self._told = now
      self._tell(state, now)
    if state != self.state:
      self.state = state
      self._report("rear_camera", state=state, **more)
      self._show(STATUS_TEXT[state])

  def _wanted(self) -> bool:
    """out of Park always; in Park only by way of the car's router, where nothing has to be joined or left for it"""
    return self._driving() or (self._link.stays and self._car_on())

  def _shifted(self) -> None:
    """into Park or out of it: what went wrong before is no fault in Park, and no wait from before holds up the other"""
    drove, self._drove = self._drove, self._driving()
    if self._drove != drove:
      self._next, self._fails, self._turns = 0.0, 0, 0
      if drove:
        self._say(PARKED)

  def step(self) -> None:
    """one look at things; while the live view runs it stays in here"""
    self._shifted()
    if not self._driving() and not (self._car_on() and self._link.up_in_park(self._clock())):
      self._link.down(self._clock())
      self._next, self._fails, self._turns = 0.0, 0, 0
      self._say(PARKED)
      return self._sleep(0.5)
    now = self._clock()
    if now < self._next:
      self._say(self.state)
      return self._sleep(0.5)
    if not self._link.up(now):
      self._say(NOT_SAVED if self._link.saved is False else JOINING)
      return self._sleep(0.5)
    view = self._setting()
    if view is None:
      return self._failed("no status")
    if view != REAR:                    # the front or the cabin: not what this is for, and never kept
      return self._turn_back(view)
    self._turns = 0
    self._watch()

  def _turn_back(self, view: str) -> None:
    """to the rear camera, every time it is not; the next step() looks whether it took it"""
    self._say(NOT_REAR, view=view)
    if self._wanted():                  # looked at again: in Park without the router the view is the owner's
      self._report("rear_camera_turn", view=view, answer=self._turn(), tries=self._turns + 1)
    self._next = self._clock() + TURN_S[min(self._turns, len(TURN_S) - 1)]
    self._turns += 1

  def _failed(self, why: str) -> None:
    if not self._driving():             # in Park: no fault, and no other Wi-Fi is tried. up_in_park() looks again later
      self._report("rear_camera_park", why=why)
      self._say(PARKED)
      self._link.down(self._clock())
      return
    self._say(NO_ANSWER, why=why)
    self._next = self._clock() + RETRY_S[min(self._fails, len(RETRY_S) - 1)]
    self._fails += 1
    if self._fails % 2 == 0:            # twice in a row: perhaps no longer on its Wi-Fi
      self._link.lost(self._clock())

  def _watch(self) -> None:
    live = self._make_view(stop=lambda: not self._wanted())
    recorder = Recorder(self._segment)
    checked = heard = told = start = self._clock()
    vouched, saving, last = True, None, start              # step() has just heard "rear"
    clean = start + SETTLE_S
    full = False
    why, wrong = "", None
    try:
      live.open()
      recorder.parameter_sets(live.parameter_sets)
      for p in live.pictures():
        recorder.add(p)
        now = self._clock()
        if now < clean:
          recorder.drop()
        if now - last > UNSAVED_S:
          saving = None
          self._say(NOT_SAVING if vouched or self._driving() else self.state)     # in Park a dash cam gone silent is no fault
        else:
          self._say(self.state)
        if now - told >= REPORT_S:
          told = now
          self._report("rear_camera_minute", pictures=recorder.pictures, bytes=recorder.bytes, skipped=recorder.skipped, lost=live.depacketizer.lost)
        if now - checked >= VIEW_AGAIN_S:
          view, checked = self._setting(), now
          if view == REAR and vouched:
            before = recorder.pictures
            recorder.sure()
            if recorder.vouched_key is not None:      # HL-FEAT(rear-truck): only what the dash cam vouched for goes on to the truck finder
              self._hand_on(*recorder.vouched_key)
            heard = now
            if recorder.pictures > before:
              last, saving = now, now if saving is None else saving
              if self._fails <= 1 or now - saving >= GOOD_S:
                self._say(RECORDING)      # after one break at once; a fault that came back is over only once it has gone well for a while
              if now - saving >= GOOD_S:
                self._fails = 0
          elif view == REAR:
            recorder.drop()               # what came while it did not answer: nobody vouches for that
            vouched, heard, clean = True, now, now + SETTLE_S
          elif view is not None:
            wrong, why = view, "view changed"
            break
          else:
            recorder.drop()
            vouched = False
            if now - heard > VIEW_SILENT_S:
              why = "view unknown"
              break
    except StreamError as e:
      why = str(e)
    except OSError as e:                # writing: disk full, folder gone
      why, full = f"write {e!r}", True
    finally:
      live.close()
    if recorder.holding and vouched and wrong is None and not full and self._setting() == REAR:   # the last second, if it still vouches for it
      try:
        recorder.sure()
      except OSError as e:
        why, full = f"write {e!r}", True
    recorder.drop()
    self._report("rear_camera_end", why=why, seconds=round(self._clock() - start, 1), pictures=recorder.pictures, bytes=recorder.bytes,
                 skipped=recorder.skipped, lost=live.depacketizer.lost)
    self._shifted()                     # perhaps long ago, in the middle of it
    if wrong is not None:
      self._turn_back(wrong)
    elif full:
      self._fails += 1
      self._say(NOT_SAVING, why=why)
      self._next = self._clock() + DISK_S
    elif why:
      self._failed(why)

  def close(self) -> None:
    """a last try to leave the network, one or two short calls; if that fails the next start does it"""
    self._link.leave()
    if self._link.joining:              # the join that was just started may finish after that call
      time.sleep(0.5)
      self._link.leave()
    self._show("off")


def run() -> None:
  be_polite()

  import openpilot.cereal.messaging as messaging
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog

  sm, params, state = messaging.SubMaster(["carState"]), Params(), Driving()
  looked = [0.0, False]

  def driving() -> bool:
    now = time.monotonic()
    if now - looked[0] >= 0.2:          # asked for every packet; the car is asked five times a second
      sm.update(0)
      cs = sm["carState"]
      looked[:] = [now, state.update(str(cs.gearShifter) == "park" if sm.updated["carState"] else None, cs.vEgo)]
    return looked[1]

  def car_on() -> bool:
    driving()
    return state.car_on

  link = RouterLink(car_router.load)
  rear = RearCamera(driving, lambda: params.get("CurrentRoute"), Paths.log_root(), link, cloudlog.event,
                    show=lambda text: params.put("RearCameraStatus", text), tell=write, hand_on=put, car_on=car_on,
                    make_view=lambda stop: LiveView(at(URL, link.host), link.host, stop=stop),
                    setting=lambda: view_setting(at(STATUS_URL, link.host)), turn=lambda: turn_to_rear(at(REAR_URL, link.host)))
  try:
    while True:
      try:
        rear.step()
      except Exception as e:            # said once per kind of trouble, never the end of the program
        cloudlog.exception(f"rear_camera: {type(e).__name__}")
        time.sleep(5.0)
  finally:
    rear.close()


def main() -> None:
  try:
    run()
  except KeyboardInterrupt:
    pass


if __name__ == "__main__":
  main()
