"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(rear-camera): records the dash cam's rear view with the drive (process_config: only while driving, only with the switch RearCamera).

Joins the dash cam's Wi-Fi once the car is out of Park (link.py), checks that its live view is set to the REAR camera, reads it
(live_view.py) and writes it into the drive's folders (recorder.py), from where the archive sends it with the low-res video. In Park
it lets go of all of it at once. It controls nothing, nothing waits for it, and selfdrived does not mind when it is not there.
The dash cam is only ever read: status page and live view, never a setting, a file or a command that changes something.
"""
import http.client
import os
import re
import time
import urllib.request
from collections.abc import Callable

from openpilot.sunnypilot.rear_camera.link import Link
from openpilot.sunnypilot.rear_camera.live_view import HOST, LiveView, StreamError
from openpilot.sunnypilot.rear_camera.recorder import Recorder, newest_segment
from openpilot.sunnypilot.rear_camera.status_text import (JOINING, NO_ANSWER, NOT_REAR, NOT_SAVED, NOT_SAVING, PARKED, RECORDING, STATUS_TEXT, WRITE_S,
                                                          write)

NICE = 10
CORES = (0, 1, 2, 3)            # the small cores; 4 to 7 belong to controls, the screen, the camera and the driving model
STATUS_URL = f"http://{HOST}/?custom=1&cmd=3014"    # all settings, read only
VIEW_CMD, REAR = "3028", "2"    # which camera the live view shows. 2 = the rear camera alone; the front, the cabin and every split or
                                # overlaid view have other numbers. Only this one is ever kept
VIEW_AGAIN_S = 1.0              # only what lies between two such answers in a row is kept
SETTLE_S = 2.0                  # after a first "rear": the pictures are about a second old, so the next ones may be from before it
VIEW_SILENT_S = 10.0            # without an answer for this long the view is given up; nothing from that time is kept
GOOD_S = 10.0                   # of saving without trouble before a fault counts as over
OUT_OF_PARK_S = 3.0
CAR_FRESH_S = 2.0
RETRY_S = (1.0, 2.0, 5.0, 10.0)
NOT_REAR_S = 10.0
REPORT_S = 60.0
UNSAVED_S = 6.0                 # pictures come, but none of them gets into a file: no folder, or the view is not vouched for


def be_polite() -> None:
  for f in (lambda: os.nice(NICE), lambda: os.sched_setaffinity(0, CORES)):   # Linux only
    try:
      f()
    except (AttributeError, OSError, ValueError):
      pass


def view_setting(url: str = STATUS_URL) -> str | None:
  """which camera the live view shows, or None when the dash cam does not say"""
  try:
    with urllib.request.urlopen(url, timeout=1.5) as r:
      text = r.read(65536).decode("utf-8", "replace")
  except (OSError, ValueError, http.client.HTTPException):
    return None
  m = re.search(rf"<Cmd>{VIEW_CMD}</Cmd>\s*<Status>(-?\d+)", text)
  return m.group(1) if m else None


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


class RearCamera:
  def __init__(self, driving: Callable[[], bool], route: Callable[[], str | None], root: str, link: Link, report: Callable[..., None],
               show: Callable[[str], None] = lambda text: None, tell: Callable[[str, float], None] = lambda state, now: None,
               make_view: Callable[..., LiveView] = LiveView, setting: Callable[[], str | None] = view_setting,
               clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep):
    self._driving, self._link, self._report, self._make_view, self._setting = driving, link, report, make_view, setting
    self._clock, self._sleep, self._show = clock, sleep, show
    self._segment = lambda: newest_segment(root, route())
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

  def step(self) -> None:
    """one look at things; while the live view runs it stays in here"""
    if not self._driving():
      self._link.down(self._clock())
      self._next, self._fails = 0.0, 0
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
    if view != REAR:                    # the front or the cabin: not what this is for, and nobody asked for it
      self._say(NOT_REAR, view=view)
      self._next = self._clock() + NOT_REAR_S
      return None
    self._watch()

  def _failed(self, why: str) -> None:
    self._say(NO_ANSWER, why=why)
    self._next = self._clock() + RETRY_S[min(self._fails, len(RETRY_S) - 1)]
    self._fails += 1
    if self._fails % 2 == 0:            # twice in a row: perhaps no longer on its Wi-Fi
      self._link.lost(self._clock())

  def _watch(self) -> None:
    live = self._make_view(stop=lambda: not self._driving())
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
          self._say(NOT_SAVING)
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
    if wrong is not None:
      self._say(NOT_REAR, view=wrong)
      self._next = self._clock() + NOT_REAR_S
    elif full:
      self._fails += 1
      self._say(NOT_SAVING, why=why)
      self._next = self._clock() + NOT_REAR_S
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

  rear = RearCamera(driving, lambda: params.get("CurrentRoute"), Paths.log_root(), Link(), cloudlog.event,
                    show=lambda text: params.put("RearCameraStatus", text), tell=write)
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
