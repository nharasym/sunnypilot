"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(mobile-data): the switch Mobile Data (MobileData, on unless the owner turns it off). Off: the system's program for the device's own SIM is
stopped, so the device is online over Wi-Fi only. The system starts that program at every start of the device, so it is stopped again each time,
once this runs. On: nothing is done, but for starting it again when it was stopped here (STOPPED_PATH, gone with a restart, tells).
A setting that is missing or cannot be read counts as on. car_routerd runs this; it needs no car router.
"""
import os
import sys
from collections.abc import Callable

KEY = "MobileData"
UNIT = "modem.service"
STOPPED_PATH = os.path.join("/tmp" if sys.platform == "darwin" else "/dev/shm", "mobile_data_stopped")
LOOK_S = 15.0       # between two looks whether it still is as it should be, and between two tries
Runner = Callable[[list[str]], tuple[int, str]]


def read_switch() -> bool | None:
  """missing, empty or unreadable: on, as shipped. None: no answer at all, which changes nothing"""
  from openpilot.common.params import Params
  value = Params().get(KEY, return_default=True)
  return value if isinstance(value, bool) else None


class MobileData:
  def __init__(self, root: Runner, plain: Runner, switch: Callable[[], bool | None] = read_switch, log: Callable[[str], None] = lambda text: None,
               stopped_path: str = STOPPED_PATH):
    self.root, self.plain, self.switch, self.log, self.stopped_path = root, plain, switch, log, stopped_path
    self._look_at = 0.0
    self._last: bool | None = None

  def tick(self, now: float) -> None:
    want = self.switch()
    if want is None:
      return
    if want != self._last:
      self._look_at, self._last = now, want      # a press counts at once
    if now < self._look_at or (want and not os.path.exists(self.stopped_path)):
      return
    self._look_at = now + LOOK_S
    state = self.plain(["systemctl", "is-active", UNIT])[1].strip()
    if want:
      if state in ("active", "activating"):
        os.remove(self.stopped_path)
      elif state in ("inactive", "failed") and self._do("start"):
        self.log("mobile data: on again")
    elif state in ("active", "activating"):
      with open(self.stopped_path, "w"):         # first: whatever happens next, it is known who stopped it
        pass
      if self._do("stop"):
        self.log("mobile data: switched off")

  def _do(self, what: str) -> bool:
    return self.root(["systemctl", "--no-block", what, UNIT])[0] == 0
