"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(car-router): the program that chooses between the car's router and mobile data (rules.py says why and how). Runs always; without the
owner's file it does nothing but for the switch Mobile Data (mobile_data.py). It only runs network commands, at low priority; nothing in the
driving stack waits for it, and the manager starts it again while parked.
"""
import os
import time
from collections.abc import Callable

from openpilot.sunnypilot.car_router import rules
from openpilot.sunnypilot.car_router.mobile_data import MobileData
from openpilot.sunnypilot.home_tunnel import rules as tunnel_rules
from openpilot.sunnypilot.home_tunnel.home_tunneld import plain_runner, sudo_runner

NICE = 10
Runner = Callable[[list[str]], tuple[int, str]]


class CarRouterDaemon:
  def __init__(self, root: Runner = sudo_runner, plain: Runner = plain_runner, load: Callable[[], rules.Router | None] = rules.load,
               tell: Callable[[str | None, bool, float], None] = rules.write, clock: Callable[[], float] = time.monotonic,
               log: Callable[[str], None] = lambda text: None,
               forced: Callable[[float], bool] = rules.forced):
    self.forced = forced       # HL-FEAT(force-upload)
    self.root, self.plain, self.load, self.tell, self.clock, self.log = root, plain, load, tell, clock, log
    self.home = False
    self._misses, self._blind, self._look_at, self._fix_at = 0, 0, 0.0, 0.0
    self._release_at: float | None = 0.0       # an earlier run may have left its way out behind

  def tick(self) -> None:
    now = self.clock()
    router = self.load()
    on_it, ways = False, None
    if router is not None or self.home or self._release_at is not None:
      ways = self._ways()
    if router is not None:
      on_it = self._on(router)
    if router is not None and (on_it is None or ways is None):     # a read that did not work says nothing: once is let pass
      self._blind += 1
      if self._blind >= rules.LOST_AFTER:
        self._decide(now, None, ways or [])
    else:
      self._blind = 0
      self._decide(now, router if on_it else None, ways or [])
    if router is not None or self.home:
      self.tell(router.ssid if router is not None and (on_it or self.home) else None, self.home, self.clock())
    if self._release_at is not None and self.clock() >= self._release_at and not (on_it and self.forced(self.clock())):
      self._release()

  def _decide(self, now: float, router: rules.Router | None, ways: list[rules.WayOut]) -> None:
    """router: only while the device is on its Wi-Fi"""
    way = rules.router_way(ways)
    if router is None or way is None:
      self._gone("not on the car's router")
      self._misses, self._look_at = 0, 0.0     # looked for at once after the next join
    else:
      if way.metric <= rules.MOBILE_METRIC and now >= self._fix_at:
        self._fix_at = now + rules.RETRY_S
        self._last_choice()
        ways = self._ways() or []              # that takes our own way out away as well
      if router.home is None:
        self._gone("no server at home is named")
      elif now >= self._look_at:
        self._look(now, way.gateway)
      mine = rules.ours(ways)
      # HL-FEAT(force-upload): only the router leads to the server at home; the device's own mobile data does not
      if (self.home or self.forced(self.clock())) and (mine is None or mine.gateway != way.gateway) and self.root(rules.prefer_command(way.gateway))[0] != 0:
        self._gone("the way out could not be set")
    if not self.home and self._release_at is None and rules.ours(ways) is not None and not (router is not None and self.forced(self.clock())):
      self._release_at = now                   # ours, and nobody wants it

  def _on(self, router: rules.Router) -> bool | None:
    """None: could not be asked, or no Wi-Fi is named (also for a moment while the list is made anew)"""
    rc, out = self.plain(tunnel_rules.wifi_name_command())
    name = tunnel_rules.wifi_name(out) if rc == 0 else None
    return None if name is None else name == router.ssid

  def _ways(self) -> list[rules.WayOut] | None:
    """None: could not be asked, which is not "there are none\""""
    rc, out = self.plain(rules.show_command())
    return rules.ways_out(out) if rc == 0 else None

  def _look(self, now: float, gateway: str) -> None:
    rc = self.root(rules.check_command(gateway))[0]
    if rc == 0:
      self._misses, self._release_at = 0, None
      if not self.home:
        self.home = True
        self.log("car_router: at home")
    else:
      self._misses += rules.LOST_AFTER if rc == rules.SAID_AWAY else 1     # the router's own word counts at once
      if self._misses >= rules.LOST_AFTER:
        self._gone("the router is not at home, or home does not answer")
    self._look_at = now + (rules.CHECK_SLOW_S if self._misses >= rules.SLOW_AFTER else rules.CHECK_S)

  def _gone(self, why: str) -> None:
    if self.home:
      self.home, self._release_at = False, self.clock() + rules.RELEASE_S
      self.log(f"car_router: not at home: {why}")

  def _release(self) -> None:
    ways = self._ways()
    if ways is not None and (rules.ours(ways) is None or self.root(rules.release_command())[0] == 0):
      self._release_at = None

  def _last_choice(self) -> None:
    rc, out = self.plain(rules.active_command())
    uuid = rules.active_entry(out) if rc == 0 else None
    if uuid is None or self.root(rules.last_choice_command(uuid))[0] != 0 or self.root(rules.reapply_command())[0] != 0:
      self.log("car_router: the router could not be made the last choice")


def main() -> None:
  from openpilot.common.swaglog import cloudlog

  try:
    os.nice(NICE)
  except OSError:
    pass
  daemon = CarRouterDaemon(log=cloudlog.warning)
  mobile = MobileData(sudo_runner, plain_runner, log=cloudlog.warning)   # HL-FEAT(mobile-data)
  while True:
    try:
      daemon.tick()
    except Exception:
      cloudlog.exception("car_router.tick_failed")
    try:
      mobile.tick(time.monotonic())
    except Exception:
      cloudlog.exception("mobile_data.tick_failed")
    time.sleep(rules.TICK_S)


if __name__ == "__main__":
  main()
