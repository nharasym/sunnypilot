"""HL-FEAT(car-router): the dash cam by way of the car's router; no network"""
from openpilot.sunnypilot.car_router.rules import Router
from openpilot.sunnypilot.rear_camera import rear_camerad as R
from openpilot.sunnypilot.rear_camera.link import Link, RouterLink
from openpilot.sunnypilot.rear_camera.live_view import HOST, URL
from openpilot.sunnypilot.rear_camera.tests.test_live import SAVED, Nm, join

NAME = "🐿, My Car: 5"
ROUTER = Router(NAME, "10.9.8.7")
OWN = "My-RearCamera"


class Car(Nm):
  """also says which Wi-Fi the device is on; NetworkManager joins the router by itself whenever the dash cam's network is left"""
  def __init__(self, router=True, **more):
    super().__init__(**more)
    self.router = router

  def __call__(self, argv):
    if "ACTIVE,SSID" in argv:
      self.calls.append(argv)
      now = OWN if self.on else NAME if self.router else "Home"
      return 0, "no:Other\nyes:" + now.replace(":", "\\:") + "\n"
    return super().__call__(argv)


def test_on_the_router_nothing_is_joined_and_nothing_left():
  nm = Car(sight=(NAME.replace(":", "\\:"),))
  link = RouterLink(lambda: ROUTER, nm)
  link.down(0.0)
  downs = nm.did("down")
  assert link.up(1.0) and link.host == "10.9.8.7" and nm.did("up") == 0
  calls = len(nm.calls)
  assert all(link.up(float(t)) for t in range(2, 50)) and len(nm.calls) == calls
  assert link.down(60.0) and link.down(61.0) and nm.did("down") == downs and nm.router
  assert link.up(62.0) and link.host == "10.9.8.7"


def test_the_only_network_ever_left_is_the_dash_cams_own():
  nm = Car()
  link = RouterLink(lambda: ROUTER, nm)
  link.up(0.0), link.lost(5.0), join(link, 11.0), link.lost(20.0), link.down(30.0), link.leave()
  assert nm.did("down") and all(c[-1].endswith(OWN) for c in nm.calls if "down" in c)


def test_a_dash_cam_on_its_own_network_is_found_there_and_later_on_the_router_again():
  nm = Car()                                               # its own network is in sight
  link = RouterLink(lambda: ROUTER, nm)
  assert link.up(0.0) and link.host == "10.9.8.7"
  link.lost(3.0)
  assert not link.up(4.0) and join(link, 9.0) and nm.on and link.host == HOST
  link.lost(20.0)
  assert not nm.on and link.up(30.0) and link.host == "10.9.8.7"


def test_a_dash_cam_that_is_nowhere_is_looked_for_on_the_router_again():
  nm = Car(sight=("Other",))
  link = RouterLink(lambda: ROUTER, nm)
  assert link.up(0.0)
  link.lost(3.0)
  assert not link.up(9.0) and link.up(12.0) and link.host == "10.9.8.7" and nm.did("up") == 0


def test_waiting_for_the_router_is_no_fault():
  for shown in (SAVED, "Home:802-11-wireless\n"):          # its own network saved or not
    nm = Car(router=False, sight=("Other",), shown=shown)
    link = RouterLink(lambda: ROUTER, nm)
    assert not any(link.up(float(t)) for t in range(10)) and link.saved is not False
    nm.router = True
    assert link.up(12.0) and link.host == "10.9.8.7"


def test_a_router_that_is_not_there_is_looked_for_less_and_less():
  """review 2026-12-29: four root commands every 2 s for a whole drive"""
  nm = Car(router=False, sight=("Other",))
  link = RouterLink(lambda: ROUTER, nm)
  assert not any(link.up(t / 2) for t in range(1200)) and len(nm.calls) < 150      # 10 min; without a router it is 73
  nm.router = True
  assert any(link.up(600.0 + t) for t in range(12)) and link.host == "10.9.8.7"
  link.down(700.0)
  nm.router = False
  link.up(701.0)
  nm.router = True
  assert link.up(703.5)                                    # a new drive starts with the short pauses


def test_without_a_router_everything_is_as_before():
  for router in (None, Router(NAME)):
    nm = Car()
    link = RouterLink(lambda router=router: router, nm)
    assert join(link) and nm.on and link.host == HOST
    assert link.down(9.0) and not nm.on
  nm = Car(shown="Home:802-11-wireless\n")
  link = RouterLink(lambda: None, nm)
  assert not join(link) and link.saved is False


def test_the_same_three_pages_at_the_other_address():
  assert R.at(R.STATUS_URL, "10.9.8.7") == "http://10.9.8.7/?custom=1&cmd=3014"
  assert R.at(R.REAR_URL, "10.9.8.7") == "http://10.9.8.7/?custom=1&cmd=3028&par=2"
  assert R.at(URL, "10.9.8.7") == "rtsp://10.9.8.7/xxx.mov"
  assert R.at(R.REAR_URL, HOST) == R.REAR_URL


def test_in_park_only_the_router_counts_and_nothing_is_joined():
  nm = Car(on=True)                                        # an earlier run left the device on the dash cam's own network
  link = RouterLink(lambda: ROUTER, nm)
  assert not link.up_in_park(0.0) and not link.stays       # first off that one
  link.down(0.5)
  assert link.up_in_park(1.0) and link.stays and link.host == "10.9.8.7" and nm.did("up") == 0
  assert link.up(2.0) and link.host == "10.9.8.7"          # into Drive: the same way goes on
  link.down(3.0)
  assert not link.stays


def test_in_park_the_router_is_looked_for_now_and_then():
  nm = Car(router=False)
  link = RouterLink(lambda: ROUTER, nm)
  link.down(0.0)
  calls = len(nm.calls)
  assert not any(link.up_in_park(t / 2) for t in range(1, 120)) and len(nm.calls) - calls <= 6      # a minute
  nm.router = True
  assert any(link.up_in_park(60.0 + t) for t in range(11)) and nm.did("up") == 0


def test_in_park_there_is_nothing_without_a_router_or_an_address():
  for router in (None, Router(NAME)):
    link = RouterLink(lambda router=router: router, Car())
    link.down(0.0)
    assert not link.up_in_park(1.0) and not link.stays
  link = Link(Car())
  link.down(0.0)
  assert not link.up_in_park(1.0) and not link.stays


def test_a_network_joined_in_drive_is_left_in_park_before_the_router_counts():
  nm = Car()
  link = RouterLink(lambda: ROUTER, nm)
  link.up(0.0), link.lost(3.0)
  assert join(link, 9.0) and nm.on and link.host == HOST and not link.stays
  assert not link.up_in_park(20.0) and nm.on
  link.down(20.5)
  assert not nm.on and link.up_in_park(21.0) and link.host == "10.9.8.7"
