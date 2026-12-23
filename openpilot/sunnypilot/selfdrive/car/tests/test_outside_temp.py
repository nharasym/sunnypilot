"""
HL-FEAT(weather-caution): the car's own outside temperature, outside the car port.

The reading itself lives in opendbc (opendbc/sunnypilot/car/toyota/outside_temp.py, tested in
opendbc/car/toyota/tests/test_toyota_outside_temp.py). Here:
  the message   the two CarStateSP fields exist in the schema and the car port's values pass through card's conversion
  log only      nothing in openpilot reads the two fields yet: this release only records them
unittest.TestCase with setUp only (runs under the on-device shim too).
"""
import os
import sys
import types
import unittest

try:  # on-device / CI the compiled libparams_c exists; locally, stub params before importing
  from openpilot.common.params import Params  # noqa: F401
except (ImportError, OSError):  # OSError: ctypes dlopen of libparams_c fails on an unbuilt tree
  def _stub_native(name):
    mod = types.ModuleType(name)
    mod.__getattr__ = lambda attr: type(attr, (), {"__init__": lambda self, *a, **k: None})  # ty: ignore[invalid-assignment]
    sys.modules[name] = mod
    return mod

  params_stub = _stub_native("openpilot.common.params")
  params_stub.Params = type("Params", (), {"get": lambda *a, **k: None, "get_bool": lambda *a, **k: False})
  params_stub.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
  _stub_native("msgq.ipc_pyx")
  _stub_native("msgq._ipc")

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.sunnypilot.car.toyota.outside_temp import OutsideTemp
from openpilot.cereal import custom
from openpilot.selfdrive.car.helpers import convert_to_capnp

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
OTHER = "TOYOTA_RAV4_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
ADDR = 0x3B0
FRAME_52_5 = bytes.fromhex("0042003400180000")  # as the car sent it: whole part 52, half bit set

OP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
FIELDS = ("outsideTempC", "outsideTempValid")


def car_interface(platform=HIGHLANDER):
  CarInterface = interfaces[platform]
  CP = CarInterface.get_params(platform, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, platform, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  return CarInterface(CP, CP_SP)


def one_update(CI, frame):
  CI.update([])
  msgs = [(ADDR, frame, 0)] if frame is not None else []
  _, cs_sp = CI.update([(10_000_000, msgs)])
  return cs_sp


class TestOutsideTempMessage(unittest.TestCase):
  def test_the_schema_has_the_two_fields(self):
    msg = custom.CarStateSP.new_message()
    self.assertEqual((msg.outsideTempC, msg.outsideTempValid), (0.0, False))
    msg.outsideTempC, msg.outsideTempValid = 2.5, True
    back = custom.CarStateSP.from_bytes(msg.to_bytes())
    with back as m:
      self.assertEqual((m.outsideTempC, m.outsideTempValid), (2.5, True))

  def test_the_car_ports_struct_has_them_too(self):
    cs_sp = structs.CarStateSP()
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (0.0, False))

  def test_the_real_car_port_reading_passes_through_cards_conversion(self):
    CI = car_interface()
    self.assertIsInstance(CI.CS.outside_temp, OutsideTemp)
    msg = convert_to_capnp(one_update(CI, FRAME_52_5))
    self.assertEqual((msg.outsideTempC, msg.outsideTempValid), (2.5, True))

  def test_half_degree_steps_survive_the_message(self):
    # the message carries a 32 bit float; every half degree of the valid range is exact in it
    for half_steps in range(-80, 121):
      msg = custom.CarStateSP.new_message()
      msg.outsideTempC = half_steps / 2
      self.assertEqual(msg.outsideTempC, half_steps / 2)

  def test_no_frame_is_no_reading_in_the_message(self):
    msg = convert_to_capnp(one_update(car_interface(), None))
    self.assertEqual((msg.outsideTempC, msg.outsideTempValid), (0.0, False))

  def test_another_toyota_reads_nothing(self):
    CI = car_interface(OTHER)
    self.assertIsNone(CI.CS.outside_temp)
    msg = convert_to_capnp(one_update(CI, FRAME_52_5))
    self.assertEqual((msg.outsideTempC, msg.outsideTempValid), (0.0, False))


class TestOutsideTempLogOnly(unittest.TestCase):
  # HL-FEAT(road-weather): one reader, the road weather lookup, which is itself logged only: a cold reading
  # makes it ask the road weather service more often, and that is all. Nothing that drives the car reads the fields.
  READERS = [os.path.join("sunnypilot", "road_weather", "road_weatherd.py")]

  def test_nothing_that_drives_the_car_reads_the_fields(self):
    readers = []
    for root, dirs, files in os.walk(OP):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "third_party", ".git")]
      for name in files:
        if not name.endswith(".py"):
          continue
        path = os.path.join(root, name)
        with open(path, encoding="utf-8", errors="replace") as f:
          text = f.read()
        if any(field in text for field in FIELDS):
          readers.append(os.path.relpath(path, OP))
    self.assertEqual(self.READERS, readers)


if __name__ == "__main__":
  unittest.main()
