"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# HL-FIX(egpu-turn-clear): upstream's ModelState.clear_turn_desire (#2205) blanks the turn columns of the desire history in place
# through the host mapping. The eGPU's memory sits across the USB link (tinygrad USBMMIOInterface, no .mv), so as_memoryview()
# hands back a copy and the clear was lost on the car's main model. The eGPU branch reads the queue in one transfer, blanks the
# turns and writes it back in one. These tests run tinygrad's real USBMMIOInterface over a fake link (pcie reads / writes on a
# byte array, counted), pin that only the turn columns change, one read + at most one write per queue, that it never raises,
# and that a host-mapped queue still takes upstream's in-place path. Fakes only: no GPU tensors, no Params, no messaging, no
# raylib; runs under the on-device gate shim (unittest.TestCase with setUp).
from types import SimpleNamespace
from typing import cast
import unittest
from unittest.mock import patch

import numpy as np
from tinygrad.runtime.support.usb import USBMMIOInterface

import openpilot.sunnypilot.modeld_v2.modeld as modeld
from openpilot.cereal import log
from openpilot.sunnypilot.modeld_v2.modeld import ModelState, clear_turn_desire_over_link

DESIRE_LEN = 8
TURNS = [log.Desire.turnLeft, log.Desire.turnRight]
OTHERS = [i for i in range(DESIRE_LEN) if i not in TURNS]
BASE = 64  # the queue's offset inside the fake device memory: the view offset must be honoured


def history(dtype=np.float32, frames=100):
  return (np.arange(frames * DESIRE_LEN, dtype=np.float64).reshape(frames, 1, DESIRE_LEN) % 7 + 1).astype(dtype)


class FakeLink:
  def __init__(self, mem: bytearray, fail_read=False, fail_write=False):
    self.mem, self.fail_read, self.fail_write = mem, fail_read, fail_write
    self.reads = self.writes = 0

  def pcie_mem_read(self, addr, nbytes):
    self.reads += 1
    if self.fail_read:
      raise OSError("usb read timed out")
    return memoryview(bytes(self.mem[addr:addr + nbytes]))

  def pcie_mem_write(self, addr, data):
    self.writes += 1
    if self.fail_write:
      raise OSError("usb write timed out")
    self.mem[addr:addr + len(data)] = data


class FakeDev:
  def __init__(self, fail=False):
    self.syncs, self.fail = 0, fail

  def synchronize(self):
    self.syncs += 1
    if self.fail:
      raise RuntimeError("chestnut failed")


def link_queue(arr, **link_kw):
  mem = bytearray(b'\xAA' * BASE) + bytearray(arr.tobytes()) + bytearray(b'\xBB' * 32)
  link, dev = FakeLink(mem, **link_kw), FakeDev()
  host = USBMMIOInterface(link, 0, len(mem), fmt='B').view(BASE, arr.nbytes, fmt='B')
  # as_memoryview as tinygrad does it for a host without .mv: a copy, so upstream's in-place clear on it is lost
  buf = SimpleNamespace(nbytes=arr.nbytes, allocator=SimpleNamespace(dev=dev), get_storage=lambda: SimpleNamespace(host=host),
                        as_memoryview=lambda allow_zero_copy=False: memoryview(bytearray(host[0:arr.nbytes])))
  queue = SimpleNamespace(shape=arr.shape, dtype=SimpleNamespace(fmt=arr.dtype.char), uop=SimpleNamespace(buffer=buf))
  return queue, link, dev


def on_device(queue, link):
  buf = queue.uop.buffer
  return np.frombuffer(bytes(link.mem[BASE:BASE + buf.nbytes]), dtype=queue.dtype.fmt).reshape(queue.shape)


def mapped_queue(arr, host_has_mv=True):
  host = SimpleNamespace(mv=memoryview(arr).cast('B')) if host_has_mv else None
  buf = SimpleNamespace(nbytes=arr.nbytes, get_storage=lambda: SimpleNamespace(host=host),
                        as_memoryview=lambda allow_zero_copy=False: memoryview(arr).cast('B'))
  return SimpleNamespace(shape=arr.shape, dtype=SimpleNamespace(fmt=arr.dtype.char), uop=SimpleNamespace(buffer=buf))


def clear(input_queues):
  model = SimpleNamespace(constants=SimpleNamespace(DESIRE_LEN=DESIRE_LEN), adapter=SimpleNamespace(input_queues=input_queues))
  ModelState.clear_turn_desire(cast(ModelState, model))


class TestOverLink(unittest.TestCase):
  def setUp(self):
    self.before = history()
    self.queue, self.link, self.dev = link_queue(self.before.copy())

  def test_blanks_only_turn_columns_float32(self):
    clear_turn_desire_over_link('desire', self.queue)
    after = on_device(self.queue, self.link)
    self.assertTrue((after[..., TURNS] == 0).all())
    np.testing.assert_array_equal(after[..., OTHERS], self.before[..., OTHERS])

  def test_blanks_only_turn_columns_float16(self):
    before = history(np.float16)
    queue, link, _ = link_queue(before.copy())
    clear_turn_desire_over_link('desire', queue)
    after = on_device(queue, link)
    self.assertTrue((after[..., TURNS] == 0).all())
    np.testing.assert_array_equal(after[..., OTHERS], before[..., OTHERS])

  def test_one_sync_one_read_one_write(self):
    clear_turn_desire_over_link('desire', self.queue)
    self.assertEqual((self.dev.syncs, self.link.reads, self.link.writes), (1, 1, 1))

  def test_nothing_to_blank_reads_once_writes_never(self):
    arr = self.before.copy()
    arr[..., TURNS] = 0
    queue, link, _ = link_queue(arr)
    clear_turn_desire_over_link('desire', queue)
    self.assertEqual((link.reads, link.writes), (1, 0))

  def test_memory_around_the_queue_untouched(self):
    clear_turn_desire_over_link('desire', self.queue)
    nbytes = self.queue.uop.buffer.nbytes
    self.assertEqual(bytes(self.link.mem[:BASE]), b'\xAA' * BASE)
    self.assertEqual(bytes(self.link.mem[BASE + nbytes:]), b'\xBB' * 32)

  def test_logs_the_blanked_count(self):
    with patch.object(modeld.cloudlog, 'info') as info:
      clear_turn_desire_over_link('desire', self.queue)
    self.assertEqual(info.call_count, 1)
    self.assertIn(f"desire {self.before[..., TURNS].size} values blanked", info.call_args[0][0])


class TestOverLinkNeverRaises(unittest.TestCase):
  def setUp(self):
    self.before = history()

  def test_read_error_logged_and_swallowed(self):
    queue, link, _ = link_queue(self.before.copy(), fail_read=True)
    with patch.object(modeld.cloudlog, 'exception') as exc:
      clear_turn_desire_over_link('desire', queue)
    self.assertEqual((exc.call_count, link.writes), (1, 0))
    np.testing.assert_array_equal(on_device(queue, link), self.before)

  def test_write_error_logged_and_swallowed(self):
    queue, link, _ = link_queue(self.before.copy(), fail_write=True)
    with patch.object(modeld.cloudlog, 'exception') as exc:
      clear_turn_desire_over_link('desire', queue)
    self.assertEqual(exc.call_count, 1)
    np.testing.assert_array_equal(on_device(queue, link), self.before)

  def test_sync_error_logged_and_swallowed(self):
    queue, link, dev = link_queue(self.before.copy())
    dev.fail = True
    with patch.object(modeld.cloudlog, 'exception') as exc:
      clear_turn_desire_over_link('desire', queue)
    self.assertEqual((exc.call_count, link.reads, link.writes), (1, 0, 0))

  def test_size_not_whole_dwords_skipped(self):
    arr = np.ones((1, 3), np.float16)  # 6 bytes: the link moves whole dwords only
    queue, link, _ = link_queue(arr)
    with patch.object(modeld.cloudlog, 'warning') as warn:
      clear_turn_desire_over_link('desire', queue)
    self.assertEqual((warn.call_count, link.reads, link.writes), (1, 0, 0))


class TestDispatch(unittest.TestCase):
  def setUp(self):
    self.before = history()

  def test_link_queue_cleared_through_the_model(self):
    queue, link, _ = link_queue(self.before.copy())
    clear({'desire': queue})
    after = on_device(queue, link)
    self.assertTrue((after[..., TURNS] == 0).all())
    np.testing.assert_array_equal(after[..., OTHERS], self.before[..., OTHERS])

  def test_mapped_queue_keeps_the_upstream_path(self):
    arr = self.before.copy()
    with patch.object(modeld, 'clear_turn_desire_over_link') as over_link:
      clear({'desire_q': mapped_queue(arr)})
    self.assertEqual(over_link.call_count, 0)
    self.assertTrue((arr[..., TURNS] == 0).all())
    np.testing.assert_array_equal(arr[..., OTHERS], self.before[..., OTHERS])

  def test_queue_without_host_keeps_the_upstream_path(self):
    arr = self.before.copy()
    with patch.object(modeld, 'clear_turn_desire_over_link') as over_link:
      clear({'desire_q': mapped_queue(arr, host_has_mv=False)})
    self.assertEqual(over_link.call_count, 0)
    self.assertTrue((arr[..., TURNS] == 0).all())

  def test_other_queues_never_touched(self):
    img, img_link, _ = link_queue(self.before.copy())
    narrow, narrow_link, _ = link_queue(history()[..., :6].copy())
    clear({'img_q': img, 'desire_narrow': narrow})
    self.assertEqual((img_link.reads, img_link.writes, narrow_link.reads, narrow_link.writes), (0, 0, 0, 0))


if __name__ == "__main__":
  unittest.main()
