"""HL-FIX(deleter-gone) gate test: the stock deleter survives a segment directory removed under it (the log archive's delete-after-upload).

A gate module (setUp only, no tearDown / addCleanup: the shim in release_gate.sh calls none): every test runs on a private temp
directory, and setUp REFUSES to go on unless Paths.log_root() really is inside it, because the deleter code under test deletes
whatever log_root() names (on the comma that is /data/media/0/realdata). The free-space reads are patched to 'full'.

The preserve attribute is read through a fake (_xattrs), never from the temp directory: the comma's /tmp is a tmpfs without user.*
attributes (the real read raises ENOTSUP there, which failed all four tests of the r106 gate on the device), while the real log root
on ext4 answers 'not set'. The fake gives that answer, or the attribute where a test sets it, and a real FileNotFoundError for a
directory that is gone.
"""
import atexit
import os
import shutil
import tempfile
import unittest
from unittest import mock

import openpilot.system.loggerd.deleter as deleter

SEG = "00000004--0ac3964c96--{}"


class TestDeleterGone(unittest.TestCase):
  def setUp(self):
    self.root = os.path.realpath(tempfile.mkdtemp(prefix="deleter_gone_"))
    atexit.register(shutil.rmtree, self.root, True)   # the gate runs no tearDown / cleanups: remove the temp directory at process exit
    root = self.root
    mock.patch.object(deleter.Paths, "log_root", staticmethod(lambda: root)).start()
    mock.patch.object(deleter, "get_available_bytes", lambda default=0, path_type="internal": 0).start()
    mock.patch.object(deleter, "get_available_percent", lambda default=0, path_type="internal": 0).start()
    # the guard: never run the deleter against anything but our own temp directory
    assert os.path.realpath(deleter.Paths.log_root()) == self.root and self.root.startswith(os.path.realpath(tempfile.gettempdir())), \
      "log_root() is not the private temp directory: refusing to run the deleter"

  def _xattrs(self, preserved=()):
    """A patch of the deleter's attribute read for one with-block: user.preserve is set on the directories in `preserved` and on no
    other. Like the real read it fails with FileNotFoundError on a directory that is gone (a real os.stat decides that)."""
    preserved = frozenset(preserved)

    def getxattr(path: str, attr_name: str) -> bytes | None:
      os.stat(path)
      return deleter.PRESERVE_ATTR_VALUE if attr_name == deleter.PRESERVE_ATTR_NAME and path in preserved else None

    return mock.patch.object(deleter, "getxattr", getxattr)

  def _seg(self, n: int) -> str:
    d = os.path.join(self.root, SEG.format(n))
    os.makedirs(d)
    with open(os.path.join(d, "rlog.zst"), "wb") as f:
      f.write(b"x" * 64)
    return d

  def test_oldest_first_is_unchanged(self):
    dirs = [self._seg(n) for n in range(3)]
    with self._xattrs():
      got = [deleter.deleter_step()[1] for _ in range(3)]
    self.assertEqual(got, dirs)
    self.assertEqual(os.listdir(self.root), [])

  def test_directory_gone_before_the_preserve_read_is_skipped(self):
    gone, kept = self._seg(0), self._seg(1)
    real = deleter.listdir_by_creation

    def listing_then_vanish(path):
      dirs = real(path)
      shutil.rmtree(gone)
      return dirs

    with self._xattrs(), mock.patch.object(deleter, "listdir_by_creation", listing_then_vanish):
      self.assertEqual(deleter.deleter_step(), (True, kept))
    self.assertFalse(os.path.exists(kept))

  def test_preserved_directory_goes_last_with_a_newer_one_gone(self):
    # the attribute set: the oldest segment is preserved and a newer one vanishes after the listing. The scan for preserved
    # segments goes on past the vanished one: the deleter takes the only directory that is neither, and the preserved one after it
    preserved, gone, free = self._seg(0), self._seg(1), self._seg(2)
    real = deleter.listdir_by_creation

    def listing_then_vanish(path):
      dirs = real(path)
      shutil.rmtree(gone)
      return dirs

    with self._xattrs(preserved=[preserved]):
      with mock.patch.object(deleter, "listdir_by_creation", listing_then_vanish):
        self.assertEqual(deleter.deleter_step(), (True, free))
      self.assertTrue(os.path.exists(preserved))
      self.assertEqual(deleter.deleter_step(), (True, preserved))
    self.assertEqual(os.listdir(self.root), [])

  def test_directory_gone_before_the_lock_check_is_skipped(self):
    gone, kept = self._seg(0), self._seg(1)
    real = deleter.get_preserved_segments

    def preserved_then_vanish(dirs):
      out = real(dirs)
      shutil.rmtree(gone)
      return out

    with self._xattrs(), mock.patch.object(deleter, "get_preserved_segments", preserved_then_vanish):
      self.assertEqual(deleter.deleter_step(), (True, kept))
    self.assertFalse(os.path.exists(kept))

  def test_locked_directory_is_still_skipped(self):
    locked, free = self._seg(0), self._seg(1)
    open(os.path.join(locked, "rlog.lock"), "w").close()
    with self._xattrs():
      self.assertEqual(deleter.deleter_step(), (True, free))
    self.assertTrue(os.path.exists(locked))


if __name__ == "__main__":
  unittest.main()
