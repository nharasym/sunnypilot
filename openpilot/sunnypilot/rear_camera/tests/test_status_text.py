from openpilot.sunnypilot.rear_camera import status_text as S
from openpilot.sunnypilot.rear_camera.tests.fake_dash_cam import in_a_folder


def run(states, on=True, started=True, t0=1000.0):
  """[(seconds, state or None = no news)] -> what is drawn, second by second"""
  tr, t, out, last = S.FaultTracker(), t0, [], None
  for seconds, state in states:
    for _ in range(seconds):
      last = {"state": state, "t": t} if state is not None else last
      out.append(tr.update(on, started, last, t))
      t += 1.0
  return out


def test_each_fault_has_its_line_once_it_lasts():
  for state, line in ((S.JOINING, "no Wi-Fi"), (S.NOT_SAVED, "not set up"), (S.NO_ANSWER, "no video"), (S.NOT_REAR, "wrong view"), (S.NOT_SAVING, "can't save")):
    got = run([(70, S.RECORDING), (20, state), (3, S.RECORDING)])
    assert not any(got[:78]) and set(got[78:90]) == {line} and not any(got[90:]), state


def test_nothing_is_shown_without_a_reason():
  assert not any(run([(200, S.RECORDING)])) and not any(run([(200, S.PARKED)]))
  assert not any(run([(59, S.JOINING), (30, S.RECORDING)]))                                    # still coming up
  assert not any(run([(100, S.RECORDING), (7, S.NO_ANSWER), (50, S.RECORDING), (7, S.NO_ANSWER), (9, S.RECORDING)]))   # hiccups
  assert not any(run([(200, S.NO_ANSWER)], on=False)) and not any(run([(200, S.NO_ANSWER)], started=False))


def test_a_program_that_died_or_never_ran_is_told():
  got = run([(100, S.RECORDING), (60, None)])
  assert not any(got[:140]) and got[-1] == "stopped"
  tr = S.FaultTracker()
  assert [tr.update(True, True, None, float(t)) for t in range(0, 80)][-1] == "stopped"
  for junk in (3, {"t": "x"}, {"state": S.RECORDING}, {"state": S.RECORDING, "t": 9e9}):
    assert S.fault_line(junk, 100.0) == "stopped"


@in_a_folder
def test_the_file(tmp_path):
  p = str(tmp_path / "s.json")
  assert S.read(p) is None
  S.write(S.RECORDING, 5.0, p)
  assert S.read(p) == {"state": S.RECORDING, "t": 5.0}
  (tmp_path / "s.json").write_text("{")
  assert S.read(p) is None
  S.write(S.RECORDING, 5.0, "/no/such/place.json")                                             # never raises


def test_every_state_has_its_words():
  assert set(S.LINES) | {S.PARKED, S.RECORDING} == set(S.STATUS_TEXT) and all(len(x) <= 11 for x in S.LINES.values())
