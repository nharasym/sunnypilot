"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

HL-FEAT(log-archive): every text the log archive shows (plan 1.6 status rows, 2.4.8 result texts, 2.6 banner / progress /
completion / failure / pill), made from the LogArchiveState dict that rules.build_state() writes.

Pure and stdlib only (no raylib, no params): page_mici.py and overlay_mici.py call these on the UI thread with the dict
ui_state already parsed. `now` is ALWAYS the wall clock (time.time()), the clock the daemon stamps `ts` with.
"""
import dataclasses
import math

from openpilot.sunnypilot.log_archive.rules import BENIGN_CODES, STALE_UI_S, STATE_VERSION, Code, Phase, Reason

BANNER_S = 5              # the start banner (onroad top band)
LINE_S = 6                # the completion and failure lines (onroad bottom band)
BANNER_SUPPRESS_S = 15    # no start banner in the first 15 s onroad (the startup rail owns the band); the overlay applies it
NOT_RUNNING = "watcher not running (reboot)"

# reason -> (prefix, phrase); the status row is "<prefix>: <phrase>" (plan 1.6, the "Status row text" column)
_REASONS = {
  Reason.SWITCH_OFF: ("off", "archive switch off"),
  Reason.BINARIES_MISSING: ("off", "{detail} missing on device"),
  Reason.NO_KEY: ("off", "no device key"),
  Reason.NO_DESTINATION: ("off", "no destination"),
  Reason.DESTINATION_INVALID: ("off", "destination not valid"),
  Reason.NO_NETWORK: ("off", "no network chosen"),
  Reason.NOT_TRUSTED: ("off", "server not trusted yet"),
  Reason.DEVICE_HOT: ("paused", "device hot"),
  Reason.STARTING: ("waiting", "starting"),
  Reason.IGNITION_NO_CAR_DATA: ("waiting", "ignition on, no car data"),
  Reason.NO_CAR_DATA: ("waiting", "no car data"),
  Reason.DRIVING: ("waiting", "driving"),
  Reason.NOT_IN_PARK: ("waiting", "not in Park"),
  Reason.SETTLING: ("waiting", "parked, settling"),
  Reason.NOT_WIFI: ("waiting", "not on Wi-Fi"),
  Reason.NOT_WIFI_CELL: ("waiting", "not on Wi-Fi (cellular)"),
  Reason.NOT_WIFI_WIRED: ("waiting", "not on Wi-Fi (wired)"),
  Reason.WIFI_NOT_CHOSEN: ("waiting", "not on a chosen Wi-Fi"),
  Reason.NOTHING_PENDING: ("idle", "nothing to archive"),
  # HL-FEAT(log-archive-cell): the answers to a "send over cellular" press
  Reason.TUNNEL_DOWN: ("waiting", "home tunnel not up"),
  Reason.ON_WIFI: ("waiting", "on Wi-Fi: goes by itself"),
  Reason.ROAD: ("waiting", "away: press to send"),   # HL-FEAT(archive-road)
  Reason.VIDEO_WAITS: ("waiting", "HD video waits for home Wi-Fi"),   # HL-FEAT(log-archive-away)
}

# a failed probe or batch (rules.Code) -> the short phrase of the row and the failure line
_CODES = {
  Code.HOST_KEY_UNKNOWN: "server not trusted yet",
  Code.HOST_KEY_CHANGED: "server key changed",
  Code.NO_ED25519: "server offers no ed25519 key",
  Code.AUTH_FAILED: "key not accepted on server",
  Code.UNREACHABLE: "server not answering",
  Code.SERVER_REFUSED_RSYNC: "server refused rsync",
  Code.NOT_WRITABLE: "server folder not writable",
  Code.SOURCE_VANISHED: "segment deleted before archiving",
  Code.ABORTED: "stopped",
  Code.OTHER: "archive error",
}

# stop reasons -> (phrase, resume clause or None)
_STOPS = {
  Reason.CAR_MOVING: ("car moving", "resumes when parked"),
  Reason.CAR_STARTED: ("car started", "resumes when parked"),
  Reason.CAR_OFF: ("car turned off", None),
  Reason.NO_DATA: ("no car data", "resumes when parked"),
  Reason.NETWORK_LOST: ("network lost", "resumes on a chosen Wi-Fi"),
  Reason.DEVICE_HOT: ("device hot", "resumes when cool"),
  Reason.SWITCH_OFF: ("archive switch off", None),
  Reason.CHECK_FAILED: ("check failed", "retries in 10 s"),
  Reason.ROAD: ("away from home", "goes on at home"),   # HL-FEAT(archive-road)
  Reason.TUNNEL_DOWN: ("home tunnel down", "resumes when it is up"),   # HL-FEAT(log-archive-away); a cellular run says "press again" (stopped_text)
}


# --- formats ---

def plural(n: int, word: str) -> str:
  return f"{n} {word}" if n == 1 else f"{n} {word}s"


def fmt_bytes(n) -> str:
  n = max(0, int(n or 0))
  if n >= 100_000_000:
    return f"{n / 1e9:.1f} GB"
  return f"{round(n / 1e6)} MB"


def fmt_age(seconds) -> str:
  s = max(0.0, float(seconds))
  if s < 60:
    return "just now"
  if s < 3600:
    return f"{int(s // 60)} min ago"
  if s < 48 * 3600:
    return f"{int(s // 3600)} h ago"
  return f"{int(s // 86400)} days ago"


def fmt_minutes(minutes: int) -> str:
  """one segment = one minute of driving: 192 -> '3 h 12 min'"""
  m = max(0, int(minutes))
  if m < 60:
    return f"{m} min"
  h, m = divmod(m, 60)
  return f"{h} h {m} min" if m else f"{h} h"


def eta_text(eta_s) -> str:
  s = max(0, int(eta_s or 0))
  if s <= 0:
    return "almost done"
  if s < 60:
    return "under 1 min left"
  minutes = (s + 30) // 60
  if minutes < 60:
    return f"about {minutes} min left"
  h, m = divmod(minutes, 60)
  return f"about {h} h {m} min left" if m else f"about {h} h left"


def short_fingerprint(fp, chars: int = 8) -> str:
  """'SHA256:AbCdEfGh' for the key card; the full value stays on the key page"""
  if not isinstance(fp, str) or not fp:
    return "none"
  head, sep, body = fp.partition(":")
  return f"{head}:{body[:chars]}" if sep else fp[:chars]


def wrap_key_line(line, lines: int = 4) -> list[str]:
  """the public key line in `lines` short pieces (the grey card does not wrap a 100-character token by itself)"""
  if not isinstance(line, str) or not line:
    return []
  width = max(1, math.ceil(len(line) / lines))
  return [line[i:i + width] for i in range(0, len(line), width)]


# --- state access ---

def usable(state) -> bool:
  return isinstance(state, dict) and state.get("phase") in Phase.ALL and isinstance(state.get("seq"), int)


def is_stale(state, now: float) -> bool:
  """no state, or its ts older than STALE_UI_S on the wall clock: the daemon is not running"""
  if not usable(state):
    return True
  ts = state.get("ts")
  if not isinstance(ts, (int, float)):
    return True
  return now - ts > STALE_UI_S


def _int(d, key) -> int:
  try:
    return max(0, int((d or {}).get(key) or 0))
  except (TypeError, ValueError, AttributeError):
    return 0


# --- the texts ---

def reason_text(reason, detail=None) -> str:
  """the phrase alone (no prefix): the test button's value when a request cannot run, e.g. 'not on a chosen Wi-Fi'"""
  if reason in _REASONS:
    return _REASONS[reason][1].format(detail=detail or "rsync or ssh")
  return code_text(reason, detail)


CELL_SENDING = "sending over cellular"
CELL_SENT = "sent over cellular"
CELL_NO_SERVER = "can't reach server"


def cell_failed_text(code, detail=None) -> str:
  """HL-FEAT(log-archive-cell): why a "send over cellular" press came to nothing, on its button: a Code, a stop or a Reason"""
  if code == Code.UNREACHABLE:
    return CELL_NO_SERVER
  return _STOPS[code][0] if code in _STOPS else reason_text(code, detail)


def cell_button_text(state, now: float) -> str:
  """the "send over cellular" button after its press was answered: 'sending 3 of 14' while that run transfers, else the answer"""
  if state.get("phase") == Phase.TRANSFERRING and state.get("cell") is True:
    if is_stale(state, now):
      return NOT_RUNNING
    transfer = state.get("transfer")
    total = _int(transfer, "total")
    if total:
      return f"sending {min(max(1, _int(transfer, 'n')), total)} of {total}"
  return str((state.get("request") or {}).get("text") or "")


def code_text(code, detail=None) -> str:
  """a probe result as the test button shows it (2.4.8 'Status text' column)"""
  if code == Code.OK:
    return "connected: folder writable"
  if code == Code.HOST_KEY_UNKNOWN:
    return "server not trusted yet: compare and trust"
  if code == Code.HOST_KEY_CHANGED:
    return "refusing: server key changed"
  if code == Code.OTHER:
    return f"archive error: {detail}" if detail else "archive error"
  return _CODES.get(code, str(code))


def failure_text(code, detail=None) -> str:
  """the one onroad failure line on entering error, and the row while the error is held"""
  phrase = _CODES.get(code, "archive error")
  if code == Code.OTHER and detail:
    phrase = f"archive error: {detail}"
  return f"archive stopped: {phrase}"


def progress_text(transfer) -> str:
  """'archiving 3 of 14, about 2 min left'"""
  total = _int(transfer, "total")
  n = min(max(1, _int(transfer, "n")), max(total, 1))
  return f"archiving {n} of {total}, {eta_text(_int(transfer, 'eta_s'))}"


def banner_text(state) -> str:
  """'archiving 14 segments, 0.2 GB to 192.0.2.50' (from the transfer block, or from last for a sub-second session)"""
  transfer = state.get("transfer") if isinstance(state, dict) else None
  if isinstance(transfer, dict):
    total, size = _int(transfer, "total"), _int(transfer, "bytes_total")
  else:
    last = state.get("last") if isinstance(state, dict) else None
    total, size = _int(last, "segments"), _int(last, "bytes")
  host = state.get("host") if isinstance(state, dict) else None
  text = f"archiving {plural(total, 'segment')}, {fmt_bytes(size)}"
  text = f"{text} to {host}" if host else text
  return f"{text} over cellular" if isinstance(state, dict) and state.get("cell") is True else text   # HL-FEAT(log-archive-cell)


def done_text(state) -> str:
  """'archived 14 segments, 0.2 GB' (state['last'] holds the session's totals)"""
  last = state.get("last") if isinstance(state, dict) else None
  return f"archived {plural(_int(last, 'segments'), 'segment')}, {fmt_bytes(_int(last, 'bytes'))}"


def stopped_text(reason, transfer=None, cell: bool = False) -> str:
  """'stopped: car moving, 3 of 14 done; resumes when parked'. HL-FEAT(log-archive-cell): a cellular run (cell) never resumes by
  itself, whatever stopped it: 'stopped: car moving, 3 of 14 done; press again for the rest'"""
  phrase, resume = _STOPS.get(reason, (str(reason), None))
  if cell:
    resume = "press again for the rest"
  text = f"stopped: {phrase}"
  if isinstance(transfer, dict) and _int(transfer, "total"):
    text += f", {max(0, _int(transfer, 'n') - 1)} of {_int(transfer, 'total')} done"
  return f"{text}; {resume}" if resume else text


def status_line(state) -> str:
  """the first line of the page's status row for a usable state (no staleness check)"""
  phase, reason, detail = state.get("phase"), state.get("reason"), state.get("detail")
  if phase == Phase.TRANSFERRING:
    return progress_text(state.get("transfer"))
  if phase == Phase.DONE:
    return done_text(state)
  if phase == Phase.STOPPED:
    return stopped_text(reason, state.get("transfer"), state.get("cell") is True)
  if phase == Phase.ERROR:
    return failure_text(reason, detail)
  if phase == Phase.PROBING:
    return "checking the server"
  if reason in _REASONS:
    prefix, phrase = _REASONS[reason]
    return f"{prefix}: {phrase.format(detail=detail or 'rsync or ssh')}"
  if reason == Code.HOST_KEY_CHANGED:
    return "refusing: server key changed"
  if reason in _CODES:
    phrase = f"archive error: {detail}" if reason == Code.OTHER and detail else _CODES[reason]
    return f"waiting: {phrase}"
  return str(phase)


def summary_line(state, now: float) -> str:
  """'last archive 2 h ago, 14 segments, 0.2 GB; pending 3 h 12 min, 1.9 GB' (+ '; 3 deleted before archiving')"""
  last, pending = state.get("last"), state.get("pending")
  ok_ts = last.get("ok_ts") if isinstance(last, dict) else None
  if isinstance(ok_ts, (int, float)):
    head = f"last archive {fmt_age(now - ok_ts)}, {plural(_int(last, 'segments'), 'segment')}, {fmt_bytes(_int(last, 'bytes'))}"
  else:
    head = "no archive yet"
  segs = _int(pending, "segments")
  tail = f"pending {fmt_minutes(segs)}, {fmt_bytes(_int(pending, 'bytes'))}" if segs else "nothing pending"
  text = f"{head}; {tail}"
  deleted = _int(pending, "deleted_before_archive")
  if deleted:
    text += f"; {plural(deleted, 'segment')} deleted before archiving"
  kept = _int(pending, "hd_kept")
  if kept:
    text += f"; HD video kept: {fmt_minutes(kept)}"   # HL-FEAT(hd-keep)
  return text


def page_lines(state, now: float) -> tuple[str, str]:
  """the two lines of the page's status card; (NOT_RUNNING, '') when the daemon is not running (grey the card: is_stale)"""
  if is_stale(state, now):
    return NOT_RUNNING, ""
  return status_line(state), summary_line(state, now)


def row_value(state, now: float) -> str:
  """the short value of the 'log archive' row on the Device page"""
  return page_lines(state, now)[0]


PILL_DONE = "done"        # green: nothing left on the device to archive
PILL_FAILED = "failed"    # red: the last try failed and segments are still waiting
PILL_PENDING = "pending"  # white: transferring, or segments waiting for the next chance


def _last_try_failed(state) -> bool:
  """the error phase, a waiting state whose reason is a failed server check (not an aborted one: that is a stop by rule), or a
  failed batch newer than the last batch that went through (last.error is never cleared: the two stamps decide)"""
  if state["phase"] == Phase.ERROR:
    return True
  reason = state.get("reason")
  if state["phase"] == Phase.WAITING and reason in _CODES and reason not in BENIGN_CODES:
    return True
  last = state.get("last")
  if not isinstance(last, dict) or not last.get("error"):
    return False
  err, ok = last.get("error_ts"), last.get("ok_ts")
  if not isinstance(err, (int, float)):
    return False
  return not isinstance(ok, (int, float)) or err > ok


def pill_view(state, now: float) -> tuple[str | None, str | None]:
  """The offroad home pill, (text, PILL_*): 'archive 3/14' while transferring (white); otherwise the segments still on the device,
  'N to archive', white while they wait and red when the last try failed ('archive failed' in the error phase with none counted);
  green 'archived' when nothing is left. Hidden when the watcher is not running, while it starts (no count yet), when the archive
  is off / not set up (phase off), and for a state without a count to trust (never a green 'archived' by default)."""
  if is_stale(state, now):
    return None, None
  phase = state["phase"]
  if phase == Phase.OFF or state.get("reason") == Reason.STARTING:
    return None, None
  block = state.get("pending")
  if state.get("v") != STATE_VERSION or not isinstance(block, dict) or type(block.get("segments")) is not int:
    return None, None
  if phase == Phase.TRANSFERRING:
    transfer = state.get("transfer")
    total = _int(transfer, "total")
    # n = the batch in flight; after the last batch it is total + 1 until done (stopped_text counts n - 1), so clamp like progress_text
    return f"archive {min(max(1, _int(transfer, 'n')), max(total, 1))}/{total}", PILL_PENDING
  if phase == Phase.DONE:
    return "archived", PILL_DONE
  pending = _int(block, "segments")
  if _last_try_failed(state) and (pending or phase == Phase.ERROR):
    return (f"{pending} to archive" if pending else "archive failed"), PILL_FAILED
  if pending:
    return f"{pending} to archive", PILL_PENDING
  return "archived", PILL_DONE


def pill_text(state, now: float) -> str | None:
  return pill_view(state, now)[0]


# HL-FEAT(home-tunnel): the home pill's type sizes, largest first. A fuller status bar (the tunnel pill beside it) keeps the
# words ("406 to archive", owner's call) and steps the type down until they fit; only then the count alone (pill_short).
PILL_FONTS = (26, 24, 22, 20)


def pill_short(text: str | None) -> str | None:
  """the pill's short form for a crowded status bar: the count alone ('406', '3/14'), 'failed', 'archived'"""
  if not text:
    return text
  if text.endswith(" to archive"):
    return text[:-len(" to archive")]
  if text == "archive failed":
    return "failed"
  if text.startswith("archive "):
    return text[len("archive "):]
  return text


class PillTracker:
  """Keeps the pill red through the watcher's next server check: the probing state it publishes before each retry (every 10 s
  while the server does not answer) carries no memory of the failed check, and would blink the pill white."""

  def __init__(self):
    self._red_seq: int | None = None

  def update(self, state, now: float) -> tuple[str | None, str | None]:
    text, kind = pill_view(state, now)
    if text is None:
      self._red_seq = None
    elif state["phase"] == Phase.PROBING:
      if kind == PILL_PENDING and self._red_seq is not None and state["seq"] == self._red_seq + 1:
        kind = PILL_FAILED
    else:
      self._red_seq = state["seq"] if kind == PILL_FAILED else None
    return text, kind


# --- the onroad strip: phase-entered edge detection (2.4.5, 2.6) ---

@dataclasses.dataclass(frozen=True)
class StripView:
  banner: str | None      # top band text, or None
  line: str | None        # bottom band text, or None
  mode: str | None        # 'progress' | 'done' | 'failure' | None (the bottom line's colour)


EMPTY_VIEW = StripView(None, None, None)


class StripTracker:
  """Keys on the phase ENTERED, with seq only to de-duplicate: entered transferring = banner (BANNER_S); entered done =
  completion line (LINE_S); entered error = one failure line (LINE_S); entered stopped = everything cleared (a stop by rule
  draws nothing); waiting / off / paused / probing draw nothing new. done or error seen without transferring before it (a
  session shorter than the UI's 0.2 s read) still yields the banner and then the completion or failure line. The first state
  seen is a baseline: nothing fires for it. The progress line is drawn while the phase is transferring."""

  def __init__(self):
    self._seq: int | None = None
    self._phase: str | None = None
    self._banner: str | None = None
    self._banner_until = 0.0
    self._line: str | None = None
    self._mode: str | None = None
    self._line_until = 0.0

  def update(self, state, now: float) -> StripView:
    if is_stale(state, now):
      return EMPTY_VIEW
    seq, phase = state["seq"], state["phase"]
    if self._seq is not None and seq != self._seq:
      self._entered(state, phase, now)
    self._seq, self._phase = seq, phase
    banner = self._banner if now < self._banner_until else None
    if phase == Phase.TRANSFERRING:
      return StripView(banner, progress_text(state.get("transfer")), "progress")
    if self._line is not None and now < self._line_until:
      return StripView(banner, self._line, self._mode)
    return StripView(banner, None, None)

  def _entered(self, state, phase, now):
    if phase == Phase.TRANSFERRING:
      self._show_banner(state, now)
      self._line, self._mode, self._line_until = None, None, 0.0
    elif phase in (Phase.DONE, Phase.ERROR):
      if self._phase != Phase.TRANSFERRING:
        self._show_banner(state, now)
      if phase == Phase.DONE:
        self._line, self._mode = done_text(state), "done"
      else:
        self._line, self._mode = failure_text(state.get("reason"), state.get("detail")), "failure"
      self._line_until = now + LINE_S
    elif phase == Phase.STOPPED:
      self._banner, self._banner_until = None, 0.0
      self._line, self._mode, self._line_until = None, None, 0.0

  def _show_banner(self, state, now):
    self._banner, self._banner_until = banner_text(state), now + BANNER_S
