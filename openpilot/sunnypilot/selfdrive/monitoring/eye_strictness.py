"""
HL-FEAT(dm-eye): a less strict eyes-closed check, behind the DmEyeLessStrict switch (off by default).

The driver monitoring model gives each eye a "closed" score from 0 to 1, and the policy counts the eyes as closed when the average
of the two is above DRIVER_MONITOR_SETTINGS._BLINK_THRESHOLD (0.865). On this car the model scores open eyes around 0.85 on some
drives, so the check trips with the eyes open: "Pay Attention" every few seconds, up to "DISENGAGE IMMEDIATELY". Replayed through
the policy itself, 0.90 gave no alert on the drives where 0.865 gave 14 to 24, and it is still below what the model gives closed
eyes.

Only that one number changes, and only with the switch on. The model's own sleep score, the head pose and phone checks, the alert
timing, always-on monitoring and the lockouts are untouched. dmonitoringd reads the switch once at its start, so a change takes
effect at the next start.
"""
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS

PARAM = "DmEyeLessStrict"
BLINK_THRESHOLD_LESS_STRICT = 0.90


def monitor_settings(params) -> DRIVER_MONITOR_SETTINGS:
  """The policy settings for this start: the stock ones, with the eyes-closed threshold raised when the switch is on. Never lowered:
  a stock value already at or above the less strict one stays."""
  settings = DRIVER_MONITOR_SETTINGS()
  if params.get_bool(PARAM):
    settings._BLINK_THRESHOLD = max(settings._BLINK_THRESHOLD, BLINK_THRESHOLD_LESS_STRICT)
  return settings
