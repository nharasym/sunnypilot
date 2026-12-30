"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# Parameters that should never be remotely modified
BLOCKED_PARAMS = {
  "AdbEnabled",
  "AthenadUploadQueue",  # athenad uploads any path listed here
  "BluetoothAllowed",
  "BluetoothEnabled",
  "CompletedSunnylinkConsentVersion",
  "CompletedTrainingVersion",
  "CompletedTrainingVersionSP",
  "DoReboot",  # manager exits at once, even onroad
  "DoShutdown",
  "DoUninstall",
  "GithubUsername",  # Could grant SSH access
  "GithubSshKeys",   # Direct SSH key injection
  "HasAcceptedTerms",
  "HasAcceptedTermsSP",
  "OnroadCycleRequested",      # Prevent remote cycle trigger
  "ParamsVersion",         # Device-managed version counter
  # HL-FEAT(log-archive): the archive's destination, device key, counters, status and one-shot request are device-only (no remote
  # redirect, no faked status or request); the switches LogArchiveEnabled / IncludeQcamera / DeleteAfterUpload stay writable from the web
  "LogArchiveDestination",
  "LogArchivePublicKey",
  "LogArchiveStats",
  "LogArchiveState",
  "LogArchiveRequest",
  # HL-FEAT(home-tunnel): the manager's status and its clock flag are device-only; the HomeTunnel switch stays writable
  "HomeTunnelState",
  "HomeTunnelClockGuess",
  "RearCameraStatus",          # HL-FEAT(rear-camera): what the recorder says of itself
  "PandaFwVersion",            # HL-FEAT(torque-cap): read from the panda, decides whether a raised limit may be used
  "WeatherCautionForceLevel",  # a developer value, set on the device only
}


def is_local_param(key: str) -> bool:
  return key.startswith("SunnylinkLocal")
