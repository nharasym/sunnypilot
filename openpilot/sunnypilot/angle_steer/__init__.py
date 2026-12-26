"""
HL-FEAT(angle-steer): the openpilot side of the Angle Steering switch (ToyotaAngleSteering) and its sub-setting Torque-Like
Feel (ToyotaAngleSteeringTorqueFeel). rules.py and setting.py are pure; page_mici.py is the raylib rows on the comma 4
screen. The steering rules themselves are in opendbc (opendbc/sunnypilot/car/toyota/angle_steer.py).
HL-FEAT(angle-limit): its force limit (ToyotaAngleSteeringForce): limit_setting.py here, the third row in page_mici.py,
controlsd's side in selfdrive/controls/lib/angle_limit.py, the numbers in opendbc's angle_limit.py.
"""
