import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer
    self.accel_last = None

  def create_steering_control(self, angle, enabled):
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": 0,
      "DAS_steeringControlType": 1 if enabled else 0,  # ANGLE_CONTROL
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active):
    bias = float(np.interp(accel, CarControllerParams.SET_SPEED_BIAS_BP, CarControllerParams.SET_SPEED_BIAS_V))
    speed_delta = CarControllerParams.SET_SPEED_HORIZON * accel + bias
    set_speed = min(max(v_ego + speed_delta, 0) * CV.MS_TO_KPH, 400)

    # Jerk follows the change in requested accel. The floor is the zero-accel value
    # and opens to the jerk limits as accel reaches ACCEL_MIN or ACCEL_MAX.
    if self.accel_last is None:
      jerk = 0.0
    else:
      jerk = (accel - self.accel_last) / (DT_CTRL * CarControllerParams.LONG_CONTROL_STEP)
    self.accel_last = accel
    accel_limit = CarControllerParams.ACCEL_MAX if accel >= 0 else CarControllerParams.ACCEL_MIN
    # 0 at zero accel, 1 at ACCEL_MIN or ACCEL_MAX.
    accel_weight = float(np.clip(accel / accel_limit, 0.0, 1.0))
    jerk_floor_max = float(np.interp(accel_weight, [0.0, 1.0], [CarControllerParams.JERK_FLOOR_MAX, CarControllerParams.JERK_LIMIT_MAX]))
    jerk_floor_min = float(np.interp(accel_weight, [0.0, 1.0], [CarControllerParams.JERK_FLOOR_MIN, CarControllerParams.JERK_LIMIT_MIN]))
    jerk_max = min(max(jerk, jerk_floor_max), CarControllerParams.JERK_LIMIT_MAX)
    jerk_min = max(min(jerk, jerk_floor_min), CarControllerParams.JERK_LIMIT_MIN)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": jerk_min,
      "DAS_jerkMax": jerk_max,
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF
