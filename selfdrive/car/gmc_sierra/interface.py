#!/usr/bin/env python3
from opendbc.car import get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from selfdrive.car.gmc_sierra.carcontroller import CarController
from selfdrive.car.gmc_sierra.carstate import CarState
from selfdrive.car.gmc_sierra.values import CAR, CarControllerParams, GMSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase

TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "gmc_sierra"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gm)]
    ret.autoResumeSng = False
    ret.enableBsm = 0x142 in fingerprint[0]
    ret.transmissionType = TransmissionType.automatic
    ret.longitudinalTuning.kiBP = [5., 35.]
    ret.alphaLongitudinalAvailable = True
    ret.networkLocation = NetworkLocation.fwdCamera
    ret.radarUnavailable = True
    ret.pcmCruise = True
    ret.safetyConfigs[0].safetyParam |= GMSafetyFlags.HW_CAM.value
    ret.minEnableSpeed = 5 * CV.KPH_TO_MS
    ret.minSteerSpeed = 10 * CV.KPH_TO_MS
    ret.longitudinalTuning.kiV = [2.0, 1.5]
    ret.stoppingDecelRate = 2.0
    ret.vEgoStopping = 0.25
    ret.vEgoStarting = 0.25
    if alpha_long:
      ret.pcmCruise = False
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= GMSafetyFlags.HW_CAM_LONG.value
    ret.lateralTuning.pid.kiBP, ret.lateralTuning.pid.kpBP = [[0.], [0.]]
    ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.2], [0.00]]
    ret.lateralTuning.pid.kf = 0.00004
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4
    ret.longitudinalActuatorDelay = 0.5
    if ret.openpilotLongitudinalControl:
      ret.minEnableSpeed = -1.
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
    return ret
