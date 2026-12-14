"""TOP: ALKA (dp_atl, lateral controls always on): which cars get it, and when controlsd steers with it.

panda lets ALKA steer whenever its bit is set (opendbc safety lateral.h), on the same steering checks as openpilot
engaged; controlsd decides when it steers (alka_can_steer). ALKA is offered only on these torque steering safety modes
(2026-12-12): the panda rule that needed it (ACC main switch, heartbeat, RX checks) was taken back on 2026-12-14, after its
heartbeat blocked ALKA's first torque frames and every one after (route 0000000c--8d60dd2d72, LKAS Fault).
"""
from openpilot.cereal import log
from opendbc.car.structs import car

SafetyModel = car.CarParams.SafetyModel
GearShifter = car.CarState.GearShifter

ALKA_SAFETY_MODELS = (SafetyModel.toyota, SafetyModel.hondaNidec, SafetyModel.hondaBosch, SafetyModel.volkswagen,
                      SafetyModel.volkswagenPq)
NO_STEERING_SAFETY_MODELS = (SafetyModel.noOutput, SafetyModel.silent, SafetyModel.elm327)
# forward gears, not park, neutral, reverse or unknown
ALKA_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.brake, GearShifter.eco, GearShifter.manumatic)


def alka_supported(CP) -> bool:
  models = [cfg.safetyModel for cfg in CP.safetyConfigs if cfg.safetyModel not in NO_STEERING_SAFETY_MODELS]
  return CP.steerControlType == car.CarParams.SteerControlType.torque and len(models) > 0 and \
         all(m in ALKA_SAFETY_MODELS for m in models)


def alka_can_steer(CS, sm) -> bool:
  """ALKA steers with the main switch on, in a forward gear, doors closed and seatbelt on, with a live and valid model on
  a calibrated device, and not while driver monitoring locks openpilot out. Standstill and steering faults are left to
  controlsd's latActive, as for openpilot engaged. TOP (F-05): and with carState coming in on time and valid (CAN OK):
  the gear, doors and main switch above are from it, and a stale one kept them as they last were. And with driver
  monitoring still sending: a stopped dmonitoringd's last message never locks out. Alive, not valid: on a comma three
  lite it sends without driver frames, marked invalid. And calibration still sending (F-05): a stopped calibrationd's
  last "calibrated" stayed."""
  dm = sm['driverMonitoringState']
  return bool(CS.cruiseState.available and CS.gearShifter in ALKA_GEARS and not CS.doorOpen and not CS.seatbeltUnlatched and
              sm.all_checks(['modelV2', 'carState']) and sm.alive['driverMonitoringState'] and
              sm.alive['extrinsicsCalibration'] and
              sm['extrinsicsCalibration'].calStatus == log.ExtrinsicsCalibration.Status.calibrated and
              not dm.lockout and not dm.alwaysOnLockout)
