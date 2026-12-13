"""TOP: ALKA (dp_atl) only on cars where panda can gate it, and only while it may steer"""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from opendbc.car.structs import car
from openpilot.top.selfdrive.controls.lib.alka import ALKA_GEARS, alka_can_steer, alka_supported

SafetyModel = car.CarParams.SafetyModel
GearShifter = car.CarState.GearShifter
SteerControlType = car.CarParams.SteerControlType
Calibration = log.ExtrinsicsCalibration.Status


def CP(*models, steer=SteerControlType.torque):
  return SimpleNamespace(steerControlType=steer, safetyConfigs=[SimpleNamespace(safetyModel=m) for m in models])


class FakeSM:
  def __init__(self, model_ok=True, car_state_ok=True, cal=Calibration.calibrated, lockout=False, always_on_lockout=False,
               dm_alive=True, cal_alive=True):
    self.ok = {'modelV2': model_ok, 'carState': car_state_ok}
    self.alive = {'driverMonitoringState': dm_alive, 'extrinsicsCalibration': cal_alive}
    self.msgs = {
      'extrinsicsCalibration': SimpleNamespace(calStatus=cal),
      'driverMonitoringState': SimpleNamespace(lockout=lockout, alwaysOnLockout=always_on_lockout),
    }

  def all_checks(self, services):
    assert set(services) <= set(self.ok), services
    return all(self.ok[s] for s in services)

  def __getitem__(self, name):
    return self.msgs[name]


def CS(**kw):
  values = {"cruiseState": SimpleNamespace(available=True), "gearShifter": GearShifter.drive, "doorOpen": False,
            "seatbeltUnlatched": False}
  return SimpleNamespace(**(values | kw))


class TestALKASupported(OpenpilotTestCase):
  def test_supported(self):
    for models in ((SafetyModel.toyota,), (SafetyModel.hondaNidec,), (SafetyModel.hondaBosch,), (SafetyModel.volkswagen,),
                   (SafetyModel.volkswagenPq,), (SafetyModel.noOutput, SafetyModel.hondaBosch), (SafetyModel.toyota, SafetyModel.silent)):
      assert alka_supported(CP(*models)), models

  def test_not_supported(self):
    # no ACC main switch in their safety: panda would block ALKA's steering
    for models in ((SafetyModel.hyundai,), (SafetyModel.gm,), (SafetyModel.tesla,), (SafetyModel.volkswagenMlb,),
                   (SafetyModel.subaru,), (SafetyModel.noOutput, SafetyModel.hyundaiCanfd), (SafetyModel.toyota, SafetyModel.hyundai),
                   (), (SafetyModel.noOutput,), (SafetyModel.elm327, SafetyModel.silent)):
      assert not alka_supported(CP(*models)), models

  def test_torque_steering_only(self):
    # Toyota LTA (angle) and VW MEB (curvature) steer through checks that don't take ALKA
    for steer in (SteerControlType.angle, SteerControlType.curvature):
      assert not alka_supported(CP(SafetyModel.toyota, steer=steer))
      assert not alka_supported(CP(SafetyModel.volkswagen, steer=steer))


class TestALKACanSteer(OpenpilotTestCase):
  def test_steers(self):
    for gear in ALKA_GEARS:
      assert alka_can_steer(CS(gearShifter=gear), FakeSM()), gear

  def test_each_condition(self):
    off = {
      "main switch off": (CS(cruiseState=SimpleNamespace(available=False)), FakeSM()),
      "door open": (CS(doorOpen=True), FakeSM()),
      "seatbelt": (CS(seatbeltUnlatched=True), FakeSM()),
      "model dead or invalid": (CS(), FakeSM(model_ok=False)),
      # F-05: carState late, or invalid (canValid false): its gear, doors and main switch are as they last were
      "carState late or invalid": (CS(), FakeSM(car_state_ok=False)),
      # driver monitoring stopped: its last message (no lockout) stayed as it was
      "driver monitoring not sending": (CS(), FakeSM(dm_alive=False)),
      "calibration not sending": (CS(), FakeSM(cal_alive=False)),
      "uncalibrated": (CS(), FakeSM(cal=Calibration.uncalibrated)),
      "recalibrating": (CS(), FakeSM(cal=Calibration.recalibrating)),
      "DM lockout": (CS(), FakeSM(lockout=True)),
      "DM always on lockout": (CS(), FakeSM(always_on_lockout=True)),
    }
    for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral, GearShifter.unknown):
      off[f"gear {gear}"] = (CS(gearShifter=gear), FakeSM())
    for name, (cs, sm) in off.items():
      assert not alka_can_steer(cs, sm), name
