import json
import math
import random
import time
import capnp
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params
from openpilot.common.transformations.coordinates import LocalCoord, ecef2geodetic
from openpilot.common.transformations.orientation import rot_from_euler

from openpilot.system.manager.process_config import managed_processes
from openpilot.common.test import OpenpilotTestCase

EARTH_GM = 3.986005e14  # as top/selfdrive/locationd/models/live_kf.py's gravity


class TestLocationdProc(OpenpilotTestCase):
  """TOP's locationd (liveLocationKalman) fed every input a parked car gives it: GPS (u-blox), camera odometry, a
  calibration, a level accelerometer and a still gyro, all valid"""
  LLD_MSGS = ['gpsLocationExternal', 'cameraOdometry', 'carState', 'extrinsicsCalibration',
              'accelerometer', 'gyroscope']
  BEARING_DEG = 90.0  # what the GPS says while parked: any, not the heading (B-43)

  def setup_method(self):
    self.pm = messaging.PubMaster(self.LLD_MSGS)
    self.llk = messaging.sub_sock('liveLocationKalman', conflate=True, timeout=1000)
    self.llk_msg = None

    self.params = Params()
    self.ublox_available = self.params.get_bool("UbloxAvailable")
    self.params.put_bool("UbloxAvailable", True, block=True)
    managed_processes['locationd_llk'].start()

  def teardown_method(self):
    managed_processes['locationd_llk'].stop()
    self.params.put_bool("UbloxAvailable", self.ublox_available, block=True)

  def get_msg(self, name, t):
    try:
      msg = messaging.new_message(name)
    except capnp.lib.capnp.KjException:
      msg = messaging.new_message(name, 0)

    if name == "gpsLocationExternal":
      msg.gpsLocationExternal.flags = 1
      msg.gpsLocationExternal.hasFix = True
      msg.gpsLocationExternal.verticalAccuracy = 1.0
      msg.gpsLocationExternal.speedAccuracy = 1.0
      msg.gpsLocationExternal.bearingAccuracyDeg = 1.0
      msg.gpsLocationExternal.bearingDeg = self.BEARING_DEG
      msg.gpsLocationExternal.vNED = [0.0, 0.0, 0.0]
      msg.gpsLocationExternal.latitude = float(self.gps_lat)
      msg.gpsLocationExternal.horizontalAccuracy = self.gps_hacc
      msg.gpsLocationExternal.longitude = float(self.lon)
      msg.gpsLocationExternal.unixTimestampMillis = t * 1e6
      msg.gpsLocationExternal.altitude = float(self.alt)
    elif name == 'cameraOdometry':
      # stds above locationd's 1e-5 floor: all zeros were rejected, and the odometry never used
      msg.cameraOdometry.rot = [0.0, 0.0, 0.0]
      msg.cameraOdometry.rotStd = [0.01, 0.01, 0.01]
      msg.cameraOdometry.trans = [0.0, 0.0, 0.0]
      msg.cameraOdometry.transStd = [0.01, 0.01, 0.01]
      msg.cameraOdometry.timestampEof = t  # the pose is of 0.1 s before it (B-42)
    elif name == 'extrinsicsCalibration':
      msg.extrinsicsCalibration.rpyCalib = [0.0, 0.0, 0.0]
      msg.extrinsicsCalibration.calStatus = 'calibrated'
    elif name == 'accelerometer':
      msg.accelerometer.timestamp = t
      msg.accelerometer.init('acceleration').v = self.accel_v
    elif name == 'gyroscope':
      msg.gyroscope.timestamp = t
      msg.gyroscope.init('gyroUncalibrated').v = [0.0, 0.0, 0.0]
    msg.logMonoTime = t
    msg.valid = True
    return msg

  def gravity_sensor(self):
    """the accelerometer level and still at the test's position: the filter's own gravity there, so it agrees with the
    GPS to the millimeter (facing BEARING_DEG; another heading only turns its 0.2 deg off the vertical)"""
    pos = np.array([self.x, self.y, self.z])
    ecef_from_device = LocalCoord.from_ecef(pos).ecef_from_ned_matrix @ rot_from_euler([0, 0, math.radians(self.BEARING_DEG)])
    d = ecef_from_device.T @ (EARTH_GM / np.linalg.norm(pos) ** 3 * pos)
    return [float(-d[2]), float(-d[1]), float(-d[0])]  # locationd takes the sensor's (-v2, -v1, -v0) as the device's (x, y, z)

  def send(self, start, end, names):
    """fake messages of the services named from second `start` to `end`, at their frequencies in services.py; what
    locationd answers to them in self.llk_msg"""
    self.llk_msg = None
    msgs = []
    for sec in range(start, end):
      for name in names:
        for j in range(int(SERVICE_LIST[name].frequency)):
          msgs.append(self.get_msg(name, int((sec + j / SERVICE_LIST[name].frequency) * 1e9)))

    for msg in sorted(msgs, key=lambda x: x.logMonoTime):
      self.pm.send(msg.which(), msg)
      if msg.which() == "cameraOdometry":
        self.pm.wait_for_readers_to_update(msg.which(), 0.1, dt=0.005)
        # read as it goes: locationd's publisher, starting, unregisters the readers there are (msgq), and one
        # registers again only when it reads, from the messages after. Read once at the end it had none
        self.recv_llk()

  def recv_llk(self):
    msg = messaging.recv_one_or_none(self.llk)
    if msg is not None:
      self.llk_msg = msg

  def last_llk(self):
    time.sleep(0.5)  # locationd's answer to the last cameraOdometry
    self.recv_llk()
    assert self.llk_msg is not None
    llk = self.llk_msg.liveLocationKalman
    for m in (llk.positionECEF, llk.positionGeodetic, llk.velocityECEF, llk.orientationNED, llk.calibratedOrientationNED):
      assert len(m.value) == 3 and all(math.isfinite(v) for v in m.value), m
    return llk

  def test_params_gps(self):
    random.seed(123489234)
    self.params.remove('LastGPSPositionLLK')

    self.x = -2710700 + (random.random() * 1e5)
    self.y = -4280600 + (random.random() * 1e5)
    self.z = 3850300 + (random.random() * 1e5)
    self.lat, self.lon, self.alt = ecef2geodetic([self.x, self.y, self.z])
    self.gps_lat, self.gps_hacc = self.lat, 1.0
    self.accel_v = self.gravity_sensor()

    self.send(0, 65, self.LLD_MSGS)
    llk = self.last_llk()
    time.sleep(0.5)  # with last_llk's, a second for the async params write

    lastGPS = json.loads(self.params.get('LastGPSPositionLLK'))
    self.assertAlmostEqual(lastGPS['latitude'], self.lat, delta=0.001)
    self.assertAlmostEqual(lastGPS['longitude'], self.lon, delta=0.001)
    self.assertAlmostEqual(lastGPS['altitude'], self.alt, delta=0.001)

    # what it publishes: a valid fix where the GPS is
    assert llk.gpsOK and llk.status == 'valid' and llk.positionGeodetic.valid, (llk.gpsOK, llk.status)
    self.assertAlmostEqual(llk.positionGeodetic.value[0], self.lat, delta=0.001)
    self.assertAlmostEqual(llk.positionGeodetic.value[1], self.lon, delta=0.001)
    self.assertAlmostEqual(llk.positionGeodetic.value[2], self.alt, delta=1.0)
    # (B-43) parked from the start: the heading isn't known, nor taken from the GPS bearing, and its std says so
    assert not llk.calibratedOrientationNED.valid
    assert len(llk.calibratedOrientationNED.std) == 3 and llk.calibratedOrientationNED.std[2] > 0.5, llk.calibratedOrientationNED.std

    # (B-38) the GPS goes away: after 2 s the fix is stale, gpsOK goes, and the position isn't valid (dead reckoning)
    without_gps = [name for name in self.LLD_MSGS if name != 'gpsLocationExternal']
    self.send(65, 69, without_gps)
    llk = self.last_llk()
    assert not llk.gpsOK and llk.status != 'valid' and not llk.positionGeodetic.valid, (llk.gpsOK, llk.status)

    # (B-41) fixes 1000 m vague don't bring it back
    self.gps_hacc = 1000.0
    self.send(69, 72, self.LLD_MSGS)
    llk = self.last_llk()
    assert not llk.gpsOK and llk.status != 'valid', (llk.gpsOK, llk.status)

    # (B-40, B-39) nor NaN ones, which don't reset the filter (to its initial place in the Atlantic) either
    self.gps_hacc, self.gps_lat = 1.0, math.nan
    self.send(72, 75, self.LLD_MSGS)
    llk = self.last_llk()
    assert not llk.gpsOK and llk.status != 'valid', (llk.gpsOK, llk.status)
    self.assertAlmostEqual(llk.positionGeodetic.value[0], self.lat, delta=0.001)

    # good fixes again: valid again
    self.gps_lat = self.lat
    self.send(75, 78, self.LLD_MSGS)
    llk = self.last_llk()
    assert llk.gpsOK and llk.status == 'valid' and llk.positionGeodetic.valid, (llk.gpsOK, llk.status)
