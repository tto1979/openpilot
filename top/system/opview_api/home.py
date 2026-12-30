"""TOP: what topview's first page shows (server.py's /api/home): the car, and openpilot kept offroad with the car on"""
from collections.abc import Callable

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.ui.layouts.settings.top_common import NOT_SELECTED
from openpilot.top.system.opview_api.errors import ApiError

OFFROAD_MODE = "dp_device_offroad"  # hardwared keeps openpilot offroad while it's set, cleared on manager start
MESSAGE_TIMEOUT = 300  # ms, of what comes at 100 Hz


def openpilot_steers() -> bool:
  """engaged, or ALKA alone (onroad_cycle.openpilot_steering), asked for once. Nothing sent: selfdrived isn't running"""
  engaged = messaging.recv_one(messaging.sub_sock("selfdriveState", conflate=True, timeout=MESSAGE_TIMEOUT))
  if engaged is not None and engaged.selfdriveState.enabled:
    return True
  alka = messaging.recv_one(messaging.sub_sock("topControlsState", conflate=True, timeout=MESSAGE_TIMEOUT))
  return alka is not None and bool(alka.topControlsState.alkaActive)


def detected_car(params: Params) -> str:
  """the car as it was last found, "" before that"""
  cp_bytes = params.get("CarParamsPersistent")
  if not cp_bytes:
    return ""
  with car.CarParams.from_bytes(cp_bytes) as CP:
    return str(CP.carFingerprint)


class HomeAPI:
  def __init__(self, params: Params):
    self.params = params

  def status(self) -> dict:
    """offroad: openpilot isn't running, the car off or offroad_mode. car_model: the picked one, "" for the found one, car"""
    picked = str(self.params.get("CarModel") or "")
    return {
      "offroad": self.params.get_bool("IsOffroad"),
      "offroad_mode": self.params.get_bool(OFFROAD_MODE),
      "car_model": "" if picked == NOT_SELECTED else picked,
      "car": detected_car(self.params),
    }

  def actions(self) -> dict[str, Callable[[dict], dict]]:
    return {"offroad_mode": self.offroad_mode}

  def offroad_mode(self, body: dict) -> dict:
    """{"enabled"}, as "Go Offroad" on the device: not while openpilot steers, it would let go of the wheel"""
    enabled = body.get("enabled")
    if not isinstance(enabled, bool):
      raise ApiError(400, "enabled", "enabled must be true or false")
    if enabled and not self.params.get_bool("IsOffroad") and openpilot_steers():
      raise ApiError(409, "engaged", "not while openpilot steers")
    self.params.put_bool(OFFROAD_MODE, enabled, block=True)
    return self.status()
