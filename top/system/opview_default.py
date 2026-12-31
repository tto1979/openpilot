"""TOP: opview, the phone app topview's side, is on by default (since 2026-12-31, it was off): it looks for updates and shows how they go"""
from openpilot.common.params import Params

ON_ONCE = "OpviewOnOnce"


def opview_on_once(params: Params) -> None:
  """manager stores every default at its first start, so a device that had TOP before has the old one, off, which looks as if the driver had
  turned it off: turned on for once. Off after that is the driver's, and stays"""
  if params.get_bool(ON_ONCE):
    return
  if not params.get_bool("dp_dev_opview"):
    # that one was off by default too in early versions: nobody else on the Wi-Fi gets to see the live view by this
    params.put_bool("OpviewStreamPairing", True, block=True)
    params.put_bool("dp_dev_opview", True, block=True)
  params.put_bool(ON_ONCE, True, block=True)
