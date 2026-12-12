"""TOP (F-17): hardwared restarts openpilot onroad (OnroadCycleRequested) only while openpilot isn't steering.

A settings change that needs openpilot restarted asks for an onroad cycle. Done while openpilot steers, engaged or with
ALKA alone (not engaged), it drops the steering mid drive. TOP's settings lock their own toggles then, upstream's only
while engaged; the request now waits here until openpilot stops steering, whoever made it (upstream's toggles, the
developer page, opview, the model manager).
"""

REQUEST = "OnroadCycleRequested"


def openpilot_steering(sm) -> bool:
  """engaged, or ALKA steering alone, by messages still coming (a stopped selfdrived's last one doesn't count)"""
  engaged = sm.alive["selfdriveState"] and sm["selfdriveState"].enabled
  alka = sm.alive["topControlsState"] and sm["topControlsState"].alkaActive
  return bool(engaged or alka)


def take_onroad_cycle_request(params, sm) -> bool:
  """True when there's a request and it's taken (removed) now; one made while openpilot steers is left for later"""
  if not params.get_bool(REQUEST) or openpilot_steering(sm):
    return False
  params.put_bool(REQUEST, False, block=True)
  return True
