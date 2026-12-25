"""TOP: the speed camera ahead told by the device (camera_voice.py): what's said and when, the clips there are, and an alert's sound
before the words (soundd)"""
import itertools
import os
import struct
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui import camera_voice
from openpilot.selfdrive.ui.camera_voice import CLIP_RATE, GAP_S, HOLD_S, LIMITS, SOUNDS, TONES, WORDS, CameraAnnouncer, CameraVoice
from openpilot.selfdrive.ui.soundd import SAMPLE_RATE, Soundd
from openpilot.top.mapd import tw_limits
from openpilot.top.mapd.tw_limits import cameras

AudibleAlert = log.SelfdriveState.AudibleAlert
KPH = 1 / 3.6


def camera(**kw):
  return SimpleNamespace(**{"known": True, "ahead": False, "id": 0, "average": False, "limit": 0., "distance": 0., "passedId": 0, "inStretch": False,
                            "stretchLimit": 0., "stretchLeft": 0., "stretchAverage": 0.} | kw)


class Drive:
  """to a camera, as mapd_manager tells of it: [(m to it, what's said)]"""
  def __init__(self):
    self.announcer, self.t, self.said = CameraAnnouncer(), 100., []

  def step(self, speed: float, allowed: float = 0., dt: float = 0.2, **kw):
    self.t += dt
    names, at_once = self.announcer.update(camera(**kw), speed, allowed, self.t)
    if names:
      self.said.append((round(kw.get("distance", 0.)), names, at_once))
    return names

  def to_camera(self, start: float, speed: float, limit: float = 70., allowed: float = 0., end: float = 20., **kw):
    m = start
    while m > end:
      self.step(speed, allowed, ahead=True, id=3, limit=limit * KPH, distance=m, **kw)
      m -= speed * KPH * 0.2
    return [names for _, names, _ in self.said]


class TestAnnouncer(OpenpilotTestCase):
  def test_a_camera(self):
    drive = Drive()
    drive.step(72.)
    assert drive.to_camera(1200., 72.) == [["ahead_1200", "camera", "limit_70"], ["at_500"], ["at_300"], ["at_100"]]
    assert [at_once for *_, at_once in drive.said] == [True, False, False, False]
    assert all(abs(m - told) < 5 for (m, *_), told in zip(drive.said[1:], (500, 300, 100), strict=True))
    assert drive.step(72., passedId=3) == ["passed"] and drive.step(72., passedId=3) == []
    # each distance only if it isn't just after the first
    assert Drive().to_camera(1833., 110., 110.) == [["ahead_1800", "camera", "limit_110"], ["at_1000"], ["at_500"], ["at_300"], ["at_100"]]
    assert Drive().to_camera(1300., 72., 110.)[1] == ["at_500"] and Drive().to_camera(1400., 72., 110.)[1] == ["at_1000"]
    assert Drive().to_camera(640., 72.) == [["ahead_600", "camera", "limit_70"], ["at_300"], ["at_100"]]
    assert Drive().to_camera(200., 30., 50.) == [["ahead_200", "camera", "limit_50"]]
    assert Drive().to_camera(190., 30., 50.) == [["ahead", "camera", "limit_50"]]
    assert Drive().to_camera(5000., 110., 110.)[0][0] == "ahead_2000"

  def test_too_fast(self):
    # to slow down, then a sound now and then until the limit is kept
    said = Drive().to_camera(640., 80.)
    assert said[0] == ["ahead_600", "camera", "limit_70", "slow"]
    assert said.count(["fast"]) == 5 and ["at_300"] in said and ["at_100"] in said  # half a minute of it
    # told of earlier than that: only then
    drive = Drive()
    said = drive.to_camera(1300., 80.)
    assert said[:2] == [["ahead_1300", "camera", "limit_70"], ["slow"]] and said.count(["slow"]) == 1
    assert 655 < drive.said[1][0] <= 667 and all(m < 667 for m, names, _ in drive.said if names == ["fast"])
    assert 4 <= said.count(["fast"]) <= 5
    assert Drive().to_camera(195., 20., 10.)[0] == ["ahead", "camera", "slow"]  # nor nearer than 200 m, however slow
    # the dash's speed around the limit isn't, nor with the offset set for limits
    assert ["fast"] not in Drive().to_camera(640., 73.) and ["fast"] not in Drive().to_camera(640., 80., allowed=10.)
    drive = Drive()
    drive.to_camera(640., 80., end=400.)
    drive.said.clear()
    assert ["fast"] not in drive.to_camera(400., 68.)

  def test_restarted_by_a_camera(self):
    # soundd starts after one was passed: that isn't one passed now
    assert Drive().step(72., passedId=9) == []

  def test_another_camera(self):
    # the next one as the first is passed: both told
    drive = Drive()
    drive.to_camera(300., 72.)
    assert drive.step(72., ahead=True, id=5, limit=60 * KPH, distance=450., passedId=3) == ["passed", "ahead_400", "camera", "limit_60", "slow"]
    # one gone (the exit before it) and another road's
    assert drive.step(50., passedId=3) == [] and drive.step(50., ahead=True, id=7, limit=50 * KPH, distance=250., passedId=3)[0] == "ahead_200"

  def test_a_stretch(self):
    drive = Drive()
    assert drive.to_camera(640., 68., average=True)[0] == ["ahead_600", "average", "limit_70"]
    zone = {"passedId": 3, "inStretch": True, "stretchLimit": 70 * KPH}
    assert drive.step(68., stretchLeft=3000., **zone) == ["passed", "stretch"]
    drive.said.clear()
    start, told = drive.t, []
    for n in range(500):  # 100 s over the limit on average: told after a while, and again
      if drive.step(75., stretchLeft=3000. - 4 * n, stretchAverage=74 * KPH, **zone):
        told.append(drive.t - start)
    assert [names for _, names, _ in drive.said] == [["stretch_fast"]] * 3 and told[0] >= 15. and all(b - a >= 30. for a, b in itertools.pairwise(told))
    drive.said.clear()
    for n in range(300):
      drive.step(75., stretchLeft=1000. - n, stretchAverage=70 * KPH, **zone)
    assert drive.said == []
    drive.step(75., stretchLeft=20., **zone)
    assert drive.step(75., passedId=3) == ["stretch_end"]
    # out of it on the way: nothing to say
    drive.step(68., stretchLeft=2000., **zone)
    assert drive.step(68., passedId=3) == []

  def test_a_camera_in_a_stretch(self):
    # its limit, and no word of the average meanwhile
    drive = Drive()
    drive.step(75.)
    zone = {"inStretch": True, "stretchLimit": 70 * KPH, "stretchLeft": 1500., "stretchAverage": 80 * KPH}
    drive.step(75., **zone)
    drive.t += 100.
    assert drive.to_camera(300., 72., **zone)[1:] == [["ahead_300", "camera", "limit_70"], ["at_100"]]

  def test_a_limit_without_a_clip(self):
    assert Drive().to_camera(150., 30., 35.) == [["ahead", "camera"]]


class TestClips(OpenpilotTestCase):
  def test_as_far_as_warned_of(self):
    assert camera_voice.AHEAD_M[-1] == cameras.ALERT_MAX and camera_voice.AHEAD_M[0] <= cameras.ALERT_MIN

  def test_files(self):
    # what's said is there, and in git, not a Git LFS pointer (.gitattributes): TOP can't push to the LFS server
    files = {f.removesuffix(".wav") for f in os.listdir(SOUNDS) if f.endswith(".wav")}
    assert files == {*WORDS, *TONES}
    for name in files:
      with open(os.path.join(SOUNDS, f"{name}.wav"), "rb") as f:
        header = f.read(44)
      assert header[:4] == b"RIFF" and struct.unpack("<HHI", header[20:28]) == (1, 1, CLIP_RATE), name

  def test_loud_enough(self):
    voice = CameraVoice(SAMPLE_RATE)
    for name, clip in voice.clips.items():
      seconds = len(clip) / SAMPLE_RATE
      assert (0.1 if name in TONES else 0.4) < seconds < 2.6 and 0.3 < abs(clip).max() <= 1., name
      with open(os.path.join(SOUNDS, f"{name}.wav"), "rb") as f:
        raw = np.frombuffer(f.read()[44:], dtype=np.int16) / 2**15
      assert abs(seconds - len(raw) / CLIP_RATE) < 1e-6
      assert abs(np.sqrt(np.mean(clip**2)) / np.sqrt(np.mean(raw**2)) - 1.) < 0.05, name  # as loud at the other rate

  def test_every_limit(self):
    data = (tw_limits.read_data(tw_limits.SHIPPED_PATH) or {})["cameras"]
    limits = {row[2] for row in [*data["list"], *data["more"]]}
    assert limits <= set(LIMITS), limits - set(LIMITS)


class TestVoice(OpenpilotTestCase):
  def setUp(self):
    self.voice = CameraVoice(SAMPLE_RATE)
    for i, name in enumerate(self.voice.clips):  # each its own constant, half a second
      self.voice.clips[name] = np.full(SAMPLE_RATE // 2, (i + 1) / 100., dtype=np.float32)

  def _name(self, frames):
    return None if frames is None else [*self.voice.clips][round(float(abs(frames).max()) * 100) - 1]

  def _played(self, count=4800, held=False):
    return self._name(self.voice.frames(count, held))

  def test_one_after_another(self):
    assert self._played() is None and not self.voice.playing
    assert self.voice.say(["ahead_600", "camera"], True) and self.voice.playing
    assert [self._played() for _ in range(5)] == ["ahead_600"] * 5
    assert not self.voice.frames(4800, False).any()  # GAP_S
    assert not self.voice.say(["at_300"], False)  # not over what's being said
    assert [self._played() for _ in range(5)] == ["camera"] * 5
    assert round(GAP_S * SAMPLE_RATE) == 4800
    self.voice.frames(4800, False)
    assert self._played() is None and not self.voice.playing
    assert self.voice.say(["at_300"], False) and self._played() == "at_300"
    assert self.voice.say(["passed"], True) and self._played() == "passed"
    self.voice.stop()
    assert self._played() is None

  def test_after_an_alert(self):
    # the clip it cut into is said whole after it
    self.voice.say(["ahead_600", "camera"], True)
    for _ in range(8):
      self.voice.frames(4800, False)
    for _ in range(10):
      assert self._played(held=True) is None and self.voice.playing
    assert [self._played() for _ in range(5)] == ["camera"] * 5
    # and not at all when it's long after
    self.voice.say(["ahead_600"], True)
    for _ in range(int(HOLD_S / 0.1) + 1):
      self.voice.frames(4800, True)
    assert not self.voice.playing

  def test_other_languages(self):
    self.voice.words = False
    for names, played in ((["ahead_600", "camera", "limit_70"], "fast"), (["passed", "stretch"], "passed"), (["stretch_fast"], "fast"), (["at_300"], None),
                          (["passed", "ahead_600", "average", "limit_70"], "passed"), (["fast"], "fast")):
      self.voice.stop()
      assert self.voice.say(names, True) == (played is not None) and self._played() == played, names


class TestSoundd(OpenpilotTestCase):
  def _sm(self, speed=20., alive=True, offset=0., **kw):
    services = {"liveMapDataTOP": SimpleNamespace(speedCamera=camera(**kw)), "carState": SimpleNamespace(vEgo=speed - 1., vEgoCluster=speed),
                "longitudinalPlanTOP": SimpleNamespace(speedLimit=SimpleNamespace(resolver=SimpleNamespace(speedLimitOffset=offset)))}

    class SM(dict):
      updated = {"liveMapDataTOP": True}
      alive = {"carState": True, "longitudinalPlanTOP": True}
    sm = SM(services)
    sm.alive = dict.fromkeys(sm.alive, alive)
    return sm

  def test_with_alerts(self):
    params = Params()
    params.put("LanguageSetting", "zh-CHT", block=True)
    params.put_bool("SpeedCameraVoice", bool(params.get_default_value("SpeedCameraVoice")), block=True)  # as manager does
    s = Soundd()
    assert s.camera_voice_on and s.camera_voice.words
    s.current_volume = 0.5
    s.update_camera_voice(self._sm(ahead=True, id=3, limit=70 * KPH, distance=560.), 100.)
    assert s.camera_voice.playing
    data = s.get_sound_data(4096)
    assert data.any() and abs(data).max() <= 0.5
    # an alert's sound first; one that's played once is over before the alert is
    s.update_alert(AudibleAlert.prompt)
    prompt = s.loaded_sounds[AudibleAlert.prompt]
    np.testing.assert_allclose(s.get_sound_data(4096), prompt[:4096] * 0.5)
    while s.alert_sounds():
      s.get_sound_data(4096)
    assert s.current_alert == AudibleAlert.prompt and s.camera_voice.playing
    clip = s.camera_voice.clips["ahead_500"]
    np.testing.assert_allclose(s.get_sound_data(4096), clip[:4096] * 0.5)
    # nothing over one that goes on
    s.update_alert(AudibleAlert.warningImmediateUser)
    for _ in range(100):
      s.get_sound_data(4096)
    assert s.alert_sounds() and not s.camera_voice.playing

  def test_settings(self):
    params = Params()
    params.put_bool("SpeedCameraVoice", False, block=True)
    params.put("LanguageSetting", "en", block=True)
    s = Soundd()
    ahead = {"ahead": True, "id": 3, "limit": 70 * KPH, "distance": 560.}
    s.update_camera_voice(self._sm(**ahead), 100.)
    assert not s.camera_voice_on and not s.camera_voice.playing and not s.camera_voice.words
    # turned on on the way: not told of again
    params.put_bool("SpeedCameraVoice", True, block=True)
    s.update_camera_voice_settings()
    s.update_camera_voice(self._sm(**ahead), 101.)
    assert not s.camera_voice.playing
    s.update_camera_voice(self._sm(**ahead | {"distance": 290.}), 102.)
    assert not s.camera_voice.playing  # no words
    s.update_camera_voice(self._sm(passedId=3), 103.)
    assert s.camera_voice.playing

  def test_speed(self):
    # the dash's, with the offset set for limits; none of a service that stopped
    s = Soundd()
    for speed, kw, said in ((65.5, {}, "slow"), (65.5, {"offset": 3.}, "limit_60"), (65.5, {"alive": False}, "limit_60"), (62., {"offset": -3.}, "limit_60")):
      s.camera_announcer = CameraAnnouncer()
      s.camera_voice_on = True
      with mock.patch.object(s.camera_voice, "say") as say:
        s.update_camera_voice(self._sm(speed=speed * KPH, ahead=True, id=3, limit=60 * KPH, distance=460., **kw), 100.)
      assert say.call_args.args[0][-1] == said, kw
    sm = self._sm(ahead=True, id=5, limit=60 * KPH, distance=560.)
    sm.updated = {"liveMapDataTOP": False}
    with mock.patch.object(s.camera_voice, "say") as say:
      s.update_camera_voice(sm, 101.)
    assert not say.called
