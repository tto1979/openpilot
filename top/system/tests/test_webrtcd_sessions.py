"""TOP (B-59): /stream requests that time out or whose client left make no session"""
import asyncio
import json
import socket
import threading
import time
import uuid
from types import SimpleNamespace
from unittest import mock

import requests

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.webrtc import webrtcd
from openpilot.system.webrtc.webrtcd import ServerState, WebrtcdHandler, WebrtcdHTTPServer, client_gone, handle_get_stream

BODY = json.dumps({"sdp": "v=0", "cameras": ["driver"]}).encode()


class FakeSession:
  """StreamSession without WebRTC: an answer after answer_delay, a run task that lasts"""
  answer_delay = 0.
  made: list["FakeSession"] = []

  def __init__(self, body, lan_address=None):
    self.identifier = str(uuid.uuid4())
    self.video_enabled = body.enabled
    self.run_task: asyncio.Task | None = None
    self.stopped = False
    self.stream = mock.Mock()
    FakeSession.made.append(self)

  async def get_answer(self):
    await asyncio.sleep(FakeSession.answer_delay)
    return SimpleNamespace(sdp="v=0", type="answer")

  def start(self):
    self.run_task = asyncio.get_running_loop().create_task(asyncio.sleep(3600))

  async def stop(self):
    self.stopped = True
    if self.run_task is not None:
      self.run_task.cancel()


class TestStreamRequests(OpenpilotTestCase):
  def setup_method(self):
    FakeSession.made = []
    FakeSession.answer_delay = 0.
    patcher = mock.patch.object(webrtcd, "StreamSession", FakeSession)
    patcher.start()
    self.addCleanup(patcher.stop)
    self.loop = asyncio.new_event_loop()
    self.addCleanup(self.loop.close)

  def test_gone_by_the_lock_makes_none(self):
    # B-59: one that waited for the lock after its client left made its session anyway, closing the live one
    state = ServerState()
    status = self.loop.run_until_complete(handle_get_stream(state, BODY, "application/json"))[0]
    assert status == 200 and len(state.streams) == 1
    live = FakeSession.made[0]
    status = self.loop.run_until_complete(handle_get_stream(state, BODY, "application/json", still_wanted=lambda: False))[0]
    assert status == 408
    assert len(FakeSession.made) == 1 and not live.stopped and list(state.streams.values()) == [live]
    self.loop.run_until_complete(live.stop())

  def test_cancel_swallowed_while_closing_the_old_one(self):
    # B-59: StreamSession.stop suppresses CancelledError around its run task: a cancel landing there let the request
    # go on to make its session. Its time is up by then, so it's checked again
    state = ServerState()
    self.loop.run_until_complete(handle_get_stream(state, BODY, "application/json"))
    live = FakeSession.made[0]
    wanted = iter([True, False])
    status = self.loop.run_until_complete(handle_get_stream(state, BODY, "application/json", still_wanted=lambda: next(wanted)))[0]
    assert status == 408 and live.stopped and len(FakeSession.made) == 1 and not state.streams

  def test_cancelled_while_answering(self):
    # B-59: cancelled (timed out) while its answer was being made: the half made session is stopped and dropped
    FakeSession.answer_delay = 10.
    state = ServerState()
    task = self.loop.create_task(handle_get_stream(state, BODY, "application/json"))
    self.loop.run_until_complete(asyncio.sleep(0.05))
    task.cancel()
    try:
      self.loop.run_until_complete(task)
      raise AssertionError("not cancelled")
    except asyncio.CancelledError:
      pass
    assert FakeSession.made[0].stopped and state.streams == {}

  def test_client_gone(self):
    a, b = socket.socketpair()
    try:
      assert not client_gone(a)
      b.sendall(b"x")  # something to read isn't gone
      assert not client_gone(a)
      b.close()
      a.recv(1)
      assert client_gone(a)
    finally:
      a.close()


class TestStreamTimeout(OpenpilotTestCase):
  def setup_method(self):
    FakeSession.made = []
    FakeSession.answer_delay = 10.
    for target, attr, value in ((webrtcd, "StreamSession", FakeSession), (webrtcd, "STREAM_WAIT", 0.3)):
      patcher = mock.patch.object(target, attr, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    self.loop = asyncio.new_event_loop()
    threading.Thread(target=self.loop.run_forever, daemon=True).start()
    self.addCleanup(self.loop.call_soon_threadsafe, self.loop.stop)
    self.server = WebrtcdHTTPServer(("127.0.0.1", 0), WebrtcdHandler)
    self.server.state = ServerState()
    self.server.loop = self.loop
    self.server.params = Params()
    threading.Thread(target=self.server.serve_forever, daemon=True).start()
    self.addCleanup(self.server.server_close)
    self.addCleanup(self.server.shutdown)

  def test_timed_out_stream_cancelled(self):
    # B-59: result() had no timeout: past the request's deadline only the socket was cut, and the coroutine went on
    t0 = time.monotonic()
    resp = requests.post(f"http://127.0.0.1:{self.server.server_address[1]}/stream", data=BODY,
                         headers={"Content-Type": "application/json"}, timeout=10)
    assert resp.status_code == 504 and time.monotonic() - t0 < 5
    time.sleep(0.1)
    assert len(FakeSession.made) == 1 and FakeSession.made[0].stopped and self.server.state.streams == {}

