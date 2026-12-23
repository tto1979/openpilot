#!/usr/bin/env python3
# otisserv - Copyright (c) 2019-, Rick Lan, dragonpilot community, and a number of other of contributors.
# Fleet Manager - [actuallylemoncurd](https://github.com/actuallylemoncurd), [AlexandreSato](https://github.com/alexandreSato), [ntegan1](https://github.com/ntegan1), [royjr](https://github.com/royjr), and [sunnyhaibin] (https://github.com/sunnypilot)
# Almost everything else - ChatGPT
# dirty PR pusher - mike8643
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
import os
import re
import secrets
import sys
import threading

from openpilot.common.basedir import BASEDIR

# TOP: Flask and its dependencies ship in third_party/flask (AGNOS has none): this copy, nothing installed on the device
FLASK_DIR = os.path.join(BASEDIR, "third_party", "flask")
if FLASK_DIR not in sys.path:
  sys.path.insert(0, FLASK_DIR)

from flask import Flask, abort, g, render_template, Response, request
from werkzeug.serving import WSGIRequestHandler
from openpilot.common.realtime import set_core_affinity
import openpilot.system.fleetmanager.helpers as fleet
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.top.system.connection_limit import ConnectionLimit, Turn, Turns, released
from openpilot.top.system.local_host import request_allowed
from openpilot.top.system.opview_api.i18n import Translator, resolve_language
from openpilot.top.system.request_deadline import RequestDeadline

app = Flask(__name__)

# TOP (F-24): what the pages may ask for. Everything from the URL is escaped on the pages (no |safe, no autoescape
# false), and goes into their script as JSON
CAMERAS = ("qcamera", "fcamera", "dcamera", "ecamera")
# TOP (F-25): at most this many ffmpeg for videos at once (thumbnails have their own limit), each waiting for a turn up to
# FFMPEG_WAIT s: every request started one and read a segment into memory, however many came in, onroad too
FFMPEG_JOBS = 2
FFMPEG_WAIT = 30.
# and at most this many waiting: each holds a server thread for up to FFMPEG_WAIT, more are told busy at once
FFMPEG_QUEUE = 4
_ffmpeg_sem = threading.BoundedSemaphore(FFMPEG_JOBS)
_ffmpeg_waiting = 0
_ffmpeg_waiting_lock = threading.Lock()
# TOP (B-58): rlog downloads at once, each holding a server thread and the files for as long as the client takes
RLOG_JOBS = 2
_rlog_turns = Turns(RLOG_JOBS)
# TOP (B-58): s an answer's write may take (a video paused in the browser, a download a client stopped or barely
# reads): it had none, and two paused videos held both ffmpeg turns for good. A video paused longer is cut: the
# browser can't resume it (no Range), the page is loaded again
SOCKET_TIMEOUT = 120.
# TOP (B-58): connections served at once (a thread each): past it, 503 at once. A browser opens up to 6
MAX_CONNECTIONS = 16
# TOP: navigation from the phone, the opview /nav page and its API (top/system/opview_api/nav.py), with opview's pairing
# code (NAV_TOKEN_HEADER or ?token=, as on the opview server), unlike the rest of the fleet manager: anyone on the network
# could read where the car goes (the destination, recent and favorite places), set the destination N-TSC slows down
# for, the Mapbox token, or turn navigation (and opview with it) on
NAV_HTML = os.path.join(BASEDIR, "top", "system", "opview_api", "nav.html")
NAV_MAX_BODY = 64 * 1024
NAV_TOKEN_HEADER = "X-Opview-Token"
_nav = None
_nav_pairing = None  # PairingGuard: wrong codes are counted here too, on this server's own (webrtcd is another process)
_nav_lock = threading.Lock()
# TOP: the pages in the phone's language (?lang=, else the browser's Accept-Language, else the device's), from the UI's
# .po files (selfdrive/ui/translations, update_translations.py collects tr() here and in the templates)
HTML_LANG = {"zh-CHT": "zh-Hant", "zh-CHS": "zh-Hans"}


def tr(text: str) -> str:
  translator = getattr(g, "translator", None)
  return translator(text) if translator is not None else text


def take_ffmpeg_turn() -> bool:
  """a turn to run ffmpeg (give it back with _ffmpeg_sem.release()), False when busy"""
  global _ffmpeg_waiting
  if _ffmpeg_sem.acquire(blocking=False):
    return True
  with _ffmpeg_waiting_lock:
    if _ffmpeg_waiting >= FFMPEG_QUEUE:
      return False
    _ffmpeg_waiting += 1
  try:
    return _ffmpeg_sem.acquire(timeout=FFMPEG_WAIT)
  finally:
    with _ffmpeg_waiting_lock:
      _ffmpeg_waiting -= 1


def busy():
  return render_template("error.html", error=tr("busy with other videos, try again")), 503


@app.before_request
def local_only():
  # TOP (F-27): by the device's address or name only (see top/system/local_host.py)
  if not request_allowed(request.headers.get("Host"), request.headers.get("Origin")):
    abort(403)


@app.before_request
def language():
  g.translator = Translator(resolve_language(request.args.get("lang"), request.headers.get("Accept-Language")))


@app.context_processor
def translations():
  translator = getattr(g, "translator", None)
  lang = translator.lang if translator is not None else "en"
  return {"tr": tr, "html_lang": HTML_LANG.get(lang, lang)}


@app.route("/")
def home_page():
  return render_template("index.html")

@app.errorhandler(500)
def internal_error(exception):
  # TOP (F-24): the traceback goes to the log, not to the page
  cloudlog.error(f"fleet_manager: {request.path} failed", exc_info=getattr(exception, "original_exception", None) or exception)
  return render_template("error.html", error=tr("internal error, see the device's log")), 500

@app.route("/footage/full/<cameratype>/<route>")
def full(cameratype, route):
  if cameratype not in CAMERAS:
    return render_template("error.html", error=tr("unknown camera: {}").format(cameratype)), 404
  chunk_size = 1024 * 512  # 512KiB
  file_name = cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  vidlist = [os.path.join(Paths.log_root(), segment, file_name) for segment in fleet.segments_in_route(route)]
  vidlist = [fn for fn in vidlist if os.path.isfile(fn)]
  if not vidlist:
    return render_template("error.html", error=tr("no {} footage in route: {}").format(cameratype, route))
  if not take_ffmpeg_turn():
    return busy()

  turn = Turn(_ffmpeg_sem)

  def generate_buffered_stream():
    process = fleet.ffmpeg_mp4_concat_wrap_process_builder(vidlist, cameratype, chunk_size)
    try:
      for chunk in iter(lambda: process.stdout.read(chunk_size), b""):
        yield bytes(chunk)
    finally:  # also runs when the client disconnects mid-download
      process.kill()
      process.wait()
      turn.release()  # TOP (B-58): also when werkzeug doesn't close the response (see Turn)
  response = Response(generate_buffered_stream(), status=200, mimetype='video/mp4')
  # its turn ends when the response is closed, read to the end or not (the browser went away)
  response.call_on_close(turn.release)
  return response


@app.route("/footage/<cameratype>/<segment>")
def fcamera(cameratype, segment):
  if cameratype not in CAMERAS or not fleet.is_valid_segment(segment):
    return render_template("error.html", error=tr("invalid segment"))
  file_name = Paths.log_root() + "/" + segment + "/" + cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  if not take_ffmpeg_turn():
    return busy()
  chunk_size = 1024 * 512

  turn = Turn(_ffmpeg_sem)

  # TOP (F-25): streamed as the whole route is (full), not read into memory first: a segment's video, each request
  def generate_stream():
    process = fleet.ffmpeg_mp4_wrap_process_builder(file_name)
    try:
      for chunk in iter(lambda: process.stdout.read(chunk_size), b""):
        yield bytes(chunk)
    finally:  # also when the client goes away mid video
      process.kill()
      process.wait()
      turn.release()  # TOP (B-58): also when werkzeug doesn't close the response (see Turn)
  response = Response(generate_stream(), status=200, mimetype='video/mp4')
  response.call_on_close(turn.release)  # its turn ends with the response, read to the end or not
  return response


@app.route("/footage/<route>")
def route(route):
  if len(route) != 20:
    return render_template("error.html", error=tr("route not found"))

  # "?<segment number>,<camera>"; anything else (none, a missing comma, an unknown camera): the first segment, qcamera
  number, _, camera = request.query_string.decode(errors="replace").partition(",")
  query_segment = int(number) if re.fullmatch(r"[0-9]{1,4}", number) else 0  # isdigit() takes "²" and 5000 digits
  query_type = camera if camera in CAMERAS else "qcamera"

  route_segments = fleet.segments_in_route(route)
  # the links are made on the page (escaped), not here as HTML
  links = [{"name": segment, "number": segment.split("--")[2], "rlog": fleet.rlog_path(segment) is not None}
           for segment in route_segments]
  start = fleet.route_start_time(route_segments)
  return render_template("route.html", route=route, query_type=query_type, links=links, segments=route_segments,
                         query_segment=query_segment, start=start, start_text=route_time_text(start))


def route_time_text(start):
  # the page rewrites the time in the phone's time zone
  return fleet.route_time_utc(start) if start is not None else tr("unknown time")


def attachment(body, filename, mimetype, length=None):
  # set headers by hand: works on any Flask version (no send_file download_name needed)
  headers = {"Content-Disposition": f'attachment; filename="{filename}"'}
  if length is not None:
    headers["Content-Length"] = str(length)
  return Response(body, status=200, mimetype=mimetype, headers=headers)


@app.route("/rlog/<segment>")
def rlog_segment(segment):
  fn = fleet.rlog_path(segment)
  if fn is None:
    return render_template("error.html", error=tr("rlog not found (or still recording): {}").format(segment))
  # flat name the nnlc tools recognize: <dongle>_<route>--<seg>--rlog.zst
  filename = fleet.dongle_prefix() + segment + "--" + os.path.basename(fn)
  if (turn := _rlog_turns.take()) is None:  # TOP (B-58)
    return busy()
  response = attachment(released(fleet.file_stream(fn), turn.release), filename, "application/octet-stream", os.path.getsize(fn))
  response.call_on_close(turn.release)
  return response


@app.route("/rlog/full/<route>")
def rlog_route(route):
  if len(route) != 20:
    return render_template("error.html", error=tr("route not found"))
  files = fleet.rlogs_in_route(route)
  if not files:
    return render_template("error.html", error=tr("no finished rlogs in route: {}").format(route))
  if (turn := _rlog_turns.take()) is None:  # TOP (B-58)
    return busy()
  response = attachment(released(fleet.zip_stream(files), turn.release), fleet.dongle_prefix() + route + "--rlog.zip", "application/zip")
  response.call_on_close(turn.release)
  return response


@app.route("/footage/")
@app.route("/footage")
def footage():
  # thumbnails are made lazily by /thumbnail/<route>, so the list renders right away
  routes = [{"route": route, "start": start, "start_text": route_time_text(start)} for route, start in fleet.routes_by_time()]
  return render_template("footage.html", routes=routes)


@app.route("/thumbnail/<route>")
def thumbnail(route):
  try:
    fn = fleet.route_thumbnail(route)
  except fleet.ThumbnailBusy:  # TOP (B-58): the page asks again
    return Response(status=503, headers={"Retry-After": "2"})
  if fn is None:
    return Response(status=404)
  with open(fn, "rb") as f:
    data = f.read()
  mimetype = "image/gif" if fn.endswith(".gif") else "image/jpeg"
  return Response(data, status=200, mimetype=mimetype, headers={"Cache-Control": "max-age=86400"})

@app.route("/about")
def about():
  return render_template("about.html")


def nav_api():
  """made when first used: the pages above don't need its imports"""
  global _nav
  with _nav_lock:
    if _nav is None:
      from openpilot.top.system.opview_api.nav import NavAPI
      _nav = NavAPI()
    return _nav


def nav_refusal(api):
  """None for a request with opview's pairing code (the page sends the one it was given), else what it's answered: as on the
  opview server, with the same limit for wrong ones. It had none: the code that opens opview's settings could be tried here"""
  global _nav_pairing
  from openpilot.top.system.opview_api.pairing import PairingGuard
  with _nav_lock:
    if _nav_pairing is None:
      _nav_pairing = PairingGuard(api.params)
  token = request.headers.get(NAV_TOKEN_HEADER) or request.args.get("token") or ""
  refusal = _nav_pairing.check(request.remote_addr or "", token)
  return (refusal.body, refusal.status, refusal.headers) if refusal is not None else None


@app.route("/nav")
def nav_page():
  """TOP: the opview /nav page, with a link back here (data-home); it asks for the pairing code first, as on opview"""
  with open(NAV_HTML, encoding="utf-8") as f:
    page = f.read().replace("<body>", '<body data-home="/">', 1)
  return Response(page, mimetype="text/html", headers={"Cache-Control": "no-store"})


@app.route("/api/nav")
def nav_status():
  api = nav_api()
  if (refused := nav_refusal(api)) is not None:
    return refused
  return api.status()


@app.route("/api/nav/<path:action>", methods=["POST"])
def nav_action(action):
  from openpilot.top.system.opview_api.nav import NavError
  api = nav_api()
  if (refused := nav_refusal(api)) is not None:
    return refused
  handler = api.actions().get(action)
  if handler is None:
    return {"error": "not found"}, 404
  if (request.content_length or 0) > NAV_MAX_BODY:
    return {"error": "request body too large"}, 413
  body = request.get_json(silent=True)
  if not isinstance(body, dict):
    return {"error": "body must be a JSON object"}, 400
  try:
    return handler(body)
  except NavError as e:
    return {"error": e.message, "code": e.code}, e.status


@app.route("/error_logs")
def error_logs():
  rows = fleet.list_file(fleet.ERROR_LOGS_PATH)
  if not rows:
    return render_template("error.html", error=tr("no error logs found at: {}").format(fleet.ERROR_LOGS_PATH))
  return render_template("error_logs.html", rows=rows)


@app.route("/error_logs/<file_name>")
def open_error_log(file_name):
  # TOP: one of the logs listed on /error_logs
  if file_name not in fleet.list_file(fleet.ERROR_LOGS_PATH):
    return render_template("error.html", error=tr("error log not found")), 404
  with open(fleet.ERROR_LOGS_PATH + file_name, errors="replace") as f:
    error = f.read()
  return render_template("error_log.html", file_name=file_name, file_content=error)

class FleetRequestHandler(ConnectionLimit, RequestDeadline, WSGIRequestHandler):
  """TOP (F-25): werkzeug's handler, with a deadline for a request (sent bit by bit, or never) to start being answered.
  TOP (B-58): at most MAX_CONNECTIONS at once, and SOCKET_TIMEOUT for an answer's write: without one, a paused video
  (or a download a client stopped reading) held its thread, and its ffmpeg turn, for good"""
  timeout = SOCKET_TIMEOUT
  connection_slots = threading.BoundedSemaphore(MAX_CONNECTIONS)


def main():
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    cloudlog.exception("fleet_manager: failed to set core affinity")
  app.secret_key = secrets.token_hex(32)
  # TOP (F-45): never the debugger (it runs code sent to it), whatever FLASK_DEBUG says: run() reads it when debug is unset
  app.run(host="0.0.0.0", port=8082, debug=False, request_handler=FleetRequestHandler)


if __name__ == '__main__':
  main()
