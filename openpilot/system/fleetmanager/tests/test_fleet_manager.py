"""TOP: the fleet manager runs on the Flask in third_party/flask, nothing installed on the device"""
import importlib
import importlib.metadata
import os
import re
import sys
import tempfile
import unittest
from unittest import mock

from openpilot.common.basedir import BASEDIR
from openpilot.system.fleetmanager import fleet_manager as fm

FLASK_DIR = os.path.join(BASEDIR, "third_party", "flask")
PACKAGES = ("flask", "werkzeug", "jinja2", "markupsafe", "itsdangerous", "click", "blinker")


class TestFleetManager(unittest.TestCase):
  def setUp(self):
    self.client = fm.app.test_client()

  def test_bundled_flask(self):
    assert fm.FLASK_DIR == FLASK_DIR
    for name in PACKAGES:
      path = (sys.modules.get(name) or importlib.import_module(name)).__file__
      assert path is not None and os.path.realpath(path).startswith(os.path.realpath(FLASK_DIR) + os.sep), (name, path)

  def test_readme_lists_each_package_with_its_license_and_metadata(self):
    readme = open(os.path.join(FLASK_DIR, "README.md")).read()
    listed = dict(re.findall(r"^\| (\w+) \| ([\d.]+) \|", readme, re.MULTILINE))
    assert sorted(listed) == sorted(PACKAGES)
    for name, version in listed.items():
      assert os.path.isfile(os.path.join(FLASK_DIR, name, "__init__.py")), name
      assert os.path.isfile(os.path.join(FLASK_DIR, "LICENSES", f"{name}.txt")), name
      # werkzeug reads its version for every response's Server header: without the metadata, no page is served
      dist = importlib.metadata.distribution(name)
      assert dist.version == version, (name, dist.version)
      assert os.path.realpath(str(dist.locate_file(""))) == os.path.realpath(FLASK_DIR), name

  def test_server_starts(self):
    # what app.run() makes on the device; it reads werkzeug's version when it starts
    serving = importlib.import_module("werkzeug.serving")  # from third_party/flask, which ty doesn't see
    server = serving.make_server("127.0.0.1", 0, fm.app)
    try:
      assert server._server_version == "Werkzeug/3.1.9", server._server_version  # every response's Server header
    finally:
      server.server_close()

  def test_pages(self):
    for page in ("/", "/about"):
      response = self.client.get(page)
      assert response.status_code == 200, page
      assert b"<html" in response.data.lower(), page

  def test_error_logs(self):
    with tempfile.TemporaryDirectory() as d:
      with mock.patch.object(fm.fleet, "ERROR_LOGS_PATH", d + os.sep):
        assert b"no error logs found" in self.client.get("/error_logs").data
        with open(os.path.join(d, "error.log"), "w") as f:
          f.write("Traceback <b>x</b>")
        assert b"error.log" in self.client.get("/error_logs").data
        response = self.client.get("/error_logs/error.log")
        assert response.status_code == 200 and b"Traceback" in response.data


if __name__ == "__main__":
  unittest.main()
