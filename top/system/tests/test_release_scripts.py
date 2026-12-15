"""TOP: tools/release/build_release.sh and remote_release.sh, the parts that run without a comma device"""
import os
import shutil
import subprocess
import tempfile
import unittest

from openpilot.common.basedir import BASEDIR

RELEASE = os.path.join(BASEDIR, "tools", "release")
# build_release.sh leaves tools/release/ out of release branches: these tests are for the main branches
RELEASE_TOOLS = os.path.isfile(os.path.join(RELEASE, "build_release.sh"))
NO_RELEASE_TOOLS = "tools/release/ isn't in release branches"
GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t",
           "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1"}


def read(path: str) -> str:
  with open(path) as f:
    return f.read()


@unittest.skipUnless(RELEASE_TOOLS, NO_RELEASE_TOOLS)
class TestBuildRelease(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, self.tmp)
    self.source = os.path.join(self.tmp, "source")
    os.makedirs(os.path.join(self.source, "tools", "release"))
    for script in ("build_release.sh", "identity.sh", "root_version.sh"):
      shutil.copy(os.path.join(RELEASE, script), os.path.join(self.source, "tools", "release"))
    self.env = {**os.environ, **GIT_ENV}
    subprocess.run(["git", "init", "-q", self.source], env=self.env, check=True)

  def build(self, build_dir: str) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", os.path.join(self.source, "tools", "release", "build_release.sh")],
                          env={**self.env, "BUILD_DIR": build_dir}, capture_output=True, text=True)

  def test_build_dir_isnt_the_source(self):
    # TOP (B-93): run from /data/openpilot itself, it emptied the source, the script and the installed openpilot
    outside = os.path.join(self.tmp, "build")
    for build_dir in (self.source, os.path.join(self.source, "."), os.path.join(self.source, "build"), self.tmp, "/"):
      proc = self.build(build_dir)
      self.assertEqual(proc.returncode, 1, build_dir)
      self.assertIn("holds the source", proc.stdout, build_dir)
      self.assertTrue(os.path.isfile(os.path.join(self.source, "tools", "release", "build_release.sh")), build_dir)
    # one apart goes on (to the comma device check, off one)
    if not os.path.exists("/AGNOS"):
      proc = self.build(outside)
      self.assertNotIn("holds the source", proc.stdout)
      self.assertIn("must run on a comma device", proc.stdout)

  def test_a_link_to_the_source(self):
    link = os.path.join(self.tmp, "link")
    os.symlink(self.source, link)
    proc = self.build(link)
    self.assertEqual(proc.returncode, 1)
    self.assertIn("holds the source", proc.stdout)


if __name__ == "__main__":
  unittest.main()
