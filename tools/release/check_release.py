#!/usr/bin/env python3
"""TOP (B-90): what remote_release.sh push checks before force-pushing a build, in the repo it runs from.

  tools/release/check_release.py [--remote REMOTE] BRANCH COMMIT

- BRANCH is a release branch name (release_names.py),
- COMMIT is a finished prebuilt: build_release.sh's "Update to T.O.P v..." commit with a prebuilt file at the root, no
  tools/release/ and no file GitHub would refuse (over 100 MB),
- of the version BRANCH is named after, if it is after one: v0.11.3.0 goes to TOP01130, not to TOP01120,
- and REMOTE's BRANCH, if it has one, is a prebuilt too: anything else there (a development branch) isn't overwritten.

Exits 1 saying what's wrong. It used to push whatever the device's branch had, under whatever name it was given.
"""
import argparse
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import release_names

TITLE = "Update to T.O.P v"  # build_release.sh's COMMIT_TITLE
MAX_FILE = 95 * 1024 * 1024  # build_release.sh's limit, under GitHub's 100 MB


def git(*args: str, check: bool = True) -> subprocess.CompletedProcess:
  return subprocess.run(["git", *args], capture_output=True, text=True, check=check)


def is_prebuilt(commit: str) -> bool:
  return git("cat-file", "-e", f"{commit}:prebuilt", check=False).returncode == 0


def commit_problems(commit: str) -> list[str]:
  problems = []
  if not is_prebuilt(commit):
    problems.append("no prebuilt file at its root: not a finished build_release.sh build")
  subject = git("log", "-1", "--format=%s", commit).stdout.strip()
  if not subject.startswith(TITLE):
    problems.append(f"its title is {subject!r}, build_release.sh's start with {TITLE!r}")
  if git("cat-file", "-e", f"{commit}:tools/release", check=False).returncode == 0:
    problems.append("it has tools/release/, which build_release.sh leaves out")
  for line in git("ls-tree", "-r", "-l", commit).stdout.splitlines():
    meta, path = line.split("\t", 1)
    size = meta.split()[3]
    if size != "-" and int(size) > MAX_FILE:
      problems.append(f"{path} is {int(size) / 1024 / 1024:.0f} MB, GitHub refuses files over 100 MB")
  return problems


def version_problem(branch: str, subject: str) -> str | None:
  """why subject's version isn't BRANCH's, or None. As build_release.sh names a branch: "v0.11.0.0 DEV._C3 - 2026.11.26" is
  TOP01100-C3. More after that is the builder's (RELEASE_BRANCH=TOP01100-test), and so is a name that isn't of a version"""
  if not re.match(r"TOP\d", branch):
    return None
  words = subject.removeprefix(TITLE).split() + ["", ""]
  name = "TOP" + re.sub(r"\D", "", words[0]) + ("-" + words[1].rpartition("_")[2] if "_" in words[1] else "")
  if re.fullmatch(re.escape(name) + r"(\D.*)?", branch):
    return None
  return f"its version is v{words[0]}, whose branch is {name}"


def remote_problem(remote: str, branch: str) -> str | None:
  """why REMOTE's branch can't be overwritten, or None (none there, or a prebuilt)"""
  listed = git("ls-remote", "--heads", remote, f"refs/heads/{branch}", check=False)
  if listed.returncode != 0:
    return f"can't list {remote}'s branches: {listed.stderr.strip()}"
  if not listed.stdout.strip():
    return None
  ref = f"refs/top-check/{os.getpid()}/{branch}"
  try:
    fetched = git("fetch", "-q", "--no-tags", remote, f"+refs/heads/{branch}:{ref}", check=False)
    if fetched.returncode != 0:
      return f"can't fetch {remote}'s {branch}: {fetched.stderr.strip()}"
    if not is_prebuilt(ref):
      return f"{remote}'s {branch} isn't a prebuilt release (no prebuilt file): not overwriting it"
    return None
  finally:
    git("update-ref", "-d", ref, check=False)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--remote", help="the repo it goes to: its BRANCH, if any, has to be a prebuilt as well")
  parser.add_argument("branch")
  parser.add_argument("commit")
  args = parser.parse_args(argv)

  problems = []
  name = release_names.release_problem(args.branch)
  if name:
    problems.append(f"{args.branch!r} isn't a release branch name: {name}")
  else:
    problems += commit_problems(args.commit)
    version = None if problems else version_problem(args.branch, git("log", "-1", "--format=%s", args.commit).stdout.strip())
    if version:
      problems.append(version)
    if args.remote and not problems:
      remote = remote_problem(args.remote, args.branch)
      if remote:
        problems.append(remote)
  for problem in problems:
    print(f"check_release: {problem}", file=sys.stderr)
  return 1 if problems else 0


if __name__ == "__main__":
  sys.exit(main())
