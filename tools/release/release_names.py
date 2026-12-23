#!/usr/bin/env python3
"""TOP (B-90, B-94): the names the release scripts take, in one place.

  tools/release/release_names.py [--installer] NAME...

exits 1, saying why, when a NAME can't be a release branch (build_release.sh, remote_release.sh, mirror_release.sh:
a prebuilt force-pushed to it), or with --installer an installer on gh-pages (publish_installers.sh,
make_installer.py: one more kind of branch, a development one, can have an installer).
"""
import re
import sys

# a git branch name, and a file name on gh-pages: no '/', no leading '.' or '-'
BRANCH_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*")
# installer.cc leaves the branch "release3" and 64 spaces after its '?' (make_installer.py fills them)
MAX_BYTES = len("release3") + 64
# installer.cc's branchMigration() swaps these for comma's own branches on a comma three, 3X or four
MIGRATED_BRANCHES = ("release3", "release3-staging", "release-tici", "nightly", "nightly-dev", "master")
# names that are something else on the repos, or on gh-pages next to the installers
RESERVED = {
  "gh-pages": "the branch the installers are served from",
  ".nojekyll": "gh-pages' file that has GitHub Pages serve the installers as they are",
  "installer_openpilot": "the generic installer's name on gh-pages",
  "models": "the driving model list's branch (top/selfdrive/modeld/driving_models.py)",
  "tw-limits": "the branch of Taiwan's provincial highways' speed limits (top/mapd/tw_limits/sources.py)",
}
# development branches: a prebuilt is never force-pushed to them
DEVELOPMENT = re.compile(r"main(-.*)?")


def installer_problem(name: str) -> str | None:
  """why there can't be an installer for branch name, or None"""
  if name in RESERVED:
    return RESERVED[name]
  if name in MIGRATED_BRANCHES:
    return "the installer would clone comma's branch instead (branchMigration() in installer.cc)"
  if not BRANCH_RE.fullmatch(name):
    return "letters, digits, '.', '_' and '-' only, starting with a letter or a digit"
  if ".." in name or name.endswith((".", ".lock")):
    return "not a git branch name"
  if len(name.encode()) > MAX_BYTES:
    return f"longer than the {MAX_BYTES} bytes installer.cc leaves for it"
  return None


def release_problem(name: str) -> str | None:
  """why a prebuilt can't be force-pushed to branch name, or None"""
  if DEVELOPMENT.fullmatch(name):
    return "a development branch"
  return installer_problem(name)


def main(argv: list[str]) -> int:
  check = release_problem
  if argv[:1] == ["--installer"]:
    check, argv = installer_problem, argv[1:]
  if not argv:
    print(__doc__, file=sys.stderr)
    return 2
  problems = [(name, check(name)) for name in argv]
  for name, problem in problems:
    if problem:
      print(f"{name!r}: not a release branch name: {problem}", file=sys.stderr)
  return 1 if any(problem for _, problem in problems) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
