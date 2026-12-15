#!/usr/bin/env python3
"""TOP: make a fork installer for each branch from the generic installer_openpilot.

comma's installer at installer.comma.ai no longer recognizes a comma three (tici) on
AGNOS 14 and later: it aborts in get_device_type() before cloning anything. TOP builds
the installer from its own tree, which still knows the comma three, and serves it from
its own URL.

installer.cc keeps the repo URL and the branch as string literals padded with '?' and
spaces ("Leave some extra space for the fork installer"). This fills them in the same
way installer.comma.ai does, so the binary is built once with `scons --installers` and
each branch only needs a copy with its own name.

  tools/release/make_installer.py installer_openpilot out/ TOP01130 --repo https://github.com/ct921/openpilot.git

publish_installers.sh runs it for every release remote_release.sh pushes, with the repo it's pushed to.
"""
import argparse
import hashlib
from pathlib import Path
import re
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import release_names  # TOP (B-90, B-94): the names every release script takes

PADDING = 64  # spaces after the '?' in installer.cc
GENERIC_REPO = "https://github.com/commaai/openpilot.git"
GENERIC_BRANCH = "release3"  # the branch SConscript builds installer_openpilot with
ELF_MAGIC = b"\x7fELF"
EM_AARCH64 = 183
MIGRATED_BRANCHES = release_names.MIGRATED_BRANCHES
# TOP (B-95): the repos an installer clones from. installer.cc runs `git clone <repo> -b <branch>` through popen (a
# shell): anything but a GitHub owner and repo name there would be the shell's. And it clones without keys, so a push
# URL (git@github.com:..., ssh://git@github.com/...) becomes its https one. Anything else is refused
_OWNER = r"(?P<owner>[A-Za-z0-9](?:[A-Za-z0-9-]*[A-Za-z0-9])?)"
_NAME = r"(?P<name>[A-Za-z0-9._-]+?)(?:\.git)?"
REPO_FORMS = tuple(re.compile(prefix + _OWNER + "/" + _NAME) for prefix in
                   (r"https://github\.com/", r"git@github\.com:", r"ssh://git@github\.com/"))


def clone_url(repo: str) -> str:
  for form in REPO_FORMS:
    m = form.fullmatch(repo)
    if m and m.group("name") not in (".", ".."):
      return f"https://github.com/{m.group('owner')}/{m.group('name')}.git"
  forms = "https://github.com/OWNER/REPO, git@github.com:OWNER/REPO or ssh://git@github.com/OWNER/REPO"
  raise ValueError(f"{repo!r}: not a GitHub repo ({forms}): the installer clones it over https")


def placeholder(value: str) -> bytes:
  return value.encode() + b"?" + b" " * PADDING


def fill(data: bytes, generic: str, value: str) -> bytes:
  slot = placeholder(generic)
  found = data.count(slot)
  if found != 1:
    raise ValueError(f"expected one {generic!r} placeholder, found {found}: not a generic installer_openpilot?")
  raw = value.encode()
  if not raw or b"?" in raw or any(c <= 0x20 for c in raw):
    raise ValueError(f"{value!r}: empty, or has a '?', a space or a control character")
  if len(raw) + 1 > len(slot):
    raise ValueError(f"{value!r} is longer than the {len(slot) - 1} bytes installer.cc leaves for it")
  return data.replace(slot, (raw + b"?").ljust(len(slot), b" "))


def check_generic(data: bytes) -> None:
  """TOP (B-91): a generic installer is a comma device's program: a 64-bit little-endian aarch64 ELF executable (or
  PIE). Only its placeholders were checked: one built for another machine went out to every branch"""
  if not data.startswith(ELF_MAGIC):
    raise ValueError("not an ELF binary")
  if len(data) < 20 or data[4] != 2 or data[5] != 1:
    raise ValueError("not a 64-bit little-endian ELF: not a comma device's program")
  e_type, e_machine = struct.unpack_from("<HH", data, 16)
  if e_machine != EM_AARCH64:
    raise ValueError(f"an ELF for machine {e_machine}, not a comma device's (aarch64, {EM_AARCH64})")
  if e_type not in (2, 3):  # ET_EXEC, ET_DYN
    raise ValueError("an ELF that isn't an executable")


def make_installer(generic: bytes, repo: str, branch: str) -> bytes:
  if not generic.startswith(ELF_MAGIC):
    raise ValueError("not an ELF binary")
  problem = release_names.installer_problem(branch)
  if problem:
    raise ValueError(f"{branch!r}: {problem}")
  return fill(fill(generic, GENERIC_REPO, clone_url(repo)), GENERIC_BRANCH, branch)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("generic", type=Path, help="installer_openpilot built with `scons --installers`")
  parser.add_argument("out_dir", type=Path, help="one installer per branch is written here, named after the branch")
  parser.add_argument("branches", nargs="+")
  parser.add_argument("--repo", required=True, help="the repo with the branches, e.g. https://github.com/ct921/openpilot.git")
  args = parser.parse_args(argv)

  generic = args.generic.read_bytes()
  try:
    check_generic(generic)
    installers = {branch: make_installer(generic, args.repo, branch) for branch in args.branches}
  except ValueError as e:
    print(f"make_installer: {e}", file=sys.stderr)
    return 1

  args.out_dir.mkdir(parents=True, exist_ok=True)
  for branch, data in installers.items():
    out = args.out_dir / branch
    out.write_bytes(data)
    out.chmod(0o755)
    print(f"{out}: clones {branch} from {clone_url(args.repo)}, {len(data)} bytes sha256={hashlib.sha256(data).hexdigest()[:16]}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
