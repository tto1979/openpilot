#!/usr/bin/env python3
"""
TOP: two directories change places in one step (launch_chffrplus.sh's install_ahead): with a power cut in between it's one or the other.
After one mv of two there'd be no /data/openpilot, and the device wouldn't start any more. Only what python has: nothing else is set up yet
"""
import ctypes
import os
import sys

AT_FDCWD = -100
RENAME_EXCHANGE = 2


def exchange(a: str, b: str) -> None:
  libc = ctypes.CDLL(None, use_errno=True)
  if libc.renameat2(AT_FDCWD, os.fsencode(a), AT_FDCWD, os.fsencode(b), RENAME_EXCHANGE) != 0:
    error = ctypes.get_errno()
    raise OSError(error, os.strerror(error), a, None, b)


if __name__ == "__main__":
  exchange(*sys.argv[1:3])
