"""
TOP: webrtcd helpers for the opview app's live view (system/webrtc/webrtcd.py calls these).
"""
import os
import struct

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

MSGQ_NUM_READERS = 15  # NUM_READERS in msgq_repo/msgq/msgq.h

_shared_submasters: dict[tuple[str, ...], tuple[list[str], messaging.SubMaster]] = {}


def opview_enabled(params: Params) -> bool:
  return params.get_bool("dp_dev_opview")


def msgq_reader_slot_free(service: str) -> bool:
  """Whether one more subscriber fits in a msgq queue. msgq has 15 reader slots per queue: a 16th subscriber
  evicts all of them, they reconnect and evict each other again, so the processes keep losing messages
  (commIssue). Counts the live subscribers of other processes from the queue header (thread id in the low 32
  bits of each reader uid). Unknown (ZMQ, queue not created yet) counts as free."""
  if "ZMQ" in os.environ:
    return True
  prefix = os.environ.get("OPENPILOT_PREFIX")
  path = "/dev/shm/msgq_" + (f"{prefix}/" if prefix else "") + service
  n_fields = 3 + 3 * MSGQ_NUM_READERS  # num_readers, write_pointer, write_uid, read_pointers, read_valids, read_uids
  try:
    with open(path, "rb") as f:
      header = struct.unpack(f"<{n_fields}Q", f.read(8 * n_fields))
  except (OSError, struct.error):
    return True
  num_readers = min(header[0], MSGQ_NUM_READERS)
  read_uids = header[3 + 2 * MSGQ_NUM_READERS:]
  live_tids = set()
  for uid in read_uids[:num_readers]:
    tid = uid & 0xFFFFFFFF
    # closed sockets keep their slot until the next eviction: skip our own (old sessions) and dead threads
    if uid and not os.path.exists(f"/proc/self/task/{tid}") and os.path.exists(f"/proc/{tid}"):
      live_tids.add(tid)
  return len(live_tids) < MSGQ_NUM_READERS


def shared_submaster(services: list[str]) -> tuple[list[str], messaging.SubMaster]:
  """One SubMaster per service set for the whole webrtcd process, created on first use. Services without a free
  msgq reader slot are left out: subscribing anyway would make openpilot's own processes lose messages."""
  key = tuple(sorted(set(services)))
  if key not in _shared_submasters:
    available = [s for s in key if msgq_reader_slot_free(s)]
    for s in set(key) - set(available):
      cloudlog.warning(f"webrtcd: no free msgq reader slot, not streaming {s}")
    _shared_submasters[key] = (available, messaging.SubMaster(available))
  return _shared_submasters[key]
