#!/usr/bin/env python3
import sys
import hashlib
import json
import lzma
import os
import struct
import subprocess
import time
from collections.abc import Generator

import requests

SPARSE_CHUNK_FMT = struct.Struct('H2xI4x')

AGNOS_MANIFEST_FILE = "openpilot/system/hardware/comma/agnos.json"

# comma three (tici) support was dropped from the AGNOS bootloader and kernel after 12.8, but the
# 13.x-19.9 userspaces still run fine on top of them (TICI_VALIDATED). On tici, the partitions listed in agnos_tici.json
# (abl + boot from AGNOS 12.8) replace the ones from agnos.json, everything else is shared.
# Same approach as dragonpilot (credit: Rick Lan, dragonpilot-community/dragonpilot).
TICI_MANIFEST_NAME = "agnos_tici.json"
TICI_PARTITIONS = ("abl", "boot")
# bootloaders known not to boot a comma three: AGNOS 19.9's abl (it hangs at the logo), never flash these on tici
INCOMPATIBLE_TICI_ABL = {
  "29fd7ed1c012e599420764840f9f11286d34dbff4adaf102a447f06d8c5e0b35",
}
# Every AGNOS that runs on a comma three, exactly as it's flashed there (agnos_tici.json's abl/boot in place): the AGNOS
# of each comma three branch of this fork. A comma three only gets one of these, every partition matching (xbl, aop,
# devcfg and system as much as abl/boot), so a new AGNOS goes in here only after it has booted one. AGNOS 20 was
# rewritten around the newer kernel (no udev, boot.sh, a new XBL in 20.7): its first flash once boot looped a comma
# three (cause unknown, a factory reset got out of it), a clean install has booted and run main-0.11.3-dev since.
TICI_VALIDATED = {
  # comma's own last comma three AGNOS: release-tici, flash.comma.ai, and this fork's -c3 branches
  "12.8 (release-tici)": {
    "xbl": "effa23294138e2297b85a5b482a885184c437b5ab25d74f2a62d4fce4e68f63b",
    "xbl_config": "63d019efed684601f145ef37628e62c8da73f5053a8e51d7de09e72b8b11f97c",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "21370172e590bd4ea907a558bcd6df20dc7a6c7d38b8e62fdde18f4a512ba9e9",
    "devcfg": "d7d7e52963bbedbbf8a7e66847579ca106a0a729ce2cf60f4b8d8ea4b535d620",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "e0007afa5d1026671c1943d44bb7f7ad26259f673392dd00a03073a2870df087",
  },
  "13.1 (main)": {
    "xbl": "effa23294138e2297b85a5b482a885184c437b5ab25d74f2a62d4fce4e68f63b",
    "xbl_config": "63d019efed684601f145ef37628e62c8da73f5053a8e51d7de09e72b8b11f97c",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "21370172e590bd4ea907a558bcd6df20dc7a6c7d38b8e62fdde18f4a512ba9e9",
    "devcfg": "d7d7e52963bbedbbf8a7e66847579ca106a0a729ce2cf60f4b8d8ea4b535d620",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "2b1bb223bf2100376ad5d543bfa4a483f33327b3478ec20ab36048388472c4bc",
  },
  "16 (main-0.10.3)": {
    "xbl": "dd45c0febdf0e022dab82ed0219370a86e8e6c0dfabfe29f3dab7eb1174d6bc6",
    "xbl_config": "1074ae051df159ba6dba988d8f6ba2cfc304ed1466cce0db531df6f7b1e44aa9",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "4d925c9248672e4a69a236991983375008c44997a854ee7846d1b5fd7c787788",
    "devcfg": "2f374581243910db92f62bb13bd66ec8e3d56d434997ba007ded06d2d6cc8585",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "0cf8cb01e40d05d6d325afe68b934a6c0dda3a56703b2ef3e3de637d754ae5dd",
  },
  "17.2 (main-0.11.0)": {
    "xbl": "dd45c0febdf0e022dab82ed0219370a86e8e6c0dfabfe29f3dab7eb1174d6bc6",
    "xbl_config": "1074ae051df159ba6dba988d8f6ba2cfc304ed1466cce0db531df6f7b1e44aa9",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "4d925c9248672e4a69a236991983375008c44997a854ee7846d1b5fd7c787788",
    "devcfg": "2f374581243910db92f62bb13bd66ec8e3d56d434997ba007ded06d2d6cc8585",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "dcdea6bd675d0276a63c25151727829620794baf42ada2e5e19a3f77b3f583a5",
  },
  "18.4 (main-0.11.1)": {
    "xbl": "e8acf2a9cc7f0ce84cb803bfea9477f765c0d7b4daf26048e59651b9e6a7bfbb",
    "xbl_config": "758552ecf92b5569677197783bf0ccb73d7f961685308e45d3276ac9dd974f85",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "78b2287ca219a0811b3004c523fa0f4749e4d1fd92be3aba61699305b7943ad1",
    "devcfg": "f71df3a86958c093ba3969254c4db025187eef9385427f1ade946742939b43cc",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "ef0d879302cb29e72110e9c8d3f947c830fd7d37c8192744fc9dbea1af78501f",
  },
  "19.9 (main-0.11.2)": {
    "xbl": "e8acf2a9cc7f0ce84cb803bfea9477f765c0d7b4daf26048e59651b9e6a7bfbb",
    "xbl_config": "758552ecf92b5569677197783bf0ccb73d7f961685308e45d3276ac9dd974f85",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "78b2287ca219a0811b3004c523fa0f4749e4d1fd92be3aba61699305b7943ad1",
    "devcfg": "f71df3a86958c093ba3969254c4db025187eef9385427f1ade946742939b43cc",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "80d9373348ddff2a5d1f534fab3420383939c96f3eba60baab6b15339fc602c7",
  },
  "20.7 (main-0.11.3-dev)": {
    "xbl": "f289f018c2fd1437f8e530cd6b986850a14078ce110c6c7b2fc18e8e06103729",
    "xbl_config": "758552ecf92b5569677197783bf0ccb73d7f961685308e45d3276ac9dd974f85",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "78b2287ca219a0811b3004c523fa0f4749e4d1fd92be3aba61699305b7943ad1",
    "devcfg": "f71df3a86958c093ba3969254c4db025187eef9385427f1ade946742939b43cc",
    "boot": "0191529aa97d90d1fa04b472d80230b777606459e1e1e9e2323c9519839827b4",
    "system": "9ddbd5e1cb9b1b0faa9edf1135902500e9641ff4b37eead059e476c108de6fd9",
  },
}
# a comma three used to validate a new AGNOS touches this to let it through, once it's ready to recover from a boot loop
TICI_ALLOW_UNVALIDATED = "/data/tici_allow_unvalidated_agnos"
# agnos.py --check exits with this when this device can't take the manifest (launch_chffrplus.sh: tici_agnos_refused)
CHECK_REFUSED = 10


def tici_validated(update: list[dict]) -> str | None:
  """which validated AGNOS this flash is, partition for partition, None if it's none of them"""
  flashed = {p["name"]: p.get("hash_raw") for p in update}
  return next((name for name, parts in TICI_VALIDATED.items() if parts == flashed), None)


def is_tici() -> bool:
  try:
    with open("/sys/firmware/devicetree/base/model") as f:
      return f.read().strip("\x00").strip().split("comma ")[-1] == "tici"
  except OSError:
    return False


def load_manifest(manifest_path: str) -> list[dict]:
  with open(manifest_path) as f:
    update: list[dict] = json.load(f)
  if not is_tici():
    return update
  # a comma three AGNOS as it is (12.8, e.g. switching to a -c3 branch): nothing to replace
  if tici_validated(update) is not None:
    return update

  # agnos.json is reached through symlinks (system/hardware/tici/agnos.json, openpilot/system/hardware/comma/agnos.json),
  # agnos_tici.json sits next to the real file in openpilot/common/hardware/comma
  tici_manifest_path = os.path.join(os.path.dirname(os.path.realpath(manifest_path)), TICI_MANIFEST_NAME)
  with open(tici_manifest_path) as f:
    overrides = {p["name"]: p for p in json.load(f) if p["name"] in TICI_PARTITIONS}

  # never flash a bootloader/kernel that can't boot a comma three
  missing = set(TICI_PARTITIONS) - set(overrides)
  if missing:
    raise Exception(f"{tici_manifest_path} is missing {sorted(missing)}, refusing to flash AGNOS on tici")
  # the stock abl is built for the comma 3X/four: whichever AGNOS this is, the tici manifest must not carry it
  stock_abl = {p.get("hash_raw") for p in update if p["name"] == "abl"}
  update = [overrides.get(p["name"], p) for p in update]
  bad = [p["name"] for p in update if p["name"] == "abl" and p.get("hash_raw") in (INCOMPATIBLE_TICI_ABL | stock_abl)]
  if bad:
    raise Exception(f"{bad} would not boot a comma three, refusing to flash AGNOS on tici")

  # never flash anything that hasn't booted a comma three, partition for partition
  if tici_validated(update) is None and not os.path.exists(TICI_ALLOW_UNVALIDATED):
    how = f"touch {TICI_ALLOW_UNVALIDATED} to flash it anyway"
    raise Exception(f"{manifest_path} hasn't been validated on a comma three, refusing to flash AGNOS on tici ({how})")
  return update


class StreamingDecompressor:
  def __init__(self, url: str) -> None:
    self.buf = b""

    self.req = requests.get(url, stream=True, headers={'Accept-Encoding': 'identity'}, timeout=60)
    self.it = self.req.iter_content(chunk_size=1024 * 1024)
    self.decompressor = lzma.LZMADecompressor(format=lzma.FORMAT_AUTO)
    self.eof = False
    self.sha256 = hashlib.sha256()

  def read(self, length: int) -> bytes:
    while len(self.buf) < length and not self.eof:
      if self.decompressor.needs_input:
        self.req.raise_for_status()

        try:
          compressed = next(self.it)
        except StopIteration:
          self.eof = True
          break
      else:
        compressed = b''

      self.buf += self.decompressor.decompress(compressed, max_length=length)

      if self.decompressor.eof:
        self.eof = True
        break

    result = self.buf[:length]
    self.buf = self.buf[length:]

    self.sha256.update(result)
    return result


def unsparsify(f: StreamingDecompressor) -> Generator[bytes, None, None]:
  # https://source.android.com/devices/bootloader/images#sparse-format
  magic = struct.unpack("I", f.read(4))[0]
  assert(magic == 0xed26ff3a)

  # Version
  major = struct.unpack("H", f.read(2))[0]
  minor = struct.unpack("H", f.read(2))[0]
  assert(major == 1 and minor == 0)

  f.read(2)  # file header size
  f.read(2)  # chunk header size

  block_sz = struct.unpack("I", f.read(4))[0]
  f.read(4)  # total blocks
  num_chunks = struct.unpack("I", f.read(4))[0]
  f.read(4)  # crc checksum

  for _ in range(num_chunks):
    chunk_type, out_blocks = SPARSE_CHUNK_FMT.unpack(f.read(12))

    if chunk_type == 0xcac1:  # Raw
      # TODO: yield in smaller chunks. Yielding only block_sz is too slow. Largest observed data chunk is 252 MB.
      yield f.read(out_blocks * block_sz)
    elif chunk_type == 0xcac2:  # Fill
      filler = f.read(4) * (block_sz // 4)
      for _ in range(out_blocks):
        yield filler
    elif chunk_type == 0xcac3:  # Don't care
      yield b""
    else:
      raise Exception("Unhandled sparse chunk type")


# noop wrapper with same API as unsparsify() for non sparse images
def noop(f: StreamingDecompressor) -> Generator[bytes, None, None]:
  while len(chunk := f.read(1024 * 1024)) > 0:
    yield chunk


def get_target_slot_number() -> int:
  current_slot = subprocess.check_output(["abctl", "--boot_slot"], encoding='utf-8').strip()
  return 1 if current_slot == "_a" else 0


def slot_number_to_suffix(slot_number: int) -> str:
  assert slot_number in (0, 1)
  return '_a' if slot_number == 0 else '_b'


def get_partition_path(target_slot_number: int, partition: dict) -> str:
  path = f"/dev/disk/by-partlabel/{partition['name']}"

  if partition.get('has_ab', True):
    path += slot_number_to_suffix(target_slot_number)

  return path


def get_raw_hash(path: str, partition_size: int) -> str:
  raw_hash = hashlib.sha256()
  pos, chunk_size = 0, 1024 * 1024

  with open(path, 'rb+') as out:
    while pos < partition_size:
      n = min(chunk_size, partition_size - pos)
      raw_hash.update(out.read(n))
      pos += n

  return raw_hash.hexdigest().lower()


def verify_partition(target_slot_number: int, partition: dict[str, str | int], force_full_check: bool = False) -> bool:
  full_check = partition['full_check'] or force_full_check
  path = get_partition_path(target_slot_number, partition)

  if not isinstance(partition['size'], int):
    return False

  partition_size: int = partition['size']

  if not isinstance(partition['hash_raw'], str):
    return False

  partition_hash: str = partition['hash_raw']

  if full_check:
    return get_raw_hash(path, partition_size) == partition_hash.lower()
  else:
    with open(path, 'rb+') as out:
      out.seek(partition_size)
      return out.read(64) == partition_hash.lower().encode()


def clear_partition_hash(target_slot_number: int, partition: dict) -> None:
  path = get_partition_path(target_slot_number, partition)
  with open(path, 'wb+') as out:
    partition_size = partition['size']

    out.seek(partition_size)
    out.write(b"\x00" * 64)
    os.sync()


def extract_compressed_image(target_slot_number: int, partition: dict, cloudlog):
  path = get_partition_path(target_slot_number, partition)
  downloader = StreamingDecompressor(partition['url'])

  with open(path, 'wb+') as out:
    # Flash partition
    last_p = 0
    raw_hash = hashlib.sha256()
    f = unsparsify if partition['sparse'] else noop
    for chunk in f(downloader):
      raw_hash.update(chunk)
      out.write(chunk)
      p = int(out.tell() / partition['size'] * 100)
      if p != last_p:
        last_p = p
        print(f"Installing {partition['name']}: {p}", flush=True)

    if raw_hash.hexdigest().lower() != partition['hash_raw'].lower():
      raise Exception(f"Raw hash mismatch '{raw_hash.hexdigest().lower()}'")

    if downloader.sha256.hexdigest().lower() != partition['hash'].lower():
      raise Exception("Uncompressed hash mismatch")

    if out.tell() != partition['size']:
      raise Exception("Uncompressed size mismatch")

    os.sync()


def flash_partition(target_slot_number: int, partition: dict, cloudlog, standalone=False):
  cloudlog.info(f"Downloading and writing {partition['name']}")

  if verify_partition(target_slot_number, partition):
    cloudlog.info(f"Already flashed {partition['name']}")
    return

  # Clear hash before flashing in case we get interrupted
  full_check = partition['full_check']
  if not full_check:
    clear_partition_hash(target_slot_number, partition)

  path = get_partition_path(target_slot_number, partition)

  extract_compressed_image(target_slot_number, partition, cloudlog)

  # Write hash after successful flash
  if not full_check:
    with open(path, 'wb+') as out:
      out.seek(partition['size'])
      out.write(partition['hash_raw'].lower().encode())


def swap(manifest_path: str, target_slot_number: int, cloudlog) -> None:
  update = load_manifest(manifest_path)
  for partition in update:
    if not partition.get('full_check', False):
      clear_partition_hash(target_slot_number, partition)

  while True:
    out = subprocess.check_output(f"abctl --set_active {target_slot_number}", shell=True, stderr=subprocess.STDOUT, encoding='utf8')
    if ("No such file or directory" not in out) and ("lun as boot lun" in out):
      cloudlog.info(f"Swap successful {out}")
      break
    else:
      cloudlog.error(f"Swap failed {out}")


def flash_agnos_update(manifest_path: str, target_slot_number: int, cloudlog, standalone=False) -> None:
  update = load_manifest(manifest_path)

  cloudlog.info(f"Target slot {target_slot_number}")

  # set target slot as unbootable
  subprocess.run(f"abctl --set_unbootable {target_slot_number}", shell=True)

  for partition in update:
    success = False

    for retries in range(10):
      try:
        flash_partition(target_slot_number, partition, cloudlog, standalone)
        success = True
        break

      except requests.exceptions.RequestException:
        cloudlog.exception("Failed")
        cloudlog.info(f"Failed to download {partition['name']}, retrying ({retries})")
        time.sleep(10)

    if not success:
      cloudlog.info(f"Failed to flash {partition['name']}, aborting")
      raise Exception("Maximum retries exceeded")

  cloudlog.info(f"AGNOS ready on slot {target_slot_number}")


def check(manifest_path: str, logger) -> int:
  """--check: 0 if this device can take manifest_path, CHECK_REFUSED if load_manifest refuses it.
  A crash before this (python exits 1) isn't a refusal: launch_chffrplus.sh only acts on CHECK_REFUSED"""
  try:
    load_manifest(manifest_path)
  except Exception:
    logger.exception("this device can't take %s", manifest_path)
    return CHECK_REFUSED
  return 0


def verify_agnos_update(manifest_path: str, target_slot_number: int) -> bool:
  update = load_manifest(manifest_path)
  return all(verify_partition(target_slot_number, partition) for partition in update)


if __name__ == "__main__":
  import argparse
  import logging

  parser = argparse.ArgumentParser(description="Flash and verify AGNOS update",
                                   formatter_class=argparse.ArgumentDefaultsHelpFormatter)

  parser.add_argument("--verify", action="store_true", help="Verify and perform swap if update ready")
  parser.add_argument("--swap", action="store_true", help="Verify and perform swap, downloads if necessary")
  parser.add_argument("--check", action="store_true", help="Only check that this device can take the manifest")
  parser.add_argument("manifest", help="Manifest json")
  args = parser.parse_args()

  logging.basicConfig(level=logging.INFO)
  logger = logging.getLogger("agnos")

  if args.check:
    sys.exit(check(args.manifest, logger))

  target_slot_number = get_target_slot_number()
  if args.verify:
    if verify_agnos_update(args.manifest, target_slot_number):
      swap(args.manifest, target_slot_number, logger)
      sys.exit(0)
    sys.exit(1)
  elif args.swap:
    while not verify_agnos_update(args.manifest, target_slot_number):
      logger.error("Verification failed. Flashing AGNOS")
      flash_agnos_update(args.manifest, target_slot_number, logger, standalone=True)

    logger.warning(f"Verification succeeded. Swapping to slot {target_slot_number}")
    swap(args.manifest, target_slot_number, logger)
  else:
    flash_agnos_update(args.manifest, target_slot_number, logger, standalone=True)
