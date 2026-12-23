"""tw branch only: the government's sites as the device's update asks them, from a GitHub runner: each one's address,
answer, certificate and format, the files kept as artifacts. And the data made of them, for the next steps: the shipped
one's where a site gives none"""
import subprocess
import sys
import time
from pathlib import Path
from urllib.parse import urlsplit

import requests

from openpilot.top.mapd.tw_limits import GROUPS, SHIPPED_PATH, build, read_data, write_data
from openpilot.top.mapd.tw_limits.sources import DATASET_API, HEADERS, SOURCES, DownloadError, address, get
from openpilot.top.mapd.tw_limits.update import READERS, updated

OUT = Path(sys.argv[1])


def chain(host: str) -> None:
  out = subprocess.run(["openssl", "s_client", "-connect", f"{host}:443", "-servername", host], input="", capture_output=True, text=True, timeout=30)
  for line in out.stdout.splitlines():
    if line.strip().startswith(("s:", "i:", "0 s:", "1 s:", "2 s:", "Verif")):
      print("     ", line.strip()[:150])


def head(key: str, raw: bytes) -> None:
  lines = build.decode(raw).splitlines()
  print("   ", len(lines), "lines")
  for line in lines if key == "taipei" else lines[:4]:
    print("     ", line[:200])


def main() -> int:
  OUT.mkdir(parents=True, exist_ok=True)
  files: dict[str, bytes] = {}
  with requests.Session() as session:
    for key, source in SOURCES.items():
      print(f"== {key}: {source.title}")
      start = time.monotonic()
      if source.dataset:
        try:
          reply = session.get(DATASET_API.format(source.dataset), headers=HEADERS, timeout=(10, 30))
          print("    data.gov.tw", reply.status_code, reply.headers.get("Content-Type"), len(reply.content))
        except requests.exceptions.RequestException as e:
          print("    data.gov.tw", type(e).__name__, str(e)[:200])
      url = address(session, source)
      print("    address", url, "(the known one)" if url == source.url else "(new)")
      try:
        files[key] = get(session, url, source.max_mb << 20)
        print(f"    {len(files[key])} bytes in {time.monotonic() - start:.1f} s")
        (OUT / key).write_bytes(files[key])
      except DownloadError as e:
        print("    FAILED", "offline" if e.offline else "", str(e)[:300])
        try:
          hops = session.get(url, headers=HEADERS, timeout=(10, 30), stream=True)
          print("    hops", [(h.status_code, h.url[:120]) for h in (*hops.history, hops)], hops.headers.get("Server"))
        except requests.exceptions.RequestException as e2:
          print("    hops", type(e2).__name__, str(e2)[:300])
        try:
          chain(urlsplit(url).hostname or "")
        except subprocess.TimeoutExpired:
          print("    no answer at all")
        continue
      try:
        head(key, files[key])
      except Exception as e:
        print("    FORMAT", type(e).__name__, str(e)[:300])
  bad = 0
  for group in GROUPS:
    keys = [k for k, s in SOURCES.items() if s.group == group]
    if not all(k in files for k in keys):
      print("==", group, "NOT DOWNLOADED")
      bad += 1
      continue
    try:
      data = READERS[group](*(files[k] for k in keys))
      print("==", group, "ok", data["count"])
      if group == "taipei":
        print("   ", data["streets"])
      if group == "freeway":
        for name, road in data["routes"].items():
          line = road["line"]
          print("   ", name, len(line), "pieces", sum(map(len, line)), "points", line[0][0][0], line[-1][-1][0], road["up"], road["down"])
    except Exception as e:
      print("==", group, "NOT READ", type(e).__name__, str(e)[:300])
      bad += 1
  def downloaded(key: str) -> bytes:
    if key not in files:
      raise DownloadError("not downloaded")
    return files[key]
  data, failed, _ = updated(downloaded, read_data(SHIPPED_PATH), time.strftime("%Y-%m-%d"), lambda done, total: None)
  print("== the data for the next steps, the shipped one's:", sorted(failed))
  if data is not None:
    write_data(data, SHIPPED_PATH)
  return bad


if __name__ == "__main__":
  sys.exit(main())
