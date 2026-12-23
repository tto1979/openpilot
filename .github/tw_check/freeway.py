"""tw branch only: how 高公局's posts (95016) and signs (98447) files are written: their columns and a few lines"""
import io
import zipfile

import requests

from openpilot.top.mapd.tw_limits import build
from openpilot.top.mapd.tw_limits.sources import DATASET_API, HEADERS


def show(name: str, raw: bytes) -> None:
  if raw[:2] == b"PK":
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
      for info in z.infolist():
        print("   ", repr(info.filename), info.file_size)
        if info.file_size:
          show(info.filename, z.read(info))
    return
  text = build.decode(raw)
  if "<kml" in text[:2000]:
    print("      Folders", text.count("<Folder"), "Placemarks", text.count("<Placemark"), "Points", text.count("<Point"))
    i = text.find("<Placemark")
    print("     ", text[:500].replace("\n", " "), "...", text[i:i + 1600].replace("\n", " "))
    return
  lines = text.splitlines()
  print("     ", len(lines), "lines", *[line[:300] for line in lines[:4]], sep="\n      ")
  limits = [line for line in lines if "速限" in line or "限5" in line]
  print("      with 速限 or 限5:", len(limits), *[line[:300] for line in limits[:6]], sep="\n      ")


def main() -> None:
  for dataset in ("95016", "98447"):
    reply = requests.get(DATASET_API.format(dataset), headers=HEADERS, timeout=(10, 30))
    for file in reply.json()["result"]["distribution"]:
      url = file["resourceDownloadUrl"]
      try:
        found = requests.get(url, headers=HEADERS, timeout=(10, 60))
        print("==", dataset, file["resourceDescription"], file["resourceFormat"], found.status_code, len(found.content), url)
        if found.ok:
          show(file["resourceDescription"], found.content)
      except (requests.exceptions.RequestException, build.BuildError, zipfile.BadZipFile) as e:
        print("==", dataset, type(e).__name__, str(e)[:300])


if __name__ == "__main__":
  main()
