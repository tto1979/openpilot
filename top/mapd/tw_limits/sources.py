"""
TOP: where tw_limits' files come from, and downloading them. data.gov.tw is asked for each file's address first: some
change with every release (the cameras', daily). Its last known one otherwise. A list that's a page of a site is looked for in the
site's own index of them.
"""
import json
import re
import time
from dataclasses import dataclass
from html.parser import HTMLParser
from urllib.parse import urljoin, urlsplit

import requests

from openpilot.common.swaglog import cloudlog
from openpilot.top.selfdrive.modeld.driving_models import GITHUB_REMOTE_RE

DATASET_API = "https://data.gov.tw/api/v2/rest/dataset/{}"
HEADERS = {"User-Agent": "openpilot-TOP (Taiwan speed limit data update)"}  # what it is: no browser
CONNECT_TIMEOUT_S = 10.
READ_TIMEOUT_S = 30.
FILE_TIMEOUT_S = 180.  # a whole file, however slowly it comes
TRIES = 2
RETRY_WAIT_S = 3.
MAX_REDIRECTS = 5
DATASET_MAX_BYTES = 1024 * 1024  # data.gov.tw's answer: some kB
INDEX_MAX_BYTES = 2 * 1024 * 1024

# the only sites asked, for every address and every redirect: data.gov.tw's answer names where a file is, and a site where it
# went, neither is to send the device anywhere else (its own network, a site without TLS)
HOSTS = re.compile(r"([a-z0-9-]+\.)*gov\.tw|([a-z0-9-]+\.)*gov\.taipei|data\.taipei|raw\.githubusercontent\.com")

# 公路局's site asks who it takes for a robot to show they're a person (hCaptcha), a device at home too (Dec 2026): 省道's data is
# also kept on this branch of the repo the device was installed from (GitRemote, as the driving models' list). Its README says how
COPY_BRANCH = "tw-limits"
COPY_FILE = "tw_limits.json.gz"
COPY_MAX_BYTES = 4 * 1024 * 1024


class DownloadError(Exception):
  """offline: no connection at all, not the site's answer. refused: the site doesn't give the file now, not asked again"""
  def __init__(self, message: str, offline: bool = False, refused: bool = False):
    super().__init__(message)
    self.offline = offline
    self.refused = refused


@dataclass(frozen=True)
class Source:
  group: str
  title: str
  url: str  # the last known address
  dataset: str = ""  # data.gov.tw's number, "" if the file isn't there
  match: str = ""  # in the description of the one wanted, of a dataset with several, or in its title in the index
  index: str = ""  # what's wanted is a page, and this the one that links to it, the newest first
  max_mb: int = 24


SOURCES = {
  "signs": Source("provincial", "交通部公路局 省道速限圖資",
                  "https://www.thb.gov.tw/Common/ThbOpenDataService.ashx?SN=488&format=4&rel=156903", "105021"),
  "posts": Source("provincial", "交通部公路局 省道里程坐標(里程牌標誌)",
                  "https://www.thb.gov.tw/Common/ThbOpenDataService.ashx?SN=484&format=4&rel=156905", "7040"),
  "freeway_limits": Source("freeway", "交通部高速公路局 國道各主要路段速限表",
                           "https://www.freeway.gov.tw/Upload/DownloadFiles/" +
                           "%e5%9c%8b%e9%81%93%e5%90%84%e4%b8%bb%e8%a6%81%e8%b7%af%e6%ae%b5%e9%80%9f%e9%99%90.csv", "40476"),
  "freeway_posts": Source("freeway", "交通部高速公路局 國道交通標誌位置", "https://www.freeway.gov.tw/UserFiles/國道交通標誌位.csv", "98447"),
  "cameras": Source("cameras", "內政部警政署 測速執法設置點",
                    "https://opdadm.moi.gov.tw/api/v1/no-auth/resource/api/dataset/EA5E6FCD-B82D-43B7-A5CF-E9893253187E/resource/" +
                    "1E0C74CB-1ECD-4919-966F-A2D9CFA27C91/download", "7320"),
  "taipei": Source("taipei", "臺北市交通管制工程處 市區道路速限",
                   "https://data.taipei/api/dataset/ba35cc86-d2b7-4367-ab26-d0032967050f/resource/bf38a8ff-8af3-447d-a1b4-962019fb10cb/download",
                   "121671", "50公里"),
  "mobile_ntpc": Source("mobile_ntpc", "新北市政府警察局交通警察大隊 移動式科學儀器執法設備設置地點",
                        "https://www.traffic.police.ntpc.gov.tw/cp-3313-97704-27.html", match="移動式科學儀器執法設備設置地點",
                        index="https://www.traffic.police.ntpc.gov.tw/lp-3313-27-1-60.html", max_mb=4),
  "mobile_taichung": Source("mobile_taichung", "臺中市政府警察局 移動式測速照相取締地點",
                            "https://newdatacenter.taichung.gov.tw/api/v1/no-auth/resource.download?rid=98a68386-8664-4004-a00b-5318e826646e",
                            "170672", max_mb=4),
}


def allowed(url: str) -> bool:
  """https, on one of HOSTS"""
  try:
    parts = urlsplit(url)
    return parts.scheme == "https" and parts.port in (None, 443) and "@" not in parts.netloc and \
      HOSTS.fullmatch(parts.hostname or "") is not None
  except ValueError:
    return False


def _open(session: requests.Session, url: str) -> requests.Response:
  """the site's answer, its redirects followed while they're allowed(): a plain http one by https instead"""
  for _ in range(MAX_REDIRECTS + 1):
    if not allowed(url):
      raise DownloadError(f"not asked: {url[:100]}")
    response = session.get(url, headers=HEADERS, timeout=(CONNECT_TIMEOUT_S, READ_TIMEOUT_S), stream=True, allow_redirects=False)
    target = session.get_redirect_target(response)
    if target is None:
      return response
    response.close()
    url = urljoin(url, target)
    if url.startswith("http://") and allowed(by_tls := "https://" + url.removeprefix("http://")):
      url = by_tls
  raise DownloadError(f"more than {MAX_REDIRECTS} redirects")


def _get(session: requests.Session, url: str, max_bytes: int, page: bool = False) -> bytes:
  deadline = time.monotonic() + FILE_TIMEOUT_S
  with _open(session, url) as response:
    if response.status_code != 200:
      raise DownloadError(f"HTTP {response.status_code}", refused=response.status_code in (401, 403, 429))
    chunks, size = [], 0
    for chunk in response.iter_content(64 * 1024):
      chunks.append(chunk)
      size += len(chunk)
      if size > max_bytes:
        raise DownloadError(f"more than {max_bytes} bytes")
      if time.monotonic() > deadline:
        raise DownloadError(f"not whole in {FILE_TIMEOUT_S:.0f} s")
    if not size:
      raise DownloadError("empty")
    file = b"".join(chunks)
    if not page and file[:64].lstrip(b"\xef\xbb\xbf \r\n\t").startswith(b"<"):
      # 公路局's site asks who it takes for a robot to show it's a browser (Dec 2026, after many downloads in an hour)
      raise DownloadError("a web page, not the file", refused=True)
    return file


def get(session: requests.Session, url: str, max_bytes: int, page: bool = False) -> bytes:
  """the file (or the page it is), tried again once unless the site refuses it. DownloadError says why not (never the TLS check left out)"""
  for n in range(TRIES):
    try:
      return _get(session, url, max_bytes, page)
    except DownloadError as e:
      if e.refused:
        raise
      error = e
    except requests.exceptions.SSLError as e:  # a ConnectionError too, but the site did answer
      error = DownloadError(f"TLS: {e}")
    except (requests.exceptions.ConnectionError, requests.exceptions.ConnectTimeout) as e:
      error = DownloadError(type(e).__name__, offline=True)
    except requests.exceptions.RequestException as e:
      error = DownloadError(type(e).__name__)
    if n + 1 < TRIES:
      time.sleep(RETRY_WAIT_S)
  raise error


def copy_url(remote: str | None) -> str | None:
  m = GITHUB_REMOTE_RE.match(remote or "")
  return f"https://raw.githubusercontent.com/{m[1]}/{m[2]}/{COPY_BRANCH}/{COPY_FILE}" if m else None


class _Links(HTMLParser):
  """[(address, text)] of a page's links"""
  def __init__(self):
    super().__init__()
    self.found: list[tuple[str, str]] = []
    self._open = False

  def handle_starttag(self, tag, attrs):
    if tag == "a":
      self.found.append((dict(attrs).get("href") or "", ""))
      self._open = True

  def handle_endtag(self, tag):
    self._open = self._open and tag != "a"

  def handle_data(self, data):
    if self._open:
      href, text = self.found[-1]
      self.found[-1] = href, text + data


def indexed(session: requests.Session, source: Source) -> str:
  """a page's address in its site's index, the last known one if it isn't there"""
  links = _Links()
  try:
    links.feed(_get(session, source.index, INDEX_MAX_BYTES, page=True).decode("utf-8", "replace"))
    url = next((urljoin(source.index, href.strip()) for href, text in links.found if source.match in text), "")
  except (DownloadError, requests.exceptions.RequestException, ValueError) as e:
    cloudlog.warning(f"tw_limits: {source.index}: {type(e).__name__}, its last known address")
    return source.url
  return url or source.url  # download() asks the known one if this isn't one of HOSTS


def address(session: requests.Session, source: Source) -> str:
  """the file's address now, data.gov.tw's; the last known one if it can't tell"""
  if source.index:
    return indexed(session, source)
  if not source.dataset:
    return source.url
  try:
    reply = json.loads(_get(session, DATASET_API.format(source.dataset), DATASET_MAX_BYTES))
    files = [f for f in reply["result"]["distribution"]
             if str(f.get("resourceFormat", "")).upper() == "CSV" and source.match in str(f.get("resourceDescription", ""))]
    url = str(files[0]["resourceDownloadUrl"]) if len(files) == 1 else ""
  except (DownloadError, requests.exceptions.RequestException, ValueError, KeyError, TypeError, AttributeError) as e:
    cloudlog.warning(f"tw_limits: data.gov.tw's {source.dataset}: {type(e).__name__}, its last known address")
    return source.url
  if not allowed(url):
    cloudlog.warning(f"tw_limits: data.gov.tw's {source.dataset}: {len(files)} files, {url[:100]!r}, its last known address")
    return source.url
  return url


def download(session: requests.Session, source: Source) -> bytes:
  url = address(session, source)
  max_bytes = source.max_mb * 1024 * 1024
  page = bool(source.index)
  try:
    return get(session, url, max_bytes, page)
  except DownloadError as e:
    if url == source.url or e.offline or e.refused:
      raise
    return get(session, source.url, max_bytes, page)
