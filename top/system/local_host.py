"""TOP (F-27): requests to the device's own web services (webrtcd/opview on 5001, the fleet manager on 8082) by its
address or name only.

A web page can have its own name resolve to the device (DNS rebinding): the browser then sends the page's requests to
the device and lets the page read the answers, as from its own site. Those requests carry the page's name as Host,
which isn't an address or the device's name. And a page elsewhere can post to the device (/notify): the browser says
which page in Origin, which then isn't the device itself. The opview app, athenad (comma connect) and curl send no
Origin, and Host is the address they connect to.
"""
import ipaddress
import socket
from urllib.parse import urlsplit

# the domains a LAN gives the device's name: mDNS (.local) and what routers' DNS adds. Any other domain after the name
# could be a site's own name pointed at the device (comma-xxxx.evil.example)
LOCAL_DOMAINS = ("local", "lan", "home", "home.arpa", "localdomain", "internal")


def _name(host: str) -> str:
  """the name or address in a Host value, without the port: "[fe80::1]:5001", "192.168.1.5:5001", "comma-x.local" """
  host = host.strip()
  if host.startswith("["):
    return host[1:host.find("]")].lower() if "]" in host else ""
  if host.count(":") == 1:  # name:port (an IPv6 address without brackets has more)
    host = host.split(":")[0]
  return host.rstrip(".").lower()


def host_allowed(host: str | None) -> bool:
  """An address, localhost or the device's name, alone or with a LAN domain after it (LOCAL_DOMAINS: comma-xxxx.local
  over mDNS, .lan or .home from the router's DNS). No Host at all: HTTP/1.0, not a browser."""
  if host is None:
    return True
  name = _name(host)
  if not name:
    return False
  try:
    ipaddress.ip_address(name)
    return True
  except ValueError:
    pass
  hostname = socket.gethostname().lower()
  return name == "localhost" or (bool(hostname) and name in [hostname] + [f"{hostname}.{d}" for d in LOCAL_DOMAINS])


def request_allowed(host: str | None, origin: str | None) -> bool:
  """Host as above, and an Origin, when there's one, that's the device itself (the same host and port)"""
  if not host_allowed(host):
    return False
  if origin is None:
    return True
  parts = urlsplit(origin.strip())
  return parts.scheme in ("http", "https") and host is not None and parts.netloc.lower() == host.strip().lower()
