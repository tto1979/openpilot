# Fleet Manager

Fleet Manger on openpilot allows viewing dashcam footage, screen recordings, and error logs by connecting to the comma device via the same network, with your mobile device or PC. Big thanks to [actuallylemoncurd](https://github.com/actuallylemoncurd), [AlexandreSato](https://github.com/alexandreSato), [ntegan1](https://github.com/ntegan1), and [royjr](https://github.com/royjr).

The network can be set up by Wi-Fi, mobile hotspot, or tethering on the comma device. Navigate to http://tici:8082/ OR http://ipAddress:8082 to access.

## TOP: navigation

`/nav` is TOP's navigation page (`top/system/opview_api/nav.html`: the destination from a Google / Apple Maps link,
coordinates or a name, favorites and recent places, the Mapbox token, navigation on or off), with its API at `/api/nav`
and `/api/nav/<action>` (`NavAPI.actions()` in `top/system/opview_api/nav.py`, the same as on the opview server). Linked
from every page's menu and from the home page the device's QR code opens (Device > Navigation & DashCam; navigation & dashcam on the
comma four). Unlike the rest of the fleet manager it needs opview's pairing code, to read it (where the car goes: the
destination, recent and favorite places) and to change it (the destination, favorites, the token, navigation on or off),
as opview's `/nav` on port 5001: the page asks for it once and keeps it. The code is under Navigation on the comma 3/3X
(Settings > OSM) and on the comma four's maps page (pairing code). Requests from other sites' pages are refused (F-27).
