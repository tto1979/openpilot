# 給 Claude：TOP（tto1979/openpilot）

## 合併官方 commaai/openpilot

- 有 `UPSTREAM.md` 就先讀：TOP 改了哪些官方檔案、為什麼，以及合併時一定要保留的東西。
- 解衝突時，不要默默拿掉標著 `TOP:` 的程式碼；真的要拿掉，先問使用者。
- 一定要保留 `openpilot/common/hardware/comma/hardware.h` 裡 `get_device_type()` 的 `{"tici", cereal::InitData::DeviceType::TICI}`（上面有 TOP 的說明）。官方已經拿掉 comma three，這行一掉，comma three 就跑不了 openpilot，TOP 的安裝程式在 comma three 上也會中止。
- 合併完跑 `openpilot/common/hardware/comma/tests/test_device_map.py` 和 `openpilot/selfdrive/ui/installer/tests/test_make_installer.py`。
