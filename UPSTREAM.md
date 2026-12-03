# 跟進的官方 commit

每次合併官方後更新這份紀錄。合併方式見各 merge commit 的說明。

## main-0.11.3-dev（2026-12-03）

| repo | TOP 分支 | 跟進的官方 commit | 合併前的 TOP 基底 |
|---|---|---|---|
| openpilot | `main-0.11.3-dev` | commaai/openpilot master `21a937c17965e9fdd5197eb27151ade6e0121eba`（2026-12-02，mici: driving personality popup and cleanup of the popups thing #39554），0.11.3 開發中 | `main-0.11.2` `0bdb187526a07e0468046f9349e73a29ac418c63`（官方 v0.11.2 `6939d172e85e3b91f16d90cc8de72e8f938cc196`） |
| opendbc | `top-0.11.3-dev` | commaai/opendbc `66b4002800e30b0ca28f91f73e7dd872da147c76`（2026-11-25，safety: reset heartbeat mismatches on every engagement #4102），即官方 openpilot master 所 pin 的版本 | `top-0.11.2` `a2ad28a5240c75e7be8175ee9de520c7626b7394` |
| panda | `top-0.11.3-dev` | commaai/panda `2ac5253ddb7f7533b7f082796cb7016ef71fdd1e`（2026-11-27，reflash_internal_panda: support the upstream kernel's GPIO numbering #2494），即官方 openpilot master 所 pin 的版本 | `top-0.11.2` `25250556d28783c7c5b7daf4f453d2d4c144c912` |

其他 submodule（msgq、rednose、teleoprtc、tinygrad）直接用官方 master 的 pin。

作法：比照 StarPilot，保留 chill 為預設、實驗模式為開關；官方的 Autospeed（CurveSpeed、AccelBoost）只在實驗模式作用。

## comma three（C3）

**C3 用安裝畫面裝本 fork 的任何 main 分支都要能開機。** AGNOS 20 以新核心為前提重寫（拿掉 udev、改用 boot.sh、20.7 換新 XBL）。第一次在 C3 上配 `agnos_tici.json` 的 AGNOS 12.8 abl/boot 刷 20.7 時曾不斷重啟（原因不明，連點逗號清空後重裝就好），之後乾淨安裝的 20.7 在 C3 上開機並跑過 main-0.11.3-dev。`agnos.py` 的 `TICI_VALIDATED` 列出在 C3 上開機過的 AGNOS（comma 的 12.8，和本 fork 各分支的 13.1、16、17.2、18.4、19.9、20.7，每個分區都要相符），其他版本在 C3 上一律拒刷。

各 main 分支（main、main-0.10.3、main-0.11.0、main-0.11.1、main-0.11.2、main-0.11.3-dev，和 c3）的 `launch_chffrplus.sh` 在 C3 上：
- 換 AGNOS（升級或退回）時，`tici_agnos_update` 用目前這版 AGNOS 叫得出畫面的 updater，照常顯示「需要更新」、點 Install 後顯示進度：AGNOS 16 起用 AGNOS 自己的 `/usr/comma/updater`（為它自己那版做的；20 起畫面要經過旋轉器，在 C3 上 LD_PRELOAD `tici_rotator.c`），12.8、13.1 用 weston 的 updater（`updater_weston`，舊分支本來就有，新分支加上同一個 LFS 檔）。分支自己的 updater 是給 3X/four 從比自己舊的 AGNOS 跑的，在 C3 上靠不住（main-0.11.2 的在 12.8 上叫不出畫面、在 20.7 上會當掉）。
- updater 當掉，或 5 分鐘內沒人點 Install（看不到畫面或沒人在），改由 `tici_agnos_flash` 不顯示畫面直接 `agnos.py --swap`（期間停在開機 logo 幾分鐘）。較舊分支（main 到 main-0.11.1、c3）的 `agnos.py` 改成用到 casync 時才 import 它，獨立刷寫只要標準庫和 requests，在 20.7 的 Python 上也跑得動。
- 拒刷或 30 次都刷不成（網路、時間不對）時，`tici_back_to_setup` 把 `/data/continue.sh` 改名成 `continue.sh.refused` 並重開回 AGNOS 的安裝畫面，不會停在開機 logo（AGNOS 看到 continue.sh 就關掉 SSH，openpilot 又起不來）：可以直接改裝別的分支，沒設 GitHub 金鑰時 AGNOS 會放回設定用的 SSH 金鑰（只限私人網段）；原因寫在 `/data/tici_agnos_refused`。
- 要在 C3 上測還沒驗證的 AGNOS：`touch /data/tici_allow_unvalidated_agnos`，把 continue.sh 改回來再重開（開機循環的話連點逗號清空，或用 flash.comma.ai 重刷）。

C3 上跑過 AGNOS 20 後，數據機會被 AGNOS 20 的 modem 服務設成 ECM（`usbnet` 1，存在數據機裡）；main-0.11.2 啟動時會自己改回 QMI，更舊的分支還沒有，退回去後行動網路不通（WiFi 正常）。

AGNOS 20 的 `boot.sh` 只替 3X/four 設定 GPIO：C3 的內建 panda 和數據機接在一顆 USB hub 後面，AGNOS 12.x 開機時會把 hub 的 reset（GPIO 30）拉高，20 沒做，所以 panda 進不了 DFU、數據機沒有 IMEI 而無法註冊。`launch_chffrplus.sh` 的 `set_tici_gpios` 補上 GPIO 30，並 export pigeond 要用的 u-blox 腳位（32、33）。註冊改等數據機的 IMEI（`top/system/hardware/tici_modem.py`），沒插 SIM 時直接問數據機；沒註冊成功的 C3 每次啟動都會再試。

官方 UI 改用 CPU 繪圖後（raylib `399a3d3`，openpilot `ed7db706d`），畫面交給顯示旋轉器（sde_rotator）轉成直向；C3 的舊 tici 核心上旋轉器每格都回 EIO，螢幕出不來（AGNOS 20.4 起的 updater 畫面也一樣）。`launch_chffrplus.sh` 在 C3 上編譯 `top/system/hardware/tici_rotator.c` 並 `LD_PRELOAD`，改由 CPU 做同樣的旋轉；已在 C3 上確認 updater 畫面能顯示。之後官方再改 raylib 的 COMMA 顯示路徑時要一起檢查。
