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

**C3 跑 main-0.11.3-dev 還在驗證中。** AGNOS 20 以新核心為前提重寫（拿掉 udev、改用 boot.sh、20.7 換新 XBL）。第一次在 C3 上配 `agnos_tici.json` 的 AGNOS 12.8 abl/boot 刷 20.7（保留原本的 /data）時，開機到 SSH 起來前就不斷重啟，原因不明。清空 /data 後重裝，20.7 就能開機並進到 UI。`agnos.py` 的 `TICI_VALIDATED` 只列在 C3 上開機過的 AGNOS（comma 的 12.8，和本 fork 各分支的 13.1、16、17.2、18.4、19.9，每個分區都要相符），其他版本在 C3 上一律拒刷，設定裡切換分支也會失敗。用安裝畫面或手動 clone 把這種分支裝到 C3 時，`launch_chffrplus.sh` 不會停在開機 logo（AGNOS 看到 `/data/continue.sh` 就關掉 SSH，openpilot 又起不來，只能清空重來），而是把 continue.sh 改名成 `/data/continue.sh.refused` 並重開回 AGNOS 的安裝畫面：可以直接改裝別的分支（例如 main-0.11.2），沒設 GitHub 金鑰時 AGNOS 也會放回設定用的 SSH 金鑰（只限私人網段）；原因寫在 `/data/tici_agnos_refused`。要在 C3 上測新的 AGNOS：`touch /data/tici_allow_unvalidated_agnos`，把 continue.sh 改回來再重開（開機循環的話要用 flash.comma.ai 重刷）。20.7 要等 panda、數據機、聲音、鏡頭、GPS 都確認正常後才加進清單。

AGNOS 20 的 `boot.sh` 只替 3X/four 設定 GPIO：C3 的內建 panda 和數據機接在一顆 USB hub 後面，AGNOS 12.x 開機時會把 hub 的 reset（GPIO 30）拉高，20 沒做，所以 panda 進不了 DFU、數據機沒有 IMEI 而無法註冊。`launch_chffrplus.sh` 的 `set_tici_gpios` 補上 GPIO 30，並 export pigeond 要用的 u-blox 腳位（32、33）。註冊改等數據機的 IMEI（`top/system/hardware/tici_modem.py`），沒插 SIM 時直接問數據機；沒註冊成功的 C3 每次啟動都會再試。

官方 UI 改用 CPU 繪圖後（raylib `399a3d3`，openpilot `ed7db706d`），畫面交給顯示旋轉器（sde_rotator）轉成直向；C3 的舊 tici 核心上旋轉器每格都回 EIO，螢幕出不來（AGNOS 20.4 起的 updater 畫面也一樣）。`launch_chffrplus.sh` 在 C3 上編譯 `top/system/hardware/tici_rotator.c` 並 `LD_PRELOAD`，改由 CPU 做同樣的旋轉；已在 C3 上確認 updater 畫面能顯示。之後官方再改 raylib 的 COMMA 顯示路徑時要一起檢查。
