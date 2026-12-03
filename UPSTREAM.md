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

官方 UI 改用 CPU 繪圖後（raylib `399a3d3`，openpilot `ed7db706d`），畫面交給顯示旋轉器（sde_rotator）轉成直向；C3 開機用的舊 tici 核心（`agnos_tici.json` 的 AGNOS 12.8 boot）上旋轉器每格都回 EIO，螢幕出不來。`launch_chffrplus.sh` 在 C3 上編譯 `top/system/hardware/tici_rotator.c` 並 `LD_PRELOAD`，改由 CPU 做同樣的旋轉。之後官方再改 raylib 的 COMMA 顯示路徑時要一起檢查。
