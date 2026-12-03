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
