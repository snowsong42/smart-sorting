# 31-Cam2 V4 重投票清理、两次 Omega 对照与显示不一致记录

日期：2026-12-21 13:20–13:30（Asia/Shanghai）
分支：`fix/multi-object-stacking`（STM32 `release` 仓库）
记录原因：用户断电前要求保存全部现场信息。本文只做记录，不代表已经完成新修改。

## 0. 用户最后的澄清

- 第二次 Omega 流程正确。
- 电脑端识别结果正确：**红色五棱柱**。
- 主控/流程使用的也是这个结果。
- 设备上的“显示屏”显示的是**红色长方体**。
- 也就是：**决策/控制链路正确，显示与决策不一致**。
- 用户先前说“这次识别错误了”，随后已澄清为上述现象；不能把第二次流程记成识别错误。

## 1. 当前部署状态（断电前）

### STM32 release
- HEAD：`4aa7f3a feat: 上电失败自动重启、初次取件范围限幅与 Cam2 串口探测`。
- 工作区未提交：
  - `src/main.cpp`：动态分盒（按类型首次出现顺序分配盒号）；Cam2 空台直接回托盘重抓，不再向 Cam1 核对/忽略；超时/持续不稳仍未决才走 Cam1 兜底。
  - `src/config.h`：5 号盒推入与分盒改为动态的注释；`zEdgePreOpenUs<=zPreOpenUs` 断言；当前工作区 `hostFeedback=true`。
  - `tool/omega_test/verify.py`：动态分盒测试期望 `[1,2,3,4,5,6,2,1,6,5,4,3]`、推入 2 次；单件进 1 号盒。
  - 未提交 patch 见 `附件-20261221/stm32_uncommitted.patch`。
- 板端日志出现 `OMEGA BOX_ASSIGN shape=.. color=.. box=..`，说明板上运行的是**包含上述未提交动态分盒改动的固件**；该固件是用户自行烧录的，本会话没有烧录主控。
- 宿主回归 `verify.py` 已跑通；`one_click` 编译成功（调试版）。

### 电脑端（`D:\EE\project\MaixCam\Double_Check4`）
- 当前代码已改：
  - `dashboard.py`：去掉按请求票据前缀清空投票、去掉每组 4 帧强制清空投票；连续投票保留；只有请求后的 4 帧与上一帧号重叠（帧号回退）时才清一次。重连/冻结/帧号回退的恢复清空保留。
  - `index.html`：提示改为“V4 连续投票，主控新请求不会清空已有投票”；`CAPTURE` 状态显示改为“等待判定”。
  - `WiFi_V4联调.md`：同步连续投票说明；打包文件名改为 `cam2_r3_v3.1.3.zip`。
- 已部署：停止旧 8798/8799/8800/8813 实例，13:12 启动唯一新实例 **http://127.0.0.1:8813/**；页面已是新文案。
- 断电前活动会话：`id=2293daacd196c026504a4d32`，`mode=i2c`，`review=true`，`ip=192.168.31.21`，`record=false`。
- 测试：`python -B -m unittest test_bridge test_reconnect test_stability test_v4`，32 项全部 OK。
- 该工程不在 git 仓库内。

### Cam2
- 运行目录 `/maixapp/apps/cam2_r3`，版本 **3.1.3**（`open_drain.py` 软件 I2C 备用通路 + V4）。
- 12:35:10 启动，监听 8786。
- 仍为每次 Q 后等 65 ms、收集 4 帧（跨度 ≥151 ms）小图（192×144）的 V4 流程；`WifiBridge.WINDOW=1.0 s`。
- 相机屏幕显示行来源：`Bridge.lines()`（最后接受的一条电脑结果，窗口 1.1 s），由 `cam2_r3/main.py` 画在屏幕底部；V4 结果走 `WifiBridge.accept()`。
- 当前 PIN 不记录（安全）。断电时 Cam2 已无法 SSH 连接（用户断电）。

## 2. 本次重要验证与两次 Omega 对照

### 2.1 较早的 `camera inspect` 验证
- 相机 inspect 曾成功：
  - `CAM2 scene=1`、`PIXEL10=2867,2850 shape=3 color=2 quality=96`
  - Cam2 日志 `V4 Q13 TARGET ... ms=690`；主控 `camera D scan=13 id=1 result=1`
  - `done_pending=0`；`handshake_timeouts=1`。
- 说明 V4 链路、软件 I2C 备用通路、PC 识别在正常摆放时可以跑通。

### 2.2 第一次 Omega（放歪）
- 起始状态：`OMEGA state=DONE placed=3` 后用户重新摆放，电脑端 V4 会话 i2c 在线。
- 软件、会话在两次之间没有任何变化；本会话未烧录、未重启主控。
- 主控串口关键日志：
  ```text
  OMEGA START placed=0
  OMEGA REQUEST stage=tray cam=1 seq=19
  OMEGA TARGET seq=19 pixel=2635,2065 xy=37.9,80.2 inside=1 quality=69
  OMEGA REQUEST stage=inspection cam=2 seq=66..69
  OMEGA RETRY stage=inspection scene=3 n=1..3 (keep looking)
  OMEGA WARN inspection still scene=3 after 6000ms
  OMEGA FALLBACK shape=3 color=1 (from cam1)
  OMEGA BOX_ASSIGN shape=3 color=1 box=1
  OMEGA INSPECT seq=69 shape=3 color=1 quality=0 box=1
  OMEGA PLACED count=1
  OMEGA REQUEST stage=check_platform cam=2 seq=70
  OMEGA PAUSED reason=inspection_platform_occupied placed=1
  ```
- Cam2 日志：
  ```text
  camera request scan=66
  V4 Q66 UNSTABLE items=[] ms=1007
  camera request scan=67
  V4 Q67 UNSTABLE items=[] ms=1041
  camera request scan=68
  V4 Q68 UNSTABLE items=[] ms=1020
  camera request scan=69
  V4 Q69 UNSTABLE items=[] ms=1012
  camera request scan=70
  V4 Q70 TARGET items=[{'u10': 5633, 'v10': 1200, 'shape': 3, 'color': 1, 'quality': 80}] ms=911
  ```
- 现象：Q66–Q69 全部在约 1 秒窗口被判为不稳定，主控 6 秒预算耗尽后拿 Cam1 分类兜底；Q70 平台检查识别到目标，主控暂停 `inspection_platform_occupied`。用户随后确认“刚才放歪了”。
- Q70 的相机握手没有在主控暂停时结束（PC 状态 `WAIT_D`，Cam2 日志没有 `camera D scan=70`）。

### 2.3 第二次 Omega（摆正后，未使用 reboot）
- 用户允许 reboot，但实际**没有 reboot**：直接从 `OMEGA PAUSED` 状态发送 `omega`；新批次的相机请求先取消了旧 Q70：
  - Cam2 日志先出现 `camera D scan=70 id=0 result=2`，随后 Q71。
- 主控关键日志：
  ```text
  OMEGA START placed=0
  OMEGA REQUEST stage=tray cam=1 seq=20
  OMEGA TARGET seq=20 pixel=3035,1755 xy=15.8,97.0 inside=1 quality=78
  OMEGA REQUEST stage=inspection cam=2 seq=71
  OMEGA BOX_ASSIGN shape=3 color=1 box=1
  OMEGA INSPECT seq=71 shape=3 color=1 quality=92 box=1
  OMEGA SETTLE 2000ms before going back to the stage
  OMEGA PLACED count=1
  OMEGA REQUEST stage=check_platform cam=2 seq=72
  OMEGA REQUEST stage=tray cam=1 seq=21..23
  OMEGA EMPTY consecutive=1..3
  OMEGA DONE total=1
  ```
- Cam2 日志：
  ```text
  camera D scan=70 id=0 result=2
  camera request scan=71
  V4 Q71 TARGET items=[{'u10': 3133, 'v10': 2917, 'shape': 3, 'color': 1, 'quality': 92}] ms=654
  camera D scan=71 id=1 result=0
  camera request scan=72
  V4 Q72 EMPTY items=[] ms=660
  camera D scan=72 id=0 result=2
  ```
- 结果：Q71 直接拿到 Cam2 目标（红色五棱柱，quality 92，654 ms），未触发 Cam1 兜底；平台检查 Q72 空台（660 ms）；连续 3 次空托盘后 `OMEGA DONE total=1`；耗时 58.9 s。
- 结束后（断电前读到）：
  ```text
  INIT=READY STATE=2 FAULT=0 MOVING=0 CAL=1
  XY10=1500,50 Z_US=1580 GRIP_NET=0 BASE_OK=1 HOLD=0
  OMEGA state=DONE placed=1 box1=1 box2..5=0 box6=0 empty=3 retry=0
  INSPECT selected=0 request=72 pending=0 scene=2 done_pending=0 handshake_timeouts=1
  ```
- 用户最终反馈：流程正确；电脑上识别为红色五棱柱；设备的显示屏显示红色长方体。

## 3. 判断/未解决问题

1. **两次之间软件/会话相同，只改了摆放**。第一次连续 1 秒超时与第二次 654 ms 成功说明摆放/识别条件足以决定 V4 是否超时；不能把第一次的失败单独归因于“重新投票时延”。但 Q71 仍有约 346 ms 的窗口余量，4 帧采集仍是风险。
2. **本次电脑端只去掉了“请求时清空投票”**；Cam2 仍等待 4 帧、电脑仍对 4 帧各推理一次。若要去掉 1 秒窗口风险，需要改为连续单帧回传/直接使用当前稳定结果；本次没有实现该方案。
3. **显示不一致**：用户明确 PC/流程结果（红色五棱柱）正确，设备显示屏为红色长方体。电脑端的决策链路和主控收到的 V4 结果是正确的，问题在显示一侧。待确认：
   - 具体是哪块屏（Cam2 的屏幕？主控/其它屏？）以及屏幕上的原始行（Cam2 屏幕应类似 `ID 54  Red Pent prism  92.0%`；注意不同屏幕可能口径不同）；
   - 最好有同时拍到 PC 结果与设备屏幕的照片；
   - 发生时点（Q71 之前/之后）及当时 PC 页面上 A 列与 B 列分别是哪个类别。
   - 代码线索：Cam2 屏幕行来自 `Bridge.lines()` 的最后一条电脑结果（1.1 s 窗口），与本轮 Q 的 V4 决策并非同一时刻口径；另外 `Bridge.name(key)` 对 `key=54`（shape 3、color 1）会显示 Red Pent prism，因此若同一 key 仍显示 Red Cuboid，需要进一步核对是哪条结果/哪个屏幕，不能仅靠当前日志定论。
4. 主控未提交的动态分盒/空台直接重抓改动仍在工作区（板端已运行含 `OMEGA BOX_ASSIGN` 的固件）；需要提交并决定后续版本。电脑端与 Cam2 工程没有 git 仓库，建议保留版本快照。

## 4. 本次保存的原始资料

目录：`docs/改动日志/附件-20261221/`

- `omega_run1_stm32.log`：第一次 Omega 的 STM32 串口完整捕获。
- `omega_run2_stm32.log`：第二次 Omega 的 STM32 串口完整捕获。
- `cam2_log_excerpt.txt`：两次 Omega 及更早 Q58–Q72 的 Cam2 关键日志摘录。断电时 Cam2 已不可达，未能再次拷贝完整的 `/maixapp/tmp/last_run.log`；完整文件仍在 Cam2 存储中，但下次应用启动时会重写，请以摘录为准。
- `pc_connection.log`：电脑端连接/恢复日志快照（含 13:18–13:22 的帧间隔超时、相机拒绝旧帧、取图超时等）。
- `stm32_uncommitted.patch`：STM32 当前未提交改动 patch。
- `cam2_r3_v3.1.3.zip`：部署在 Cam2 上的版本包。
- `cam2_latest_frame.jpg`：暂停后从 8813 取到的相机画面（Q70 之后，仅供参考）。
- 本次未保存：Cam2 当前 PIN（不记录）；PC 与 Cam2 工程源码的完整副本（源码仍在原目录）。

## 5. 常用命令/地址

- 电脑控制台：http://127.0.0.1:8813/ （当前代码；旧 8798/8799/8800 已停）。
- PC/Cam2 测试：`D:\EE\project\MaixCam\Double_Check2\tools\.venv-train\Scripts\python.exe -B -m unittest test_bridge test_reconnect test_stability test_v4`（32 项）。
- STM32 宿主回归：先 `hostFeedback=false` 再 `python -B tool\omega_test\verify.py`；提交前保持 `hostFeedback=false`。
- STM32 编译：`platformio run -e one_click`。
- Cam2 SSH：`root@192.168.31.21`，key `~/.ssh/maixcam2_e1fa_capture`（隐私，不在文档记录 PIN）。
- 重新打包 Cam2：`python -B pack_camera.py`（本目录版本 3.1.3）。

## 6. 补充（18:01 后）：显示不一致的根因与修复

用户指出“显示屏”就是 **STM32 的 UI 显示屏**，并让我读 `ui` 文件夹。检查后确认：

- `ui/Icon/0014..0019.png` 是 6 个固定顺序的名称图标：红长方体、红圆柱、红五棱柱、蓝长方体、蓝圆柱、蓝五棱柱；`0021..0026.png` 是对应的 6 张简图；`0013/0020` 为空白。
- 原 `src/main.cpp` 的 `realCell()` 在“名称/图片”两列直接返回**盒号**（1..6）。旧固定分盒时盒号==类型顺序，所以看起来正确；改成动态分盒后，红五棱柱分到 1 号盒时 UI 就按 1 号图标显示成“红色长方体”。这正是用户看到的：电脑/V4/主控正确为红五棱柱，UI 却显示红长方体。
- 修复（本次工作区，未提交、未烧录）：
  - `BatchState` 新增 `pendingType`/`recentType[3]`，保存本件真实类型图标编码（1..6，顺序同上）。
  - `previewRoute(box,type)` 同时记盒号与类型；`sortInspected()` 传 `typeIndex+1`；
  - `recordPlacement()` 同步移位保存类型；`clearBatch()` 清零；
  - `realCell()` 的“名称/图片”列改为返回 `pendingType` / `recentType`，不再返回盒号；
  - 宿主回放 `simulation.cpp` 的 UI 自测改为故意让盒号≠类型并断言 UI 显示类型；`verify.py` 通过；`one_click` 编译成功。
  - `ui` 资源/图标无需改动；UI 仍按 1..6 图标编码显示实际类型。
- 结论：这不是识别/控制错误，是动态分盒后 UI 仍按固定盒号取名称/图片。修复后红五棱柱分到任意盒都会显示红五棱柱图标与名称。板端尚未烧录该修复，仍是用旧 UI 逻辑的固件。
