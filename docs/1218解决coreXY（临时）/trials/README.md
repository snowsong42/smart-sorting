# 试验记录（2026-12-18，固定 0x6B 基线）

按 [实验与修改指示](../实验与修改指示.md) 执行。未烧录、未改参数、未切换驱动器校验方式、未启动 Omega。

## 目录

```text
trials/
  precheck/              只读状态 + 10 s 空闲轮询
  static/                静止组（5 点 × 3 轮 × 20 s） + 首个异常记录
  static/static.csv      逐样本 status 数据（原始）
  static/samples.csv     按交接要求的字段整理的逐样本 CSV
  static/transit.csv     换点 transit 逐段
  static/static-summary.csv 每点/每轮汇总
  static/first-anomaly.md   首个异常（19:29:00 STALL M1）记录
  static/fault-status-log.txt  故障时的 status/log 快照
  static/raw.log         全部原始串口行（主机时间戳）
  static/raw-fault-snapshot-1929.log  19:29 故障时刻的 raw 快照
  motion-attempt1/       运动组第 1 次尝试（被 M2 MOVE_REJECT 0xC2 中止）
  motion/                运动组（6 组 × 5 轮 × 4 段 = 120 段）
  motion/motion.csv      逐段（每段 go 的目标/反馈/耗时/偏差/漂移/状态）
  motion/motion-summary.csv 按点位+方向汇总
  motion/segments.csv    交接字段格式的逐段 CSV（含 transit）
  motion/transit.csv     换组 transit
  crc8-offline/          CRC8 离线验证（表、向量、错误测试）
```

## 环境与状态（开始时）

- 控制台：USB CDC，SN `367C376C3034`，COM9，115200 8N1；固件为 release（HEAD `08f7ea4` 时构建的实机固件）。
- `status`：`INIT=MANUAL STATE=2 FAULT=0 HOME_STAGE=0 STEP=5 MOVING=0 CAL=1 RESET=reset pin`；
  `XY10=1500,50 Z_US=1150 GRIP_NET=0 BASE_OK=1 HOLD=0`；`M1=03/0 M2=03/0`；`OMEGA state=IDLE`。
- 本次开机日志：`HOME_DONE display X=162.0mm Y=0.0mm` → `INIT grip retry=1/2` → `INIT failed=park`（16.476 s）。
  坐标可信性：`CAL=1`、当前点 (150,5) = 待机点、M1/M2 均 `0x03` 使能+到位、静止、无故障。
  遗留：启动阶段 63–244 s 有 9 条 `POS_FRAME_REJECT`（原始日志见 `static/fault-status-log.txt`）。
- 未自动 home、未清故障、未启动 Omega。实验期间 `recover` 仅在 19:29 故障后由操作者授权执行（第 1 次超时，第 2 次成功）。

## 主机脚本（可复现）

- `exp_runner.py`（本目录）：`precheck | static | motion`，`--out` 可选输出子目录；只用 `status/params/log/go`，
  自动记录 `status` 的完整应答/超时、逐段耗时、双轴状态与转速、故障与偏差；发现 FAULT/STATE=5/USB 断开即中止本组。
  - `go` 命令的应答会等待约 0.8 s（UART quiet + waitDriveIdle），脚本按最长 2.5 s 读取；`ERR busy` 最多重试 5 次。
  - 驱动拒绝 0xFD（`MOVE_REJECT ... no fault`）时，脚本在确认未动作且无故障后用同一绝对目标重试（最多 3 次），并在 `备注` 记 `retries=`。
- `crc8_offline.py`：CRC8 离线验证（见 `crc8-offline/summary.md`）。
- 运行环境：`C:\Program Files\Python312\python.exe`（pyserial 3.5）；同一时间只能有一个进程持有串口。
- 复现：`python exp_runner.py precheck` → `python exp_runner.py static` → `python exp_runner.py motion`。
  重跑前应确认：夹爪空、Z 已抬起（1150 µs）、`CAL=1`、`FAULT=0`、`OMEGA=IDLE`、路径畅通、有人在急停旁。

## 异常事件汇总

| 时间 | 事件 | 关联段 | 结果 |
| --- | --- | --- | --- |
| 19:29:00.749 | `FAULT=1` / `STALL M1 flags=0x09 rpm=0` | transit static-r3 center→xsmall 1/5 `go 64.5 100.0` | 位置未变 810,1000；STATE=5；脚本中止静态组。`recover` 第 1 次超时，第 2 次成功（FAULT=0, STATE=2） |
| 19:22:44.461 → 45.600 | `MOVE_NO_ACK M2` → `MOVE_DONE_NO_ACK position reached; 0xFD ack missing` | transit static-r2 xsmall→xlarge 1/7 | 位置到达 |
| 19:25:02.131 | 1 次 `status` 无完整应答（906 ms 超时） | static-r2-ylarge 采样 | 同一时刻 `status` 正常（`FAULT=0`） |
| 19:35:20.123 | `MOVE_REJECT M2 result=0xC2; move aborted, no fault` | motion-attempt1 transit to center-X 1/4 `go 31.5 100.0` | 位置未变 150,1000；无故障；尝试 1 中止 |
| 19:37:23.977 | `MOVE_REJECT M2 result=0xA2` | motion center-Y +Y round3 `go 81.0 105.0` | 位置未变；脚本等满 8 s 超时后重试成功（retries=1，耗时 9531 ms） |
| 19:38:24.739 | `MOVE_NO_ACK M2` → `MOVE_DONE_NO_ACK` | motion xsmall-Y -Y round5 | 位置到达 (150,950)，无故障 |
| 19:39:02.544 | `MOVE_NO_ACK M2` → `MOVE_DONE_NO_ACK` | motion xlarge-Y -Y round4 | 位置到达 (1470,950)，无故障 |
| 19:39:56.104 | `MOVE_NO_ACK M2` → `MOVE_DONE_NO_ACK` | transit ylarge-X ysmall→ylarge 3/9 | 位置到达 |
| 19:40:01.606 | `MOVE_REJECT M2 result=0x82` | transit ylarge-X ysmall→ylarge 6/9 `go 81.0 128.3` | 位置未变 810,1094；脚本等满 12 s 超时后重试成功（retries=1，耗时 14141 ms） |
| 19:40:16.785 | `MOVE_NO_ACK M2` → `MOVE_DONE_NO_ACK` | transit ylarge-X ysmall→ylarge 7/9 | 位置到达 |
| 19:40:41.950 | `MOVE_REJECT M2 result=0xE2` | motion ylarge-X -X round4 `go 76.0 185.0` | 固件报 abort 但电机随后实际动作（M2 01/11，XY 810,1850→760,1850，路径中 X/Y 同时变化），1.56 s 后到位 |

全部异常都与驱动 `0xFD` 应答/状态有关且都指向 **M2**；`0x82/0xA2/0xC2/0xE2` 不在手册 0xFD 标准返回码里
（手册：`02` 正确、`E2` 参数/条件不满足、`EE` 格式错、`9F` 完成），`0x02` 的高位被置 1 即得这些值；
`0x6B` 固定帧尾不校验数据，无法区分“真实拒绝”与“应答帧数据位被破坏”。
**尚无原始电机串口帧，不能下结论；这需要 CRC8 复测或线上抓帧。**

## 现场观察（操作者）

- 运动组期间目视：“有异常，基本都是斜向运动，或者卡顿了一次。”

## 未做 / 限制

- 未烧驱动校验方式、未烧测试固件、未抓电机 UART 原始波形 → CRC8 真机验证与“是否真实堵转”未证实。
- 静态组查询节奏为每点每轮 11 次（脚本收尾等待导致约 1.9 s 一次），因提示符无换行导致首次 `status` 读取多等约 0.9 s；
  各点/各轮节奏一致，记录见 `static/static.csv`。之后修复了读取逻辑（运动组为快速轮询）。
- 运动中异步 `status` 的电机坐标/转速只作“是否仍在动”的参考，未据此判打滑；打滑/偏差均以停稳后的
  `status` 反馈判定。

## CRC8 轮次（2026-12-18 晚）

- 首轮 CRC8（固件第一版，运行时 `xy crc8 on` 切换后）：`crc8-precheck/`、`crc8-static/`、`crc8-motion/`。
  静止组 15 窗 × 20 样本 = 300 个样本全部完整应答、0 超时；换点 88 段全部到位。
  运动组 120/120 段到位、换组 30 段到位、0 次重试、终点偏差最大 0.1 mm、法向漂移 0。
  异常：`MOVE_REJECT` 0 次、`STALL M1`/锁存故障 0 次（固定 0x6B 时为 4 次 reject、1 次 STALL）；
  `MOVE_NO_ACK M2` 仍在：静止 2 次、运动 6 次，均有 `MOVE_DONE_NO_ACK position reached`；
  3 次 `status` 应答不完整（906–922 ms，raw 可见主机侧断行 `...GRIP_FLAGstatus`，USB 控制台丢行）。
- 启动自动切换：第一版在 381 ms 读配置失败（驱动器未就绪）；改为 Startup 等待 2 s 后执行并重试。
  第二版烧录后启动日志 `XY_CHECKSUM=crc8 M1bad=0 M2bad=0`，CRC8 下 XY 回零成功（`HOME_DONE total_ms=21213`，
  `CAL=1`）；随后夹爪回零连续 3 次 `GRIP_HOME no progress`（机械/绕线问题，已处理），未再跑全量实验。
- 最终代码（`docs/改动日志/09-M1M2与夹爪统一CRC8.md`）：三台驱动器都固化为 CRC8，删除 0x6B 模式与切换命令。
