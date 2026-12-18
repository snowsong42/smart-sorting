# 首个异常记录（固定 0x6B 基线，静态组 round3 途中）

实验：固定 0x6B 静态通信组（`trials/static`，2026-12-18 19:14–19:29）
主机原始记录：`raw.log`、`raw-fault-snapshot-1929.log`、`static.csv`、`transit.csv`、`queries.csv`、`fault-status-log.txt`

## 时间线（主机 wall time / 固件 ms）

- 19:28:44–19:28:59 在中心点 (81.0, 100.0) 静止采样：每条约 1.9 s 一次 `status`，各样本 `FAULT=0 STATE=2 MOVING=0 M1=03/0 M2=03/0`，XY 稳定 810,1000。
- 19:29:00.489 主机发 `go 64.5 100.0`（transit static-r3 center→xsmall 第 1/5 段，起点 810,1000，终点 645,1000）。
- 19:29:00.489 固件回显；19:29:00.748 收到 `GO XY10=645,1000`（命令被接收）。
- 19:29:00.749 固件通知：`[3348375ms] FAULT=1`、`[3348375ms] STALL M1 flags=0x09 rpm=0 XY10=810,1000`。
- 19:29:00.783 `status`：`INIT=MANUAL STATE=5 FAULT=1 ... MOVING=0`，`XY10=810,1000`（位置未变），`M1=09/0 M2=03/0`。
- 19:29:01.693 实验脚本中止发令：`ABORT fault=1 state=5`；之后只做只读 `status/log` 查询。

## 异常前后 5 秒

- 19:28:55.7–19:29:00.8 的原始行见 `raw.log`（未删改）；关键行见上。
- 异常前最后一次 `status`：19:28:59.561 `FAULT=0 STATE=2 MOVING=0 M1=03/0 M2=03/0`。

## 同一实验中的其它可见异常

- 19:22:44.461 `MOVE_NO_ACK M2; no fault, stillness decides`；
  19:22:45.600 `MOVE_DONE_NO_ACK position reached; 0xFD ack missing`。
  对应 transit `static-r2 xsmall→xlarge 1/7`（19:22:43.591 发令，目标 339,1000），位置到达。
- 495 次 `status` 查询中 1 次未得到完整应答：19:25:02.131（static-r2-ylarge，等待 906 ms 超时）。
- 本次开机（实验前，RESET=reset pin，固件 ms）的日志环：`[16476ms] INIT failed=park`，以及
  `[63446ms]`、`[63506ms]`、`[63806ms]`、`[64226ms]`、`[108866ms]`、`[194126ms]`、`[196646ms]`、
  `[242366ms]`、`[244226ms]` 共 9 条 `POS_FRAME_REJECT`（原始值如 8398726、4219104、-1602214010、
  -2134875936、-2147473530、4204422、8413410）。

## 事后观察（只读）

- 19:29:20.370 `status`：`M1=03/0`（`FAULT` 仍为 1，故障已锁存）。
- 19:32:51.296 `status`：`M1=E3/0`（`0x3A` 状态字又出现 bit5/6/7）。
- 0x3A 位定义（手册 5.5.15，P073–074）：bit0 Ens_TF、bit1 Prf_TF、bit2 Cgi_TF、bit3 Cgp_TF、
  bit4/5 Esi_LF/Esi_RF、bit7 Oac_TF。`0x09` = 使能 + Cgp_TF（堵转保护触发）；
  但命令被接收后约 1 ms 就上报该标志、且位置完全没动，随后同一台又报 `0x03`、之后报 `0xE3`。
- 现有数据无法区分“真实瞬时堵转保护”与“`0x3A` 回包数据位被破坏（固定 0x6B 帧尾不校验数据）”；
  需要原始电机串口帧或 CRC8 复测才能判定。

## 处理

- 按实验指示：停止该组发令，保留异常前后记录，未自动清保护、未重发相对位移。
- 之后为继续实验执行了操作者授权的 `recover`（原地清障，不重新寻边）。
