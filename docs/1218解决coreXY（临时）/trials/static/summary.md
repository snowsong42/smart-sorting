# 静止组结果（固定 0x6B）

- 时间：2026-12-18 19:14–19:17（attempt1，部分）、19:18–19:29（attempt2）、19:34–19:35（recover 后补测）。
- 方法：5 个点位（中心 81,100；X 小端 15,100；X 大端 147,100；Y 小端 81,15；Y 大端 81,185），
  每点每轮 20 s，共 3 轮（每轮点位顺序轮换起点），汇总见 `static-summary.csv`，逐样本见 `static.csv` / `samples.csv`。
  每 20 s 窗口内约 11 次 `status`（约 1.9 s 一次，等待完整应答）。

## 汇总（attempt2 + recover 后补测；完整 3 轮）

| 点位 | 样本 | 完整应答 | 缺应答 | X10 范围 | Y10 范围 | 非零转速 | 故障 | STATE |
| --- | ---: | ---: | ---: | --- | --- | ---: | ---: | --- |
| center 81,100 | 33 | 33 | 0 | 810..810 | 1000..1000 | 0 | 0 | 全部 2 |
| xsmall 15,100 | 33 | 33 | 0 | 150..150 | 1000..1000 | 0 | 0 | 全部 2 |
| xlarge 147,100 | 33 | 33 | 0 | 1470..1470 | 1000..1000 | 0 | 0 | 全部 2 |
| ysmall 81,15 | 33 | 33 | 0 | 810..810 | 150..150 | 0 | 0 | 全部 2 |
| ylarge 81,185 | 33 | 32 | 1 | 810..810 | 1850..1850 | 0 | 0 | 全部 2 |

- 合计 165 个样本，164 个完整应答，1 个未得应答（19:25:02.131，ylarge，等 906 ms 超时；同一时段其它样本正常，`FAULT=0`）。
- 全部完整样本：`INIT=MANUAL STATE=2 FAULT=0 MOVING=0 CAL=1`，`M1=03/0 M2=03/0`，坐标无漂移（每点 33 个样本完全相同）。
- 换点 transit（≤20 mm/轴短段）：attempt2+补测共 85 段全部到位，耗时中位 2890 ms、最大 3843 ms；无故障。

## 不计入的三次异常 / 中止

- **19:17:08 attempt1 中止**：脚本 `go` 应答等待仅 250 ms，而固件 `go` 可能先等 UART 静默/驱动空闲（可达 ~800 ms），
  实际移动已执行（到达 1206,660）；这是脚本问题，不是设备事件。该 attempt1 的 33 个样本（round1 center/xsmall/xlarge）保留在 `static.csv`。
- **19:22:44 `MOVE_NO_ACK M2` → 19:22:45 `MOVE_DONE_NO_ACK position reached`**：transit static-r2 xsmall→xlarge 1/7，位置到达。
- **19:29:00 `FAULT=1 STALL M1 flags=0x09`**（transit static-r3 center→xsmall 1/5）：位置未变，STATE=5，静态组中止。
  记录见 `first-anomaly.md` / `fault-status-log.txt` / `raw-fault-snapshot-1929.log`。
  之后操作者授权 `recover`：第 1 次超时（`ERR recover timeout`），第 2 次成功（`RECOVERED; axes stationary`，FAULT=0, STATE=2）；
  然后补完 round3 xsmall（11 个样本，全部完整应答）。

## 说明

- 静止组期间没有观察到非零转速样本或故障样本；故障发生在**换点 transit** 段。
- 采集期间出现的 `MOVE_NO_ACK` / `STALL M1` / 启动阶段的 `POS_FRAME_REJECT` 集中记录在 `../README.md` 的异常表。
