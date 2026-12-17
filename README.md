# REAL · 第一题六盒分拣

本目录是 DevEBox STM32H743VIT6 的独立 PlatformIO 工程。主控使用当前五点标定、两台相机既有的 I²C 协议和同一套六盒取放逻辑。触摸屏只显示分拣结果并接收 STOP。没有跨批次计数、断电续跑或屏幕调试页。

## 启动

在 VS Code 打开本目录。默认启动时先将 Z 设为 1150 µs，等待驱动器初始化，依次完成 X、Y 寻边、夹爪寻挡、驶向待机点。见到 `INIT READY` 后，串口发送 `omega`。每次运行前清空复检台和夹爪，确认运动路径畅通。

修改 [src/config.h](src/config.h) 开头两行开关并重新编译主控。手动回零模式下，启动时仍会设置 Z 脉宽、初始化驱动器和通信，XY 和夹爪等到 `home` 才寻挡。

| autoHomingOnBoot | autoOmegaAfterHome | 操作 |
|---|---|---|
| true | false | 默认。自动回零，收到 `omega` 才分拣 |
| true | true | 自动回零并运行一批，适合脱机运行 |
| false | false | 先发 `home`，就绪后发 `omega` |
| false | true | 发 `home`，首次初始化成功后自动分拣一批 |

自动启动每次上电只有一次。初始化失败或 STOP 都会取消它。完成一批后可再发 `omega` 开新批，计数自动清零。

**停止**　右上角 STOP 和串口 `stop` 共用软件停止逻辑，取消待执行动作，不自动重新寻边。软件停止依赖主控、串口和驱动器，不能替代硬件断电急停。检查实际持物、Z 高度及路径，清空夹爪和复检台。必要时先发 `z up`，再发 `home`，等待 `INIT READY`，最后发 `omega`。新批从 0 开始，不恢复旧进度。

## 分拣与屏幕

1. 在待机点 (150, 5) 向 Cam1 请求新的托盘目标。用 [src/app/geometry.h](src/app/geometry.h) 将像素中心转换为 mm，按行程限幅。拒绝在待机点附近原地抓取。
2. 抓取后送到复检台 (150, 195)，Z 降至 1250 µs 放件，保持开爪并抬升，退到 (60, 195) 让出视野。
3. Cam2 返回形状和颜色后确定盒号，立即在 REAL 预显货物。复检空台时回查托盘，不记成功。复检持续不稳定或超时，沿用原有 Cam1 类别兜底路径，日志为 `OMEGA FALLBACK`，可能影响分拣准确率。
4. 开爪回台抓取，投放后校准夹爪并回待机点。确认本轮动作完成才更新累计数，屏幕保留最近三行。累计 12 件或托盘连续三次报告空台后结束。每类预计 2 件，超出会告警，仍按识别结果分盒。计数来自执行反馈，不能证明物块已落入盒中。

| 形状 | 红色盒号与中心 mm | 蓝色盒号与中心 mm |
|---|---|---|
| 长方体 | 1 · (150, 5) | 4 · (90, 195) |
| 圆柱 | 2 · (150, 60) | 5 · (24, 195) |
| 五棱柱 | 3 · (150, 130) | 6 · (0, 195) |

`omegaRoutes` 按盒号排列，位置用 0.1 mm。1 号盒与待机点坐标相同。托盘常规预张爪 1450 µs，X 或 Y ≤ 10 mm 时提前到 1350 µs，托盘下探上限 2000 µs，复检抓取上限 1520 µs。夹爪闭合挡块对应 0，常规最大开度 2600 脉冲，复检抓取额外张开 400 脉冲，受总行程限制。

![屏幕示例](ui/preview.png)

## 代码结构

主控分为 `common`、`drivers`、`app`、`logic` 四层；比赛状态机、主循环和设备接线在
[src/main.cpp](src/main.cpp)，唯一参数入口是 [src/config.h](src/config.h)。装配、
接口与异常恢复说明见：

- [软件架构说明](docs/软件架构/软件架构说明.md)
- [模块接口说明](docs/软件架构/模块接口说明.md)
- [比赛流程与异常恢复](docs/软件架构/比赛流程与异常恢复.md)

## 串口

USB CDC，115200，回车发送。参数覆盖仅在本次运行有效。动作执行中不接受新的运动命令。状态行的 `XY10` 为 0.1 mm，`PIXEL10` 为 0.1 像素，`Z_US` 为舵机指令脉宽，`GRIP_NET` 为相对基准脉冲数。

| 命令 | 用途 |
|---|---|
| `help`、`params`、`status`、`log` | 帮助、参数、状态、近期事件 |
| `watch 1000`、`watch off` | 主循环周期上报，间隔 200 至 10000 ms。同步动作中以过程日志为主 |
| `home`、`omega`、`omega once` | 完整回零、整批、单件 |
| `omega status`、`omega clear` | 当前阶段和各盒计数、空闲时清屏清计数 |
| `stop`、`recover` | 软件停止、原地请求清除驱动故障。清故障不解除 STOP |
| `camera request`、`camera inspect`、`camera status` | 分别单次读取 Cam1、Cam2 或查看通信，不带运动 |
| `go 50 50`、`step 0.1`、`x+`、`x-`、`y+`、`y-` | mm 绝对定位与点动，步长 0.1、1、5 mm |
| `z up`、`z 1250` | 抬起或直接指定脉宽。手动指定不执行探底流程 |
| `grip base`、`grip base probe`、`grip limits` | 空爪寻挡、附带电流统计、查看限位 |
| `grip base N`、`grip max N` | 寻挡后从闭合点张开 N 脉冲作为基准、设置相对基准的最大开度 |
| `grip move 100`、`grip goto 0` | 相对点动，正开负合且单步不超过 400 脉冲，或指定相对基准的目标 |
| `xy current N`、`grip current N`、`grip hold N` | 运行、收紧和保持电流，单位 mA，0 恢复配置。须按电机和供电能力设定 |
| `brightness N` | 空闲灯带亮度 0 到 255。相机补光和夹持指示由流程接管 |

主控检查停稳和驱动反馈，符合条件才原地清故障、重试。自动恢复不重新寻边。位置失信、松爪未确认、复检台仍有目标等情况会输出 `OMEGA PAUSED reason=...`。先核对现场，避免误投。不要用 `omega clear` 代替处理故障。

## 构建和核对

- 主控在本目录运行 `pio run -e one_click`。产物为 `.pio/build/one_click/firmware.bin`。原有 Type-C 自动 DFU 上传入口保留，使用前退出占用串口的程序。上传会重启并按两个开关执行。
- 屏幕用 UI_Editor-III V2.00 打开 [ui/REAL.uiprj](ui/REAL.uiprj)，编译后单独更新屏幕 Flash。主控固件与屏幕工程需配套使用。不要沿用旧多页屏幕包。修改图标时在本机运行 `python ui/make_ui.py`，依赖 Pillow、PyMuPDF 和 Windows 字体。
- REAL 的 12 个图标地址为 `0x0140..0x014B`，每行依次为序号、名称、图示、累计数。0 显示空白，名称和图示索引 1 至 6 与盒号一致。唯一按键码 `0x000D`。界面图片是示例，启动时表格为空。
- 电脑模拟在 PowerShell 执行下方命令。需要 g++、同级 MaixCam 工程下的 Double_Check3 和本机训练虚拟环境。模拟覆盖启动开关、STOP 帧、表格滚动、双相机通信、六盒投放与异常分支，不连接串口。

```powershell
& ..\..\MaixCam\Double_Check2\tools\.venv-train\Scripts\python.exe -B tool/omega_test/verify.py
```
