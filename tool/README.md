# MaixCam2 与 CoreXY 坐标标定台（release 版）

双击同目录的 `标定台.cmd`，或在 `release` 工程目录运行 `python tool\coord_gui.py`。Python 3.12 环境需安装 Tkinter、Pillow、NumPy、pyserial，缺包时用 `python -m pip install pillow numpy pyserial`。

本工具直接使用 release 的主控映射：

- `src/config.h` 的 `cam1OriginU` / `cam1OriginV` 与 `cam1Plane[3][2]`（Cam1 棋盘格单应，右下内角点为原点）；
- `src/config.h` 的 `defaultXMaxTenths` / `defaultYMaxTenths`（行程上限）；
- `src/config.h` 的 `servoStartUs`、`servoUpLimitUs`、`zProbeMaxUs`、`gripClosedNetPulses`、`gripOpenNetPulses`（Z / 夹爪边界）。

工具里不会另存一份映射系数。

## 同一帧标多个物块

1. 关闭占用主控串口的 PlatformIO Monitor。右侧选择 STM32 的 COM 口，点「打开串口」。唯一的 `0483:5740` 会预选，连接后用 115200 8N1 轮询 `status`。连接、取图、选点和记录都不会下发运动命令。
2. 固定 Cam1 和物块，避开夹爪遮挡后点「相机取图」，或打开同名 JSON 配套的照片。点「物体标定」后单击检测框取中心，框重叠时取面积较小的框。点空白处或 Shift + 单击可手动指定原图像素。下方可看检测框、颜色、形状和置信度。
3. 先抬高 Z。可以输入 X、Y 后点「前往 mm」粗定位，再选 5、1 或 0.1 mm 点动。串口打开后勾选停止按钮下的「启用键盘控制」。← 为 X+，→ 为 X−，↑ 为 Y+，↓ 为 Y−。单次按下走一步，忙时不排队。
4. Z 轴可按 10、20、50 µs 调整，也可直接抬至顶（`servoStartUs`）。夹爪可按 100、200、400 脉冲张开或收拢（范围 `gripClosedNetPulses`..`gripOpenNetPulses`）。界面显示主控的舵机脉宽和夹爪净脉冲。Z 高于 `servoUpLimitUs` 时主控拒绝 XY 点动；夹爪夹着工件（`HOLD=1`）时主控拒绝点动，工具也会锁住按钮。
5. 夹爪中心对准后点「记录实测 XY」。工具会重新请求完整状态，检查已回零（`CAL=1`）、无故障、`STATE=2`、两轴静止（`MOVING=0`、rpm=0），并且夹爪未夹持工件。可在 Z 降低且机构静止时记录。图下方的映射估计值只用于参考。也可点「手动输入」录入独立测量值。
6. 抬高 Z 后再对准下一个物块。同一张图可反复取点，已记录的中心显示绿色编号。物块移位后请重新取图。尽量覆盖平台中央和周边，保留几个分散的独立点检查误差。

键盘控制默认关闭，断开串口后取消勾选。开启后在主窗口的图像、日志、标签页和样本列表内均可使用。逗号和句号分别抬高和降低 Z，左、右方括号分别张开和收拢夹爪，也可以用加号和减号。编辑目标坐标时按 Enter 返回键盘控制，前往目标仍需点击「前往 mm」。弹窗和其他程序内不响应点动。

主窗口的 Esc 或红色按钮发送 `stop`。软件停止依赖串口和固件响应，关闭串口不会停止已经下发的运动。标定期间请避免同时在触控屏或其他程序上发起动作。

## release 主控状态格式

`status` 返回四行：

```
INIT=READY STATE=2 FAULT=0 HOME_STAGE=0 STEP=... MOVING=0 CAL=1 RESET=...
XY10=...,... Z_US=... GRIP_NET=... BASE_OK=1 HOLD=0 GRIP_mA=... GRIP_FLAGS=..
M1=flags/rpm M2=flags/rpm (flags/rpm) UI_RX=... TOUCH=... BAD_CRC=...
OMEGA state=IDLE scan=... placed=...
```

工具据此判断：`INIT=STOPPED`、回零中、`FAULT`、`OMEGA` 非 IDLE/DONE/PAUSED、`HOME_STAGE`、`CAL`、`STATE`、电机 rpm、`HOLD=1` 时都会给出原因并锁住动作；`Z_US > servoUpLimitUs` 时锁住 XY（Z 与夹爪仍可动）。release 的 `status` 没有 `READY_FOR_XY` / `Z_MAX_US` / `XY_MM`，这些由工具从上述字段与 `src/config.h` 得到。

## 标定数据

每次成功保存都会更新 `session.json` 和 `samples.csv`。每次启动生成新的 `batch`，历史样本保留。CSV 前七列兼容旧格式。按 `kind=sample`、`batch` 和 `measurement=serial` 可提取本批主控实测数据。像素为原图的 u、v，机械单位为 mm。新记录包含帧路径、分辨率、对象索引、框、置信度、时间、端口、Z 和夹爪数据。`frames/` 内的图像和同名 JSON 按内容归档，删除样本保留原图。Excel 占用 CSV 时请关闭它再导出。

主控映射只有 `src/config.h` 里的棋盘格单应一份；工具按同一公式（`geometry.cpp`：`du=u-cam1OriginU`、`dv=v-cam1OriginV`、`d=1+H20·du+H21·dv`）计算，不改源码、不烧主控。窗口里的候选拟合仍是仿射（`fit_affine`），仅供对照和看残差；任一机械坐标为 0 的点仍保存但不参与拟合。更换相机位置或分辨率后请按批次单独处理。

在 `release` 工程目录运行 `python tool\test_coord_gui.py -v` 可离线测试，测试使用模拟串口、模拟相机和临时目录。

## 菜单

| 菜单 | 做什么 |
| --- | --- |
| 相机 → 从相机获取照片 | `POST /capture` → 等这一帧的 `/capture.json` → 取 `/frame.jpg`，存到 `tool/captures/latest.jpg` + `latest.json` |
| 相机 → 从相机获取照片并另存… | 同上，取完再问你存到哪 |
| 相机 → 相机状态 /status | 看一眼实时状态（只读） |
| 相机 → 检查相机网络 | 查 8765 / 22 两个端口和本机 IPv4，直接说清是“网卡不在 / 诊断口没起 / 都在” |
| 照片 → 打开本地照片… | 打开已有图片；同名 `.json` 存在就一起读进来 |
| 标定 → 标定平台四角 | 依次点 左上 / 右上 / 右下 / 左下；可拖动、可撤销、可清除 |
| 标定 → 为四角输入机械坐标… | 给四个角填实测 X/Y。**不填就只是 ROI，不进拟合** |
| 标定 → 标定物体坐标 | 点检测框（或空白处手动取点）→ 记录实测 XY 或手动输入 |
| 查询 → 点击查询坐标（开关） | 点图任意位置：像素、主控映射原始坐标、钳制后坐标、是否越界。只预览 |
| 帮助 → 字号 | 增大 / 减小 / 设置…（9..30）/ 恢复默认；默认 12，存在 `session.json`，下次打开还是它 |
| 查方程 → 查看映射方程 | 当前主控映射（config.h 单应）/ 候选仿射方程 / 每条样本的 ΔX ΔY / 最大残差 |
| 方程 → 重新读取 config.h 标定 | 改完 config.h 不用关程序 |

打开程序只枚举可用端口并恢复会话：不取图、不算方程、不开串口。上次的会话（照片、四角、样本）会自动恢复。

## 关键约定

- **主控映射只有一份**：工具直接读 `src/config.h` 的 `cam1OriginU` / `cam1OriginV` / `cam1Plane`，行程上限读 `defaultXMaxTenths` / `defaultYMaxTenths`，Z / 夹爪边界读 `servoStartUs` / `servoUpLimitUs` / `zProbeMaxUs` / `gripClosedNetPulses` / `gripOpenNetPulses`。源码里没有的系数，工具里也不会出现。
- **候选方程只是候选**：仿射最小二乘拟合结果只显示在窗口里，不会写回源码、不会烧主控。
- **图和识别数据必须同帧**：相机端 `debug_server.py` 有 `GET /capture.json`，它和 `/frame.jpg` 用同一个 `capture_id` 配对（jpg 的响应头带 `X-Capture-Id`）。`/status` 是实时的，**不能**拿来配已经落盘的图。
- 图片按窗口缩放显示，点击坐标会换算回**原图像素**再参与计算。

## 相机端要先更新

`GET /capture.json` 和 `X-Capture-Id` 在
`MaixCam/Pick_Up/02_应用源码_maixcam2_app/debug_server.py` 里。
设备上还跑着旧版本时，取图会停在“8 秒没有新的 capture_id”，工具会明确提示这一点。
重新部署相机应用（或只把 `main.py` + `debug_server.py` 传上去）后即可。

## 文件

| 路径 | 内容 |
| --- | --- |
| `tool/captures/latest.jpg` / `.json` | 最近一次取图 + 同帧识别数据（含被过滤的检测框） |
| `tool/session.json` | 四角、四角的机械坐标、所有样本、当前照片路径 |
| `tool/coord_gui.py` | 主界面，配合 `corexy_panel.py` 和 `corexy_link.py` |
| `tool/corexy_link.py` | release 串口 `status` 解析与命令通道（读 `src/config.h` 的 Z 边界） |
| `tool/corexy_panel.py` | 点动 / Z / 夹爪面板，边界读 `src/config.h` |
| `tool/test_coord_gui.py` | 离线测试（模拟串口、模拟相机、临时目录） |

样本的 `x/y` 是你输入（或确认）的**实测**机械坐标，单位 mm；`u/v` 是原图像素。
