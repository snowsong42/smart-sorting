# STM32H743VI：VS Code 开发与首次烧录

适用实物：DevEBox `STM32H7XX_M Ver:30 SN:2025`，芯片 `STM32H743VIT6`。最小测试工程位于 [`../test/blink`](../test/blink/README.md)。

## 本机环境

| 项目 | 位置或配置 |
| --- | --- |
| VS Code | `D:\coding\VSCode` |
| VS Code Profile | `PlatformIO`；已安装 `platformio.platformio-ide`、`ms-vscode.cpptools` |
| PlatformIO Core 可执行文件 | `C:\Users\snowsong\.platformio\penv\Scripts\platformio.exe` |
| STM32 平台与软件包 | `D:\EE\project\stm32h750\tools\platformio\`，由测试项目的 `platformio.ini` 指定 |
| 板型、框架 | `devebox_h743vitx`、`stm32cube` |
| 当前下载配置 | USB DFU |

`devebox_h743vitx` 对应 H743VIT6。芯片片内 Flash 为 2 MB，项目不会使用 H750 的链接脚本。核心板没有板载 ST-Link；[PlatformIO 板型说明](https://docs.platformio.org/en/latest/boards/ststm32/devebox_h743vitx.html)虽以 ST-Link 为默认上传方式，本项目已在 Ver:30 实物上验证 Type-C USB DFU。

## 在 VS Code 中打开并编译

1. 打开 VS Code 的 `PlatformIO` Profile；也可在 PowerShell 中执行：

   ```powershell
   code --profile PlatformIO 'D:\EE\project\stm32h750\test\blink'
   ```

2. 确认 VS Code 打开的**文件夹**是 `D:\EE\project\stm32h750\test\blink`，根目录可见 `platformio.ini`。
3. 点击底栏的 PlatformIO **Build**（对勾），首次会下载 STM32 平台、HAL、ARM 编译器和 OpenOCD，最终应显示 `SUCCESS`。
4. 命令行等效操作：

   ```powershell
   Set-Location 'D:\EE\project\stm32h750\test\blink'
   platformio run
   ```

项目的 `platformio.ini` 把平台、包和下载缓存留在 `D:\EE`。首次下载需要网络；若当前网络必须经过本地 7897 代理，可在**启动 VS Code 前**的 PowerShell 会话设置 `$env:HTTP_PROXY` 和 `$env:HTTPS_PROXY` 为 `http://127.0.0.1:7897`，再从该会话启动 VS Code。已有 VS Code 进程可能复用旧环境，届时先关闭全部窗口。

2026-11-18 本机已完成编译、USB DFU 上传、片内 Flash 读回核对及 D2 实物闪烁验证。PlatformIO ST STM32 平台 20.0.0、STM32CubeH7 包 1.13.0、ARM 编译器与 `dfu-util` 位于项目 `tools/platformio`。固件链接地址为 `0x08000000`。

## USB DFU 与烧录

1. Type-C 接电脑，用临时导线把 J1 的 `BT0` 接 `3V3`，按一下 `RST`；松开 `RST` 后可移走临时线。`BT0` 只需在复位时保持高电平。注意旁边有 `GND`。
2. Windows 中确认出现 ST 的 DFU 设备，USB ID 为 `0483:DF11`。当前电脑另有摄像头 DFU `174F:246F`，与本板无关。首次使用 `dfu-util` 时，在 Zadig 中选中 `0483:DF11`，目标驱动选 **WinUSB** 并安装；USB Serial (CDC) 会导致 `LIBUSB_ERROR_NOT_SUPPORTED`。已验证的 Zadig 2.8 位于 `D:\EE\project\stm32h750\tools\zadig-2.8.exe`。
3. 在 VS Code 点击 PlatformIO **Upload**（右箭头），或在工程目录执行：

   ```powershell
   platformio run --target upload
   ```

4. 看到 `SUCCESS` 后拔下 Type-C，确认 `BT0` 与 `3V3` 已分开，再插回 USB 并按 `RST`。实物 D1 电源灯常亮，D2 由 PA1 控制，约每 500 ms 切换亮灭。

本项目自定义 DFU 上传命令省略 `:leave`：该请求曾在写入成功后返回错误，导致 PlatformIO 显示失败。当前命令已获得 `SUCCESS`，并通过 2948 字节读回核对。`platformio.ini` 另有 `devebox_h743vitx_stlink` 环境，未来接外部 ST-Link 时执行 `platformio run -e devebox_h743vitx_stlink --target upload`。J1 的 `DIO→SWDIO`、`CLK→SWCLK`、`GND→GND`，开发板同时供电。

## Type-C 下载的适用条件

ST 的 [AN2606](../../ref/chip/AN2606_STM32_system_memory_boot_mode.pdf)列明 STM32H74x/75x ROM 启动器支持 USB DFU，使用 MCU 的 PA11/PA12。Ver:30 实物已通过 Type-C 识别为 `0483:DF11` 并完成写入，因此这一路 USB DFU 功能已验证。
