# Windows 一键安装与烧录

需要 x64 Windows 10 或 11、网络和 Microsoft WinGet。首次安装可能出现 Windows 管理员授权弹窗。WinGet 缺失时，先安装微软的 [App Installer](https://aka.ms/getwinget)。

1. 从 [Windows 工具包发布页](https://github.com/czx666-ai/ercc-fire-fighter/releases/tag/windows-tools-v2) 下载 `ercc-fire-fighter-windows.zip`，完整解压后双击 `setup-windows.cmd`。已经克隆仓库时，可直接从仓库根目录运行同一个入口，烧录工具包会自动下载。
2. 等待显示 `Ready`。安装会检测并使用已有的 Git、Python 3.10+、SDCC 4.3.0、PackIHX 和 GCC，补上缺失的工具。没有 GCC 时通过 MSYS2 安装 UCRT64 GCC。Windows 上位机使用系统 .NET Framework 4.x 的 C# 编译器。
3. 用新终端打开工程。Agent 从根目录的 [AGENTS.md](../AGENTS.md) 接手。ProgISP 和 Zadig 路径会写到终端输出，默认目录为 `%LOCALAPPDATA%\ERCC-Fire-Fighter\burn-tools-v1`。

在 PowerShell 里也可以直接运行安装命令。若需在当前 Agent 会话校验并刷新 PATH，可以只为该 PowerShell 进程设置执行策略，再运行检查。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\setup-windows.ps1

Set-ExecutionPolicy -Scope Process Bypass
.\setup-windows.ps1 -Check
```

`-BurnToolsOnly` 仅准备烧录工具。若访问 SourceForge 失败，可从 [SDCC 4.3.0 官方文件页](https://sourceforge.net/projects/sdcc/files/sdcc-win64/4.3.0/) 获取同版 x64 安装器，再用 `-SdccInstaller '路径\sdcc-4.3.0-x64-setup.exe'` 重试。下载包和 SDCC 安装器均会校验 SHA-256。

## 首次烧录

1. 先断电核对目标小车的 ISP 接线，架空车轮，并按需要断开风机电源。参见 [S3 接线](../4火路线/第二辆灭火小车硬件说明书.md) 或 [S2 接线](../5火路线/README-hardware.md)。
2. USB 下载器插入电脑后，先看 ProgISP 能否识别。需要更换驱动时，再打开 `zadig-2.9.exe`。可用设备管理器对比拔插前后，核对下载器名称和硬件 ID，再按下载器说明选择与 ProgISP 兼容的驱动类型。灯亮但软件不识别时，先核对当前 Windows 驱动与下载器型号。 [Zadig 官方操作指南](https://github.com/pbatard/libwdi/wiki/Zadig)
3. 从 `progisp1.72` 目录启动 `progisp.exe`。在芯片列表选 **AT89S52**，读取芯片签名，预期为 `1E 52 06`。签名不符或无法读出时，先排查供电、共地、复位及 SCK 与火焰模块的共脚。
4. 手动选中当前任务的 HEX，用 **Load Flash** 载入。检查工程名、火号和文件路径，使用擦除、写入 Flash、校验 Flash 所需选项。烧录完成后看校验结果。保持熔丝位和锁定位选项关闭，除非目标硬件明确要求改动。

## 工具来源

完整安装包的 `docs/pdf/` 集中收录第 16 届中国教育机器人大赛「机器人智能消防」规则，以及 ProgISP 使用说明书和 ISP 编程模式排查资料。比赛规则第 3 页有赛场图。

ProgISP 使用含原许可和说明书的完整 1.72 发行包。首次使用时重新选工程和 HEX，以免沿用发行包里的历史设置。 [ProgISP 发行包镜像](https://w.electrodragon.com/w/File:Progisp1.72.zip)

Zadig 2.9 随包附对应上游源码和许可证。打包的烧录工具保持各自的许可证，详见包内 `THIRD-PARTY.md`。 [Zadig 官方发布页](https://zadig.akeo.ie/)
