# ERCC Fire Fighter

适用目标为 AT89S52、11.0592 MHz、12T，程序空间为 8 KB。软件构建和测试可以脱离实车运行。烧录前需要操作者确认物理下载器、目标小车和固件文件。

## Windows 环境

在仓库根目录使用 PowerShell。首次安装用 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\setup-windows.ps1`。安装完成后，在进行构建的 PowerShell 会话内运行 `.\setup-windows.ps1 -Check` 以校验工具并刷新该会话的 PATH。若当前执行策略限制脚本，参考 [Windows 安装与烧录](docs/windows-setup.md) 中的同进程调用示例。

完整 Windows 安装包的 `docs/pdf/` 提供比赛规则、赛场图和 ProgISP 烧录资料。核对起点、火号和赛场尺寸时，查看比赛规则第 3 页的场地图。

## 构建和回归

进入对应目录执行命令。开始前确认用户要处理哪台车和哪些火号。

| 目录 | 用途 | 构建和检查 |
| --- | --- | --- |
| `4火路线` | S3，火号 1、2、3、9 | `python build.py` 生成全路线。用 `python build.py 19 --output-dir ../build/s3` 生成指定火号版。 |
| `5火路线` | S2，火号 4、5、6、7、8 | `python test_route.py` 跑回归，`python build.py` 编译当前路线。用 `python route.py 458` 生成指定火号版，会更新 `src/route.inc` 和目录内的 HEX。 |
| `舵机调试/大哥` | S3 舵机标定 | `python build.py`、`python test.py`。运行 `build-exe.ps1` 生成 `dage.exe`。 |
| `舵机调试/二哥` | S2 舵机标定 | `python build.py`、`python test.py`。运行 `build-exe.ps1` 生成 `erge.exe`。 |

构建或换档后记录 HEX 文件名、所选火号和验证结果。HEX 写入、芯片擦除和 USB 驱动绑定是硬件操作，按 [烧录步骤](docs/windows-setup.md#首次烧录) 核对后进行。
