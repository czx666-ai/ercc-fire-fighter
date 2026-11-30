# ERCC Fire Fighter

基于 AT89S52 的比赛灭火小车项目。两台车各有一套自动路线固件，使用超声测距、MPU6050 航向估计和火焰传感器完成避让、对准及风机灭火。另附连续旋转舵机的标定固件和 Windows 串口上位机。

新电脑可下载 [Windows 一键安装包](https://github.com/czx666-ai/ercc-fire-fighter/releases/tag/windows-tools-v2)，解压后双击 `setup-windows.cmd`。包内附 ProgISP、Zadig、比赛规则和烧录资料。参见 [安装与烧录](docs/windows-setup.md) 或 [Agent 接手说明](AGENTS.md)。

| 模块 | 内容 | 使用说明 |
| --- | --- | --- |
| 4 火路线（S3） | 火号 1、2、3、9，支持按火号构建，并提供纯路线和串口诊断模式 | [路线与构建](4火路线/README.md) · [硬件](4火路线/README.hardware.md) |
| 5 火路线（S2） | 火号 4、5、6、7、8，含路线生成脚本和回归测试 | [路线与构建](5火路线/README.md) · [硬件](5火路线/README-hardware.md) |
| 舵机调试 | 两台车的标定固件、Windows 上位机和源码 | [大哥](舵机调试/大哥/README.md) · [二哥](舵机调试/二哥/README.md) |

各目录提供可烧录的 Intel HEX。重建固件需要 Python 3、SDCC 和 `packihx`，路线和标定回归测试另需 GCC。重建 Windows 上位机使用 .NET Framework 4.x 自带的 C# 编译器。

首次上电前按对应硬件文档确认接线、舵机中位和风机状态。比赛固件可在上电后自动出发，路线和补偿参数需结合场地与实车标定。

## 许可证

[MIT](LICENSE)。
