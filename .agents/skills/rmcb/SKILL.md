---
name: rmcb
description: 使用 OpenOCD 连接 STM32/ST-Link，完成固件烧录与校验、GDB 调试、复位及连接排障；采集 SEGGER RTT 日志，连接 VOFA+ JustFloat 遥测或保存 RTT 二进制帧。适用于开发板连接与采集请求，不替代 CubeMX 代码生成或普通固件开发。
---

# RMCB 开发板连接与采集

根据用户请求选择连接、烧录、调试、日志或 VOFA+ 遥测路径。创建配置、解释命令不等于获准操作开发板；用户明确要求烧录、复位或调试时，在该范围内执行，无需重复确认。采集日志或遥测不隐含烧录、复位或停核授权。

## 先确定环境

- 读取当前项目 AGENTS.md、已有 OpenOCD 配置、构建说明及实际产物。确认芯片、探针、传输方式、镜像和所需最终运行状态，不把下面的 RMCB 示例套到其他板卡。
- Windows 使用 PowerShell；通过 `Get-Command openocd` 和 `openocd --version` 确认程序。用户指定路径优先，其次环境变量 OPENOCD，再查 PATH；路径含空格时用调用运算符 `&`。仅在脚本搜索失败时为该安装指定匹配的 `-s` 目录。
- 检查配置及其 source 文件是否含自动 reset、halt、program 等动作，特别是采集请求。探针被占用时识别所属会话；不按进程名批量终止 OpenOCD/GDB。
- 长期服务只监听本机。记录自己启动的进程及日志路径，结束时只清理该进程；使用隐藏窗口启动后台服务。一次性命令设置合理超时，保留失败日志。

## RMCB 项目上下文

当前参考项目为 STM32F407IGH6 + ST-Link/SWD。仓库根目录 `openocd.cfg` 已使用 `interface/stlink.cfg`、`target/stm32f4x.cfg`、4000 kHz、`reset_config none` 与 `cortex_m reset_config sysresetreq`。优先复用；未确认 NRST 接线前不改为硬件复位。此处是项目上下文，使用前仍以实际文件为准。

Debug 预设通常生成 `build/Debug/RMCB.elf`，先确认文件存在及构建来源。需要新构建时使用项目构建说明；不要仅凭旧 ELF 存在就宣称它包含当前修改。

## 烧录与校验

用户要求烧录并运行时，从项目根目录执行以下示例；确认 ELF 路径后再运行：

```powershell
openocd -f openocd.cfg -c "program {build/Debug/RMCB.elf} verify reset exit"
```

`program` 会初始化、复位停核、擦除涉及的 Flash 区域并写入；`verify` 校验，`reset` 请求运行，`exit` 结束服务。需要烧录后停核时省略 `reset`。ELF/HEX 使用文件内地址；BIN 没有地址信息，必须先从链接脚本或构建说明确认装载地址，再提供地址参数。不能对 ELF 盲加 `0x08000000` 偏移。OpenOCD 命令中的文件路径使用 Tcl 花括号与正斜杠，避免 Windows 路径空格和反斜杠转义问题。

检查进程退出码和校验日志；校验失败不能报烧录成功。不自动扩大为全片擦除、解除读保护、修改 option bytes 或 bootloader。普通写入失败后先诊断，修正明确原因后最多重试一次；继续失败则保留证据并停止写入。

## GDB 调试

在获准停核调试后，先启动 OpenOCD 服务（需要自定义端口时同步修改 GDB 端口）：

```powershell
openocd -f openocd.cfg -c "bindto 127.0.0.1"
arm-none-eabi-gdb build/Debug/RMCB.elf
```

在 GDB 中连接并查看：

```gdb
target extended-remote 127.0.0.1:3333
monitor halt
info registers
bt
```

默认 GDB/Telnet/Tcl 端口通常是 3333/4444/6666，以启动日志为准。连接本身也可能影响运行状态；调试前说明停核影响。只在用户要求从复位开始调试时执行 `monitor reset halt`，只在获准下载镜像时执行 `load`。运行中读取 RAM/外设可能不一致，某些外设寄存器读取会清标志；优先读取明确需要的数据。结束前按任务约定恢复运行或保留停核，并报告实际状态；不要无条件 reset。

## RTT 日志

采集 RTT 时读取 [RTT 采集说明](references/rtt-capture.md)，使用本技能 `scripts/capture_rtt.ps1`（Windows）或 `scripts/capture_rtt.sh`（Git Bash），以目标项目根目录为工作目录。脚本默认采集 10 秒，将原始字节同时输出到终端和 `log/rtt.txt`；持续采集必须显式使用 `--continuous`。不构建、不烧录、不复位，配置文件也必须满足此约束。

脚本自行启动并清理 OpenOCD 子进程；只连接成功不代表收到日志，报告实际字节、时长与失败情况。输出默认会覆盖已有文件，需要保留时使用其他文件名或 `--append`。具体参数、RAM 搜索范围与故障诊断见上述说明。

## VOFA+ 遥测

连接 VOFA+、采集波形或检查 JustFloat 帧时，读取 [VOFA+ 连接与采集](references/vofa.md)。项目使用 RTT 上行通道 1 传输二进制遥测，通道 0 保留给 debug 日志；不要将遥测作为文本日志处理。

实时显示复用 `Framework/tools/openocd/vofa.cfg`，VOFA+ 以 TCP 客户端连接 `127.0.0.1:19022`，协议为 JustFloat。该服务占用探针期间，不再启动内置采集脚本；需要同时读取日志时连接同一服务的 `19021`。离线采集则使用内置脚本的 `--channel 1`，保存为 `log/vofa.bin`。固件接入和当前通道布局以项目 `docs/vofa.md`、`Framework/Inc/debug/vofa.h` 及实际发送代码为准。

## 连接故障与结果

- 探针打开失败：检查供电、USB、驱动、探针序列号及会话占用。多探针时明确目标，使用该版本支持的序列号选择命令。
- SWD 连接不稳：检查接线和目标电压，可临时覆盖 `adapter speed 1000` 后做一次连接尝试。不要为了排障直接修改仓库配置。
- 复位失败：检查 NRST 接线和复位配置；未接 NRST 时优先保留已有软件复位方案。无法连接时不自动升级为解锁或擦除。
- 端口冲突：识别监听者，给自己的服务换端口或复用已确认属于本任务的会话。

报告所用配置/镜像、执行结果、证据或日志路径、目标最终状态及未解决问题。构建通过、写入校验通过和观测到功能行为分别陈述；未经上板不能宣称功能正常。技能维护本身不需要连接板卡测试。

命令存在版本差异时查安装包帮助及官方文档：[烧录](https://openocd.org/doc/html/Flash-Programming.html)、[GDB](https://openocd.org/doc-release/html/GDB-and-OpenOCD.html)。以本机支持的命令为准。
