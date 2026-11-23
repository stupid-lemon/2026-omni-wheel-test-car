---
name: rmcb
description: 通过 OpenOCD、ST-Link 与 GDB 连接 RMCB 开发板，执行固件烧录校验、调试、复位与连接诊断。
---

# RMCB 板卡操作

## 确认目标

按用户要求区分连接、写入、复位和停核。先确认目标板、探针、固件路径及操作结束时所需的运行状态。检查 [OpenOCD 配置](../../../openocd.cfg) 及其引用的脚本，确认接口、速度、复位方式和自动执行的动作。镜像与符号须对应本次目标构建。[构建说明](../../../Framework/docs/build.md)

用用户指定的 OpenOCD，其次查 OPENOCD 环境变量和 PATH。使用 `Get-Command openocd` 和版本输出核对安装。缺搜索路径时给该安装指定匹配的脚本目录。后台服务绑定本机，用隐藏窗口启动并记录 PID 与日志。

## 烧录并运行

在用户要求写入并运行、且已确认 Debug 镜像时，从仓库根目录执行：

```powershell
openocd -f openocd.cfg -c "program {build/Debug/RMCB.elf} verify reset exit"
```

烧录后需停核时省去 reset。ELF 与 HEX 自带装载地址；BIN 的写入地址须从链接配置确认。检查退出码和校验输出，区分写入结果与板上功能观测。普通写入失败先查连接、镜像及占用，纠正明确原因后最多重试一次。全片擦除、解锁与 option bytes 变更均需独立操作范围。

## 调试与结束

获准调试后启动本地 OpenOCD 服务，并用匹配的 ELF 打开 arm-none-eabi-gdb。以服务日志确认 GDB 端口；默认连接命令为 `target extended-remote 127.0.0.1:3333`。停核前检查[板载输出](../../../Framework/docs/hardware_resources.md#停核与故障输出)。使用 monitor halt、info registers 和 bt 查看现场；reset halt 会重置现场，load 会重新写入镜像，仅按相应请求使用。

多探针时按序列号选择。连接失败先查供电、驱动、占用和 SWD 接线，可临时降低适配器速度。端口冲突时查明监听进程，复用已确认的会话或更换自己的端口。仅清理本次启动的进程，按约定恢复运行或保持停核。报告使用的镜像、校验或调试证据、目标最终状态及遗留问题。
