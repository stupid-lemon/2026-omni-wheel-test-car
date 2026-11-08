# VOFA+ 主机连接

固件接口/帧格式见 [vofa.h](../Framework/Inc/debug/vofa.h)。当前分支不初始化遥测；电机示例及通道布局见 `example/speed-loop`、`example/position-follow` 分支中的 `docs/motor_example.md`。

## 采集与连接

ST-Link/SWD 连接开发板，固件已调用 `vofa_init()` 并周期执行 `vofa_send()`。从项目根目录运行：

```powershell
openocd -f Framework/tools/openocd/vofa.cfg
```

配置复用 [openocd.cfg](../openocd.cfg)，每 10 ms 轮询 STM32F407 主 SRAM 的 RTT；仅监听本机，不烧录、复位或停核。

| 地址 | RTT 上行通道 | 内容 |
|---|---:|---|
| `127.0.0.1:19022` | 1 | JustFloat 二进制遥测 |
| `127.0.0.1:19021` | 0 | 文本日志 |

VOFA+ 选择 TCP 客户端、端口 19022 和 [JustFloat](https://www.vofa.plus/docs/learning/dataengines/justfloat/)，添加波形控件，按发送顺序绑定 Y 轴通道。原始字节可用十六进制查看。

## 排查与退出

同一探针只用一个 OpenOCD 进程，日志/GDB 复用现有服务；Ctrl+C 退出。
无波形先核对 CPU 运行、预热/校准完成及持续发送，再核对已收到字节的端口、协议和通道布局。接口仅单向遥测，无下行命令。
