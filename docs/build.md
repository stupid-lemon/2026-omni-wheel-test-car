# 构建与调试

工程支持 CMake + Arm GNU Toolchain 和 Keil MDK。除 Doxygen 检查外，命令均从仓库根目录执行。

## CMake

安装 CMake 3.22 或更高版本、Ninja 和 Arm GNU Toolchain，并将命令加入 PATH。固件使用 GNU C11。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

已有配置可直接执行构建。用 `--clean-first` 清理后重编译。需要独立输出目录时，配置命令用 `-B <目录>`，再执行 `cmake --build <目录>`。

产物为构建目录中的 `RMCB.elf` 和 `RMCB.map`。`build/` 不入库。

顶层 CMake 递归收集 `Application/Src` 的 C 源码。Framework 在 [CMakeLists.txt](../Framework/CMakeLists.txt) 按组显式登记对象库，通过 `rmcb_framework` 接口目标共享 `Framework/Inc` 包含根；对象库私有使用 CubeMX 平台编译配置。MCU 资源源码登记在 RMCB_Bsp_Src，由 rmcb_bsp 对象库编译；板载器件登记在 RMCB_Device_Src，由 rmcb_device 编译。顶层分别接入 Framework 与 CubeMX 对象库。

## 独立构建 SEGGER RTT

```powershell
$toolchain = (Resolve-Path cmake/gcc-arm-none-eabi.cmake).Path
cmake -S Framework/ThirdParty/RTT -B build/RTT -G Ninja "-DCMAKE_TOOLCHAIN_FILE=$toolchain" -DCMAKE_BUILD_TYPE=Release
cmake --build build/RTT
```

产物为 `build/RTT/libSEGGER_RTT.a`。RTT 上游源码位于包内 `RTT`，保持原样；项目配置为 `Config/SEGGER_RTT_Conf.h`。启用 `RTT_USE_ASM`，编译 `SEGGER_RTT_ASM_ARMv7M.S`，由 `rmcb_debug` 私有链接；不编译 `SEGGER_RTT_printf.c`，不引入 printf syscall 重定向。

## Keil MDK

打开 `MDK-ARM/RMCB.uvprojx`，选择 `RMCB` 目标，使用 Arm Compiler 6 构建。
设备包使用 `Keil.STM32F4xx_DFP.3.1.1`。CMSIS 头文件使用仓库内的版本。

命令行完整重构建。

```powershell
$project = Join-Path $PWD 'MDK-ARM/RMCB.uvprojx'
$log = Join-Path $PWD 'MDK-ARM/keil-build.log'
$process = Start-Process 'C:/Keil_v5/UV4/UV4.exe' -ArgumentList @('-r', $project, '-t', 'RMCB', '-j0', '-o', $log) -WindowStyle Hidden -Wait -PassThru
Get-Content $log
$process.ExitCode
```

按实际安装位置调整 Keil 路径。AXF、HEX 和 MAP 产物在 `MDK-ARM/RMCB/`。

FreeRTOS 使用仓库内的 `portable/GCC/ARM_CM4F` 移植层。关闭 LTO，保留汇编引用的调度符号。

CubeMX 只配置动态 defaultTask 和 65536 B 的 heap_4。CAN/UART 收发任务和框架同步对象由所属模块使用 FreeRTOS 原生接口创建，初始化由 main.c 的 default_task 在 USER CODE 段调用 framework_init，并在完成后进入 robot_main。关闭旧名称兼容，栈溢出钩子使用 TaskHandle_t；启用栈高地址记录。FreeRTOS tick hook 关闭，KEY 消抖在 EXTI 回调中完成。
启动文件使用 MDK 的 Arm 汇编语法；RTT 的 `.S` 文件单独使用 armclang GNU 汇编和 C 预处理。
两套构建的固件 Flash 范围均为 `0x08000000..0x080BFFFF`，扇区 10/11 留给参数存储。

新增或删除源码时同步维护 Keil 文件组。目录与公共路径遵守 [架构](../Framework/docs/architecture.md) 和 [开发规则](../AGENTS.md)。

CubeMX 的生成目标为 CMake。Keil 工程由项目单独维护；切换生成目标或重新生成 MDK 工程时，同步保留上述配置、框架文件组、RTT 源文件和头文件路径。

## 注释检查

```powershell
Set-Location Framework
doxygen Doxyfile
```

检查 `Framework/Inc` 和 `Framework/Src` 中的 C 源码与头文件，静态符号不提取。HTML 和告警日志写入 `Framework/doxygen/`，有告警时返回非零状态。
主页内容维护在 `Framework/docs/api.md`，由 `USE_MDFILE_AS_MAINPAGE` 指定。

## 编译约定

目标为 Cortex-M4。浮点配置为 FPv4-SP-D16 和 hard-float。

日志在运行时去除文件名中的目录。调试信息保留源文件路径。

CubeMX 生成配置与自写代码的依赖边界以 [开发规则](../AGENTS.md) 为准。

## 调试与验证

使用与固件匹配的 ELF；类型、调用栈和局部信息用 Debug 构建。读取接口可能有副作用，不在未知暂停上下文调用 RTOS/组件函数。Fault 和栈溢出结合调用栈、寄存器分析；停核要求见 [输出规则](../Framework/docs/output_policy.md#停机)。

日志与快照仅代表采集信息，诊断、统计和 RTOS 内部符号供观察，业务不依赖内部布局。统计字段独立更新，索引、单位和成功/失败计数含义以公共头为准，业务有效性由组件接口判断。

栈/堆余量须在目标负载下测量，单次栈填充区观察不代表最坏情况；暂停会改变周期、超时及调度。资源预算见 [架构](../Framework/docs/architecture.md)。

收发与采集线程的上板验证覆盖 CAN/UART 满负载、同时收发、总线恢复和 UART 接收重挂；检查接收丢弃计数及发送是否继续推进。启用 IMU 时同时检查 maxLatencyUs、sampleDropped、实际解算频率、姿态时效、温控关断和所有线程栈水位。业务创建时显式选择 os_priority_t，当前示例使用 Normal；调整优先级后须确认采集、通信、控制与解算任务均能获得运行时间；锁调度和临界区耗时另行测量。

验证分为固件构建、文档检查和上板测试。上板结论注明固件镜像和测试范围，heap 和栈余量按实际负载测量。变更与验证结果写入提交说明。
