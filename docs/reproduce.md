# 没有车也能做的四个实验

[回到首页](../README.md) · [赛道与规划](course.md) · [接线与控制](control.md) · [实测复盘](debugging.md)

下面命令均从仓库根目录运行。前四个实验无需接车或烧录。建议使用 Python 3.10 以上版本。Windows 下可在 PowerShell 中执行，其他系统按本机环境将 `python` 换成 `python3`。

## 实验一　用原始数字复核结论

只需标准库。打开 [两趟日志摘录和数据说明](../data/README.md)，先手算一次，再对比输出。

```sh
python -X utf8 tools/review.py
```

检查三件事。当天共 44 份记录，`fork_missing` 29 次，`finish_line` 8 次。第 39 和 43 趟的对齐里程分别为 93 和 60 mm。早期九宫格样本有 51 段，其中 39 段记录到候选特征，首次出现全部早于 260 mm。

## 实验二　换一张签，看看为什么转弯数会变

可先创建独立虚拟环境并激活。安装 [requirements.txt](../requirements.txt) 后，分别运行下面两次搜索。

```sh
python -m pip install -r requirements.txt
python -X utf8 ml_demo/04_final_track_sim.py --cells 349 --plan-only
python -X utf8 ml_demo/04_final_track_sim.py --cells 349 --fixed-order --plan-only
```

自动排序得到 4 → 3 → 9，18 边，5.85 m，12 次直角转弯。固定顺序得到 3 → 4 → 9，20 边，6.50 m，13 次直角转弯。试着在第二条轨迹里数一数 `(3, 3)` 出现了几次。第一次经过出口时，任务还没做完。

`--plan-only` 只打印当前题目的规划结果，和写入、交互、编译选项互斥。不加这个选项会继续运行早期几何仿真并生成图片。仿真中的 A、B 是两种策略代号，与实车 A、B 两条赛道含义不同。它用简化模型比较路线，不能当作实车计时器。

## 实验三　让现有 C 代码重读以前的传感器记录

需要能从命令行调用 `gcc`，Windows 可用 MinGW-w64。这里的 `hex` 指双六边形赛段，与烧录文件的 `.hex` 扩展名无关。

```sh
gcc --version
python -X utf8 CODE8_FINAL/tests/replay_hex.py
```

[脚本](../CODE8_FINAL/tests/replay_hex.py) 自动在临时目录编译 [hex_replay.c](../CODE8_FINAL/tests/hex_replay.c)，读取 [三份脱敏样本](../data/hex)，逐段输出旧记录长度、当前状态机决定以及估计触发里程。`push` 表示转入推进，`open` 表示到最后一帧仍未结束本段，`-1` 表示没有可报告的触发距离。出现 `no_line` 是某段历史信号触发的算法结果，读完[回放对比](debugging.md)再判断。

## 实验四　跑完整套电脑端测试

```sh
python -X utf8 tools/check.py
```

[测试入口](../tools/check.py) 会在临时目录用 GCC 按 C99 编译 6 组主机测试，开启 `-Wall -Wextra -Werror`，随后运行 Python 单元测试、复盘统计和三份样本回放。它不会连接串口、改写参赛动作表或烧录芯片。

| 检查位置 | 应重点关注的边界 |
| --- | --- |
| [opening_test.c](../CODE8_FINAL/tests/opening_test.c)、[turn_test.c](../CODE8_FINAL/tests/turn_test.c) | 起点框、双折弯、镜像、空白段与 U 形路线、转角预测 |
| [grid_test.c](../CODE8_FINAL/tests/grid_test.c)、[hex_test.c](../CODE8_FINAL/tests/hex_test.c) | 提前经过出口、是否离开旧路口、X 点与外角、短边和搜线 |
| [speed_test.c](../CODE8_FINAL/tests/speed_test.c)、[gyro_diag_test.c](../CODE8_FINAL/tests/gyro_diag_test.c) | 何时允许提速、异常时退出、航向和距离的边界 |
| [Python 测试](../ml_demo) | 84 种抽签组合、动作表、只读规划、模拟编译失败回滚、蓝牙命令与参数确认 |

## 接车前先分清两种启动方式

> **有有效存档时，按硬件 RESET 可能让小车约 4 秒后自动发车。** 比赛模式关闭蓝牙，不能依赖电脑发 `s` 停车。接线、烧录和第一次复位时先隔离电机动力或把车稳固架起，确保能直接切断动力。只有在空旷、受控的赛道上才做落地试跑。

冷上电进入蓝牙调试流程，当前提速从 `OFF` 开始。保存过的复位比赛档看 `RST_FAST`。两者可以不同。有有效配置并满足硬件复位条件时，板端走比赛流程，等待期间进行陀螺仪校准，车要静止。配置、探头和传感器状态不合要求时也可能拒绝发车。实际判断见 [main.c](../CODE8_FINAL/App/main.c) 和 [race_profile.c](../CODE8_FINAL/App/race_profile.c)。

### 编译与核对

1. 按[信号表](control.md)核对自己的硬件。打开 [LineCar_CODE8_FINAL.uvprojx](../CODE8_FINAL/LineCar_CODE8_FINAL.uvprojx)，目标为 STM32F103C8，工程记录的工具链为 ARM Compiler 5.06 update 7 和 Keil.STM32F1xx_DFP 2.4.1。
2. 可用 µVision 编译，也可以先把环境变量 `KEIL_BIN` 指向本机 ARM Compiler 5 的 bin 目录，然后在 Windows 执行下方命令。批处理默认查找系统盘的 `Keil_v5\ARM\ARMCC\bin`。编译与核验都不会自动下载到板。
3. [LineCar.sct](../CODE8_FINAL/LineCar.sct) 将最后 1 KiB Flash（`0x0800FC00` 起）留给比赛配置。更换工程或擦除方式后，校准值和比赛档可能丢失，重新核对后再试车。

```powershell
.\CODE8_FINAL\build.bat
python -X utf8 CODE8_FINAL/tests/check_speed_hex.py
```

[HEX 检查脚本](../CODE8_FINAL/tests/check_speed_hex.py) 默认读取 `CODE8_FINAL/Objects_SPD1218/LineCar_CODE8_FINAL.hex`。核验记录校验和、向量和 `SPD=1218`、`HEX=1217` 等标记。标记相同的固件也可能用了不同的 `PRE_ALIGN_MM`。不要用脚本通过来证明板上已经是 60 mm 版本。

### 蓝牙从单项开始

只在准备好调试、确认车不会意外移动后运行 `python -X utf8 ml_demo/bt_auto_tuner.py`，按提示选择串口、模式和车道。串口为 9600 8N1。先核对 `!q` 回显中的车道、方案和提速档，**选好题后，模式 5 的空回车会发车**。

| 模式 | 用途 | 注意点 |
| --- | --- | --- |
| 3 | 从九宫格入口前起跑，出格停车 | 例如 `d110` 调的是单测中转弯前推进量，允许 90–140 mm。不会把 110 写成全程的识别门槛 |
| 4 | 用较早的一组固定参数复测整圈 | 参考记录仅到过冲刺段，未确认完赛 |
| 5 | 按车道和题号复用后来的试车参数 | 某些组合会借用其他记录的参数，注意提示。先用 `off` 跑通，再比较提速 |
| 1 / 2 | 电脑端根据多次试车给出下一组候选值 | 模式 1 固定基础指令，模式 2 连同基础指令一起调。先确认接线、里程和路口判断正常 |

`s` 是蓝牙调试时的停车请求。要将模式 5 的试跑配置写入 Flash，先确认当前试跑对应的参数，输入 `a`，等到 `SAVED!` 再用 `!q` 复核。只读学习无需执行保存。退出控制台和保存参数是两件事。

### 提速为什么不能一开就全程加速

| 控制台输入 | 板端档位 | 在什么位置允许增加基础指令 |
| --- | --- | --- |
| `off` | OFF | 无额外增量 |
| `end` | END | 最后冲刺段，560 最高到 620 |
| `fast` | FULL | 除冲刺外，还允许在九宫格前的 EF 直道中段由 370 最高到 510 |

[straight_boost](../CODE8_FINAL/App/follow_core.c) 需要陀螺仪正常、线形清楚、位置和角速度在界内，连续稳定 12 拍，约 120 ms，且处在允许的距离内，才逐拍增加指令。快到窗口末尾会撤回增量。日志里的 `ADD` 表示实际增量，`FAST` 只说明选择了哪个档。把 `FULL` 理解成起步更快，就会查错地方。

模式 1、2 用电脑上的高斯过程估计不同参数可能得到的分数，再用期望改进量挑下一组试验值。板端仍跑固定的控制器和动作表。若每次都在同一处漏认路口，先查 `NEXT`、`M` 和 `MM`，避免优化器反复给同一个识别错误打分。

### 改抽签槽位前先保留可恢复版本

预置四组路线可以直接读表。自定义题目时，先在独立副本里用 `--plan-only` 检查。`--cells 123 --apply-plan 1` 会改写 [final_course.c](../CODE8_FINAL/App/final_course.c) 的第一个槽位，`--restore-presets` 会重写四组预置。只有写入操作配上 `--build` 才调用 Windows 批处理编译。改题后还要同步核对蓝牙工具对题号、槽位和参考参数的对应关系。

整理仓库时发现，旧脚本在 `Objects` 下备份输出，工程实际写入 `Objects_SPD1218`。已把脚本和[回滚测试](../ml_demo/test_grid_routes.py)统一到实际路径。模拟编译失败时，测试确认旧动作表和已有 HEX 得到恢复。编译成功后仍要检查文件和板端回显。

## 这个版本验证到了哪里

- 参赛工程的 `App`、`Startup` 和 `CMSIS` 保持原始文件内容。另行整理了构建脚本、测试样本路径、只读规划、工具输出和离线统计。没有打包已编译的烧录文件、个人 IDE 配置、完整蓝牙日志和比赛原始材料。
- 整理时在 Windows 上用 Python 3.13 和 GCC 15.2 完成 6 组 C 测试、29 项 Python 测试，运行了 3 份历史记录的分段回放。回放中仍有未切换、失线的片段，详见[复盘](debugging.md)。
- 留存的参赛 HEX 通过校验和、向量和版本标记检查。本次环境中的 ARMCC 5.06 启动时报系统 DLL 重定位错误，未能从这份源码重新生成固件。没有重新烧录、连接实车或复测赛道。
- 本仓库先供团队私下审阅，尚未为团队代码指定开源许可。Arm CMSIS 相关文件保留原版权声明，其中标注 Apache-2.0 的文件附[协议文本](../licenses/Apache-2.0.txt)。ST 的设备头文件、系统文件和启动文件保留原声明。后续若公开分发，需要分别核实第三方授权和团队同意范围。
