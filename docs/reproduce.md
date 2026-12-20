# 没有小车，三分钟先跑一个实验

[首页](../README.md) · [新手入门](quickstart.md) · [赛道与规划](course.md) · [控制与接线](control.md) · [试车复盘](debugging.md) · [电脑实验](reproduce.md) · [编译与上车](build-and-flash.md)

先猜一道题。要是抽到 3、4、9 这三个格子，按号码从小到大走，会不会绕远？

下载并解压仓库，在能看到 `README.md` 和 `tools` 的目录打开终端。第一项有 Python 就能跑。想试上面那道题，直接跳到实验二。已经搭好了车，可以看[编译与上车](build-and-flash.md)。

## 实验一　从 44 趟里把两趟车找出来

```sh
python -X utf8 tools/review.py
```

[统计脚本](../tools/review.py) 只用 Python 标准库。先找输出里的两行。

```text
#39: align=93 mm, search=219 mm, fork_missing
#43: align=60 mm, search=116 mm, finish_line
```

`align` 是看见首弯后又向前走了多远。`search` 是从开始找岔口，到找到岔口或停车，车走了多远。第 39 趟报 `fork_missing`（没找到岔口），第 43 趟一路开到冲刺段，报 `finish_line`（板端判定到达终点）。

打开[第 39 趟](../data/run39.txt)，找 `MM=567` 和 `MM=660`。两数一减，屏幕上的 93 就有了。再看[第 43 趟](../data/run43.txt)，试试能不能自己算出 116。[对照答案和当时的排查过程](debugging.md)。

## 实验二　换个顺序，能省几步

建议使用 Python 3.10 或更高版本。在自己的 Python 环境中安装一次[依赖](../requirements.txt)，然后跑两次。电脑上若用 `python3` 启动 Python，下面几条命令也对应换成 `python3`。

```sh
python -m pip install -r requirements.txt
python -X utf8 ml_demo/04_final_track_sim.py --cells 349 --plan-only
python -X utf8 ml_demo/04_final_track_sim.py --cells 349 --fixed-order --plan-only
```

| 怎么走 | 绕格顺序 | 走过的格边 | 格内路程 | 直角转弯 |
| --- | --- | ---: | ---: | ---: |
| 让程序排顺序 | 4 → 3 → 9 | 18 | 5.85 m | 12 次 |
| 固定输入顺序 | 3 → 4 → 9 | 20 | 6.50 m | 13 次 |

**省了 65 cm，还少转了一次直角。** 再试试把两条命令里的 349 都换成 468。两种走法这次一样长，看看[规划器怎么选](course.md)。

`--plan-only` 只打印路线，固件和动作表都会保持原样。可以随意换三个不同的格号。看输出的格点轨迹，`(0, 0)` 是入口，`(3, 3)` 是出口。数一数固定顺序走 349 时，车在结束前还经过了几次出口。

## 实验三　把当时的探头信号再喂给现在的代码

需要能在终端运行的 GCC，Windows 可用 MinGW-w64。这里的 `hex` 指赛道上的双六边形。

```sh
gcc --version
python -X utf8 CODE8_FINAL/tests/replay_hex.py
```

[回放脚本](../CODE8_FINAL/tests/replay_hex.py) 在临时目录编译 [C 回放程序](../CODE8_FINAL/tests/hex_replay.c)，逐段读入[三份历史信号](../data/hex)。先找这一行。

```text
A02 HEX_UP_R2 651 push 301
```

A 道第 2 份样本，上半个六边形的第二条斜边。旧记录走了 651 mm 才结束这一段，而现有代码读到约 301 mm 处的信号就决定向前推进（`push`）。两者差了 350 mm。想知道早一点看见了什么，去看 [X 路口的判断条件](debugging.md)。

还会看到 `open` 和 `no_line`。前者表示读完这段还在等，配套的 `-1` 表示没有触发距离。后者表示丢线。把失败的片段留下来，以后再改代码，就知道它对付得了哪些老问题。

## 实验四　把所有检查一起跑完

准备好实验二和三的环境，执行一条命令。

```sh
python -X utf8 tools/check.py
```

[测试入口](../tools/check.py) 在临时目录编译 C 测试，跑完 Python 单元测试，再重算统计、回放旧记录。整个过程在电脑上完成。

| 想改的地方 | 可以先读哪组测试 |
| --- | --- |
| 首弯、转角、空白段 | [opening_test.c](../CODE8_FINAL/tests/opening_test.c) 和 [turn_test.c](../CODE8_FINAL/tests/turn_test.c) |
| 九宫格计数、双六边形、搜线 | [grid_test.c](../CODE8_FINAL/tests/grid_test.c) 和 [hex_test.c](../CODE8_FINAL/tests/hex_test.c) |
| 提速、航向、里程 | [speed_test.c](../CODE8_FINAL/tests/speed_test.c) 和 [gyro_diag_test.c](../CODE8_FINAL/tests/gyro_diag_test.c) |
| 84 种抽签、只读规划、编译失败恢复、蓝牙操作 | [Python 测试](../ml_demo) |

如果只挑一个测试读，推荐 `opening_test.c`。它让虚拟小车先走到首弯门槛前 1 mm，再往前走 1 mm。只差这么一点，程序该继续走还是该准备转？这就是一条能在电脑上反复验证的判断。

<details>
<summary>实验数据与适用范围</summary>

试车记录的字段见[数据说明](../data/README.md)。分段回放重用旧传感器信号，换走法后的真实轨迹还要上车观察。去掉 `--plan-only` 还会运行早期几何仿真并生成图。那里的 A、B 代表两种策略，和比赛中的左右车道含义不同，模型用时只用来比较模拟方案。

</details>
