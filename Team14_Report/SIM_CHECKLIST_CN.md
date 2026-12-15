# Team 14  |  Gazebo 补图、数据和 LaTeX 使用说明

**先看标注版第 9 页。** 建议优先拿到同一次新版运行的终局侧视图和两份日志，再补转盘抓取、近看失败两种画面。第 1 页的四张图已经从 Team 14 课堂 PPT 第 5 页视频提取，属于早期红方 show2，不能当作新版截图。第 6 页是 12 月 7 日的 15 场开发测试，第 7 页是 12 月 12 日的 8 场回归测试。这两批都早于最新提交。请把新跑的场次单列在采集页。

## 1　按图号收集

| 文件名 | 什么时候截 | 最好一起保留 |
|---|---|---|
| `figures/F1_goal.png` | A 或 B 终局，夹爪松开并移走、塔稳定后，从侧前方拍到目标台上表面、每一层、长方块方向及旁边掉落的块。无论成败都留终局图。 | 场次 ID、队色、ROS 时间、每层颜色和形状。若挡住下层，再留一张侧视图。 |
| `figures/F2_intercept.png` | A 或 B 转盘抓取时，画面同时拍到黄色目标、两指和盘面。可从录屏截下降结束或闭爪前一帧。 | 同一目标的 `turntable_choice`、`turntable_gate`、`turntable_grasp`。没有候选时用观察位截图和 `turntable_no_candidate`，图注改成未选到目标。 |
| `figures/F3_close.png` | C 场从远处选定静态块后，手腕移到近看位置时截。保留旁边的长方块作参照。 | 按事件顺序配对 `static_target`、`close_look.seen`、`released` 或 `static_error`。外部视角看得见方块，不能说明检测器读到了位姿。 |

- 建议录全程再选帧。用横图，裁掉桌面和无关窗口，保留原始截图或录像。截图上的时间、日志中的 `elapsed_ros_s` 和加速视频时间要区分。
- 保留失败场次。若 F3 实际上 `seen=true`，按真实情况写。若出现 `close_look_skipped`，单列“未执行近看”。若连 `static_target` 都没有，记录初始检测失败。
- 最省时间的做法是先跑一场 A 或 B，取 F1、F2 和整场目录。C 场是补强近看降级实验的建议，课程没有指定要求跑三场。

## 2　建议的三场测试

每场用全新随机场景和空夹爪。A 为红方默认，B 为蓝方默认，C 为蓝方模拟相机。统一使用 `gxzhao` 分支 `0833dba`、`match`、180 ROS 秒、先尝试三块静态、默认 `course` 夹爪。每次把实际提交号和启动参数记在日志目录旁。仓库有更新时，先核对报告所写机制是否仍相符。

以下命令在已装好课程环境的 Ubuntu VM 中执行。请使用 [seerier 的 gxzhao 分支](https://github.com/seerier/Final-meam520/tree/gxzhao) 的代码。报告所在的旧版仓库用于对照。新版可直接运行，仓库根目录应同时有 `labs/`、`lib/` 和 `tools/`。在新版根目录检查版本和入口。

```bash
git rev-parse HEAD
ls labs/final/final.py lib/calculateFK.py
```

终端 1 每场重新启动场景。A 用 red，B 和 C 改成 blue。观察转盘是否正常转动，有异常也记录下来。

```bash
source ~/meam520_ws/devel_isolated/setup.bash
roslaunch meam520_labs final.launch team:=red
```

终端 2 从新版仓库根目录进入控制程序目录。A 和 B 各执行一次以下命令。确认场景后按 Enter 开始。

```bash
source ~/meam520_ws/devel_isolated/setup.bash
cd labs/final
python3 final.py match
```

C 场在新的蓝方场景，进入同一目录后执行下面这一条，替代默认的 `match` 命令。

```bash
python3 final.py match --perception robot --robot-like mount=blue,near=0.30,node=1211,seed=14
```

C 用软件模拟蓝方相机、12 月 11 日的视觉节点、噪声、延时、丢帧和近距离丢失。该节点会给长方块独立标签，硬件分支对长轴做 90° 修正。`seed=14` 只固定检测器的随机数，不固定 Gazebo 初始布局。C 与 B 同时改变多项因素，不能凭这两场单独估算近看丢失带来的影响。若时间允许，可多跑一组同设置、`near=0` 的对照。

## 3　每场打包什么

复制终端输出的 `~/meam520_project_runs/<本次编号>/` 整个目录。把 F1–F3 原图、队色、命令、Git 提交号、失败说明和录像一起留存，按 A/B/C 对应。日志默认不保存提交号和相机原始图像。

- `result.json` 是一次运行的配置、状态和汇总。`finished` 只说明程序正常返回。`static_blocks` 是配置上限，`dynamic_attempts` 包括观察后没有找到目标的情形。
- `events.jsonl` 每行一个事件。看 `event` 和 `elapsed_ros_s` 即可还原顺序。`camera.blocks` 只记录部分采样，不能用行数当作实际视频帧率。
- 原来的两份文件属于同一次蓝方真机运行。共 301 条事件，268 条相机记录全空，耗时 113.97 秒，无抓取闭爪或释放。日志没有写明场次性质、正式得分或具体提前结束原因。
- `static.placed` 统计当时已核验的放置，最后一次释放可能还没等到下一次检查。`static_after` 可沿用先前的累计计数，不能简单加到 `static`。动态抓住、松开、终局留在平台上是三个不同指标。

### 新版建议额外记录的事件

- `mount_check` 中的 `delta_mm` 和 `applied` 分别表示水平安装偏差估计和是否使用了校正。若出现 `mount_check_lost` 或 `mount_check_ambiguous`，记录发生在哪个目标上。
- `close_did_not_move`、`gripper_probe` 和 `gripper_blind` 分别表示闭合时读数未变、空中探测和停用宽度反馈。停用后，控制器会按最后一次夹爪指令判断状态，仍需看终局。
- `place_contact` 表示末段下降可能接触塔顶，`dropped_on_goal` 表示重试失败后在目标台上方松开。保留这两种情况的前后画面。若终端打印 `Turntable cubes measured at z`，同时保留该行和时间。

### 一次生成 D1 用的 CSV

在解压后的报告根目录执行。把三个目录名改为实际路径，可以只传一个或传更多。脚本只用 Python 标准库，仅读取两种日志，不连接 ROS。

```bash
python3 evidence/summarize_runs.py ~/meam520_project_runs/实际目录A ~/meam520_project_runs/实际目录B ~/meam520_project_runs/实际目录C > metrics.csv
```

| 标注版表头 | 获取办法 |
|---|---|
| Run / Side / Camera | 短编号与原始目录一一对应，`team` 为队色，`camera_model` 为空的仿真场为 Native |
| Static end (s) | `static_end_s`，从开局到首次 `static_result` 的 ROS 时间，缺失时留空 |
| Searches / Grasps | `attempts` 和 `dynamic_grasp_events`，分别为进入动态尝试的次数和控制器判定抓住的次数 |
| Static / Dynamic | 人工看终局图或独立终局记录，填白块数和黄块数。平放长方块在数量栏记一个物体 |
| Score | 使用终局每层实物和课程示例复算，或引用有依据的评分记录。看不清就标明无法判定 |

按讲义第 4 页算例，中心离平台高度为 25、75、125、175 mm……静态每段乘 10，动态每段乘 20。平放长方块的两个半段同高，竖放时两半段中心相差 50 mm。只数结束时仍被目标台支撑的方块。不要仅按颜色和总数套用 6,500 分。任何正式比赛分数以裁判记录为准。

**D2 写法**　选一个具体事件，注明运行 ID、时间、观测和结果。可写近看没读到同一块时，初始扫描是否有效、是否抓住、最终是否仍在塔上。动态部分可写选中时的 `eta`、`hover_seen`、`width_mm` 和终局。若没有 `turntable_choice`，应说明是否存在轨迹，不能推断成夹爪抓空。

## 4　编辑和编译

1. ZIP 可整体上传 Overleaf，主文件选 `main.tex`，编译器选 **XeLaTeX**。本机可用 `tectonic main.tex`，或连续两次 `xelatex main.tex`。课程说明第 5.1 节要求 11 pt Times New Roman、1 英寸页边距、正文最多 12 页。课程样例的 0.75 英寸已改为 1 英寸。
2. 提供的 PDF 在本机使用 Times New Roman 编译。缺少此字体时优先回退到 TeX Gyre Termes，两者均不可用时采用预览环境的默认字体，分页可能变化。若要严格匹配，使用装有 Times New Roman 的机器，或在允许使用字体文件的环境将 `times.ttf`、`timesbd.ttf`、`timesi.ttf`、`timesbi.ttf` 放进 `fonts/`。包内不分发字体。pdfLaTeX 仅供预览。
3. `main.tex` 开头四个邮箱命令按要求留空。若补邮箱，按姓名顺序填入全部四个，邮箱下划线写成 `\_`。场次和官方得分未假定。
4. 默认 `\markedtrue` 和 `\newrunsfalse` 会显示带黑色标注的采集页。只需现有证据的 9 页版时，把 `\markedtrue` 改成 `\markedfalse`，保持 `\newrunsfalse`。
5. 补齐新实验时，把三个 PNG 放进 `figures/`。在 `newruns.tex` 中修改 `\newrows`，把每个 `\emptyfield` 换成实际数据，增删行要和实际运行对应。填写 `\sceneCaption`、`\dataCaption`、`\observedResult` 的空花括号，按需要修改图名、标题。确认图注包括版本、场次和时间。然后在 `main.tex` 设成 `\markedfalse` 和 `\newrunstrue`。若只收集了部分图，删除未使用的 `\capturepanel` 行及多余说明。
6. 导出后核对各图、各表、页数和标题页。保留历史测试和新跑测试的版本区别。正文最后一页列有工具使用说明，提交前按实际使用情况和课程要求核对。

## 5　可复核材料

- `evidence/gazebo_development.csv` 为新版 `docs/FIXES.md` 中 12 月 7 日的 15 场 180 秒开发测试的逐场转录。h6 无列示记录，h17 是 80 秒专项测试，均未混入。原始 Gazebo 真值文件没有随两仓库提供。
- `evidence/gazebo_regression.csv` 是 `docs/FIXES.md` 第 17 节中 12 月 12 日的 8 场记录，含 3 场 `69b10d7` 和 5 场 `af7a33d`。第 18 节的三组长方块位姿检查单列，未计作比赛。
- `evidence/blue_hardware_summary.csv` 由上述汇总脚本读取你们提供的真机日志得到。原始两份日志未重复打入 LaTeX 包。
- `evidence/selftest.txt` 是本次在新版工程运行 `python3 tools/selftest.py` 的结果。51 项检查使用运动学模型，与 Gazebo 运行分开统计。
- `evidence/compare_close_look.py` 和 `close_look.csv` 是第 8 页的受控离线对照和逐例结果。Python 3.12、NumPy 2.3.5，使用新版 `selftest.World`、旧版 `06d8985`、新版 `0833dba`。重跑命令为 `python3 evidence/compare_close_look.py 旧版仓库根目录 新版仓库根目录 > replay.csv`。脚本不会连接真实机械臂。240 次调用为同一简化模型下的确定性用例，不能当作 240 场仿真或硬件成功率。
- 代码链接为 [gxzhao 新版](https://github.com/seerier/Final-meam520/tree/0833dba2156af7a871806188fd04fc18ba77251a) 和 [main 旧版](https://github.com/LLLLLLLLLJY/Final-meam520/tree/06d898510061950b8736b7f899543dc78b2c52c4)。
