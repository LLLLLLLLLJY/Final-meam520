Team 14 · MEAM 5200 Final Project · 运行说明

当前红队仿真已夹起 cube4_static。保持 Gazebo 和 final.launch 运行。
在虚拟机终端执行下面四行，程序提示 START 后按 Enter。

source ~/meam520_ws/devel_isolated/setup.bash
bash /mnt/hgfs/Team14Final/install.sh
cd ~/meam520_ws/src/meam520_labs/labs/final/team14_static_v2
python3 final.py match-held

如果 /mnt/hgfs/Team14Final 不存在，可在新的终端建立当前用户可读的挂载点。

mkdir -p "$HOME/team14_vm_share"
vmhgfs-fuse .host:/Team14Final "$HOME/team14_vm_share" -o ro
bash "$HOME/team14_vm_share/install.sh"

也可把 U 盘中的 Team14_Final_Project.zip 拖进 Ubuntu 的 Downloads，然后执行：

stage=$(mktemp -d)
unzip "$HOME/Downloads/Team14_Final_Project.zip" -d "$stage"
bash "$stage/team14_static_v2/install.sh"

正式比赛入口
Gradescope 提交的 zip 里有 labs/ 和 lib/ 两个文件夹（Ed #224）。
labs/final/final.py 是课程入口，labs/final/team14_static_v2/ 是项目代码，两者同级。
本代码不使用 lib/，提交里放课程模板的 lib/。
TA 进入 labs/final 后运行 python final.py。程序先移动到 start_position，打印队伍横幅，
停在 "Waiting for start... Press ENTER to begin!"，TA 按 Enter 后比赛开始。
回车前屏幕会打印夹爪读数（Gripper state，张开时两指之和约 80 mm）。读数不可用时，
比赛开始后会打印一行 WARNING，并在不依赖夹爪读数的模式下继续（FIXES.md 第 11 节）。
在实验室电脑上也可以从解压出的 team14_static_v2 目录执行 bash install.sh --competition，
同时安装项目文件夹和 labs/final/final.py 入口，并备份已有入口。

新开一场 Gazebo 仿真
终端一：source ~/meam520_ws/devel_isolated/setup.bash
        roslaunch meam520_labs final.launch team:=red
也可以指定 team:=blue。终端二 source 同一个 setup.bash，进入项目目录后执行：

python3 final.py match

match 从空夹爪开始。match-held 用于本次已夹起 cube4_static 的特殊场景。
只想测试当前方块能否放好，可以运行 python3 final.py place-held；这会改变场景。
其他单项入口包括 observe、pregrasp、pick、observe-goal、cycle、stack、stack-held 和 dynamic。
运行 observe 和 observe-goal 时机械臂会移动到相应观察位。

程序如何运行
默认时限为 180 ROS 秒。比赛先从己方静态台抓取上层方块、暴露的长方块和余下方块。
相机在释放后重新检查方块的位置，检查通过后再累计放置次数。
到达第一列的规划高度上限后，使用目标平台上相邻的一列。
动态阶段优先抓取转盘上六个正方块。它根据多帧相机位置估计转速、旋转方向和到达时刻，
在近侧拦截点再次观察并合拢夹爪。移动长方块没有列入本版动态策略。
实际抓放次数取决于场景、腕部相机视野、动作时间和夹持情况。
--seconds 允许设置 30 到 300 ROS 秒。正式轮次默认 180 秒，延长赛时长由现场裁判决定。
程序会在发送动作前检查剩余时间，已经送入课程接口的阻塞动作由控制器管理。

测试与真机
目前已有红队 Gazebo 上层方块抓取、抬升观测。全流程使用合成相机与夹爪模型做了离线检查。
安排一次完整 Gazebo 测试，重点看长方块是否沿短边夹紧、塔顶能否重新看到、动态闭爪是否及时。
真机按项目讲义先在实验室电脑演示仿真，由 TA 确认，并按要求至少两位队员在场。
使用课程 vision_pipeline.launch、franka.sh master 和 interface_final.launch team:=red/blue 流程。
在项目目录手动启动真机完整流程时执行 python3 final.py match --hardware。
课程入口会根据已启动的环境自动识别队色和设备。根据裁判信号与课程 Software Stop 结束比赛。

运行记录
终端会显示本次日志路径：~/meam520_project_runs/<本次运行编号>/。
events.jsonl 保存动作、实测关节、夹爪反馈、相机观测和 ROS/实际经过时间。
result.json 保存运行状态与结果。placed 是程序用视觉确认的放置数，比赛得分由裁判确定。

最后一次上机的检查顺序（2026-12-07 补充，细节见 FIXES.md 第 10 节）
每一步都加 --hardware，从简单到完整。每一步结束后把 ~/meam520_project_runs/ 里最新的目录拷出来。
哪一步不对就停在那一步看日志，不要直接跑整场。

1. python3 final.py observe --hardware
   机械臂把相机移到静态台正上方，打印看到的方块。应看到 4 块（3 个正方块 + 1 个长方块）。
2. 用眼睛看目标平台的位置，不需要尺子：
   目标平台和静态台如果关于机器人正前方的中线左右对称，加 --goal-y 0.169；
   如果目标平台明显更靠外侧（多出约 9 cm，贴着桌边），加 --goal-y 0.259；
   拿不准就不加，默认 0.214 在两种情况下方块都完整落在平台内。
   可以用 python3 final.py observe-goal --hardware [--goal-y ...] 让相机停到程序认为的平台中心上方来核对。
3. python3 final.py pregrasp --hardware
   走到方块上方的近看位，报告相机在近处是否还看得到方块。看不到也没关系，比赛时会按远处算好的位置抓。
4. python3 final.py pick --hardware
   抓起最上面的方块并抬高 6 cm，打印手指宽度和是否夹住。这一步确认 close_gripper() 在真机上夹得住。
   之后可以接 python3 final.py place-held --hardware 把它放到目标平台。
5. python3 final.py cycle --hardware        抓放一块静态块。
6. python3 final.py dynamic --hardware      只试一次转盘。
7. python3 final.py match --hardware        整场。

不上机也能做的检查
python3 selftest.py                 不需要 ROS，用假想的相机条件（更窄、有噪声、靠近就看不到）跑静态和转盘逻辑。
python3 final.py match --perception robot --robot-like mount=blue,near=0.3
                                    在 Gazebo 里把相机改成接近真机的样子再跑整场（只用于仿真测试）。
