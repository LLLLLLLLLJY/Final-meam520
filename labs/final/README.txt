Team 14 · MEAM 5200 Final Project · 运行说明

文件夹结构（和课程仓库 meam520_labs 一样）
labs/final/final.py   课程入口。main() 里是课程要求的开场代码：移到 start_position、
                      打印队伍横幅、停在 "Waiting for start... Press ENTER to begin!"。
labs/final/其他 .py   比赛代码：static_stack（静态块）、dynamic_pick（转盘）、perception（相机）、
                      gripper（夹爪）、static_pick（单步检查）、trial_log（运行记录）、
                      robot_like（仿真里模拟真机相机）。
lib/                  正逆运动学：calculateFK、IK_position_null、calcJacobian、calcAngDiff。
tools/                不提交：selftest.py（离线自测）、sim_display.py（Gazebo 显示调整）。
Gradescope 提交的 zip 就是 labs/ 和 lib/ 两个文件夹原样打包。

比赛时（Ed #224）
TA 把 labs/ 和 lib/ 装到比赛电脑上，进入 labs/final。队员输入 python final.py，TA 按回车。
程序先移动到 start_position，打印队伍横幅，停在 "Waiting for start..."。TA 再按一次回车，比赛开始。
一名队员负责急停。回车前除了移到起始位，机械臂不做任何动作。
回车前屏幕会打印夹爪读数（Gripper state，张开时两指之和约 80 mm）。读数不可用时，
比赛开始后会打印一行 WARNING，并在不依赖夹爪读数的模式下继续（FIXES.md 第 11 节）。

自己跑（虚拟机 Gazebo 或实验室电脑）
终端一（只在 Gazebo）：source ~/meam520_ws/devel_isolated/setup.bash
                        roslaunch meam520_labs final.launch team:=red    （或 team:=blue）
终端二：source ~/meam520_ws/devel_isolated/setup.bash
        cd <本仓库>/labs/final
        python3 final.py
final.py 用的是本仓库的 lib/，不需要往课程工作区里拷文件。程序自动识别仿真/真机和队色。

单步检查（从简单到完整，每一步后看 ~/meam520_project_runs/ 里最新的目录）
python3 final.py observe        相机移到静态台上方，打印看到的方块（应为 3 个正方块 + 1 个长方块）。
python3 final.py observe-goal   相机停到程序认为的目标平台中心上方，用来核对平台位置。
python3 final.py pregrasp       走到方块上方的近看位，报告近处是否还看得到方块（看不到也会照常抓）。
python3 final.py pick           抓起最上面的方块并抬高 6 cm，打印手指宽度。
python3 final.py cycle          抓放一块静态块。
python3 final.py dynamic        只试一次转盘。
python3 final.py                整场（等于 python3 final.py match）。
目标平台位置：--goal-y 0.169（和静态台对称）或 0.259（更靠外约 9 cm）；拿不准就不加，默认 0.214。
其他参数：--static-blocks（默认 3）、--seconds（默认 180）。match-held、stack-held、place-held
只用于 Gazebo 里已经夹着 cube4_static 的特殊场景。

程序如何运行
默认时限 180 ROS 秒。先从己方静态台抓上层方块、长方块和其余方块，叠在目标平台上；
相机在释放后重新检查塔，确认后才计入放置数。然后抓转盘上的正方块（不抓转盘上的长方块）：
用多帧相机位置估计转速和到达时刻，在拦截点合拢夹爪。时间不够抓转盘时，回去叠剩下的静态块。

运行记录
终端显示本次日志路径 ~/meam520_project_runs/<编号>/。events.jsonl 记录动作、关节、夹爪读数、
相机观测和时间；result.json 记录结果。placed 是程序用相机确认的放置数，得分以裁判为准。

不上机也能做的检查
python3 ../../tools/selftest.py     不需要 ROS，在多种相机条件和夹爪读数下跑静态和转盘逻辑。
python3 final.py --perception robot --robot-like mount=blue,near=0.3
                                    在 Gazebo 里把相机改成接近真机的样子再跑整场。
