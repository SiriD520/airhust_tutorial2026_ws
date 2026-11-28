# 无人机虚拟机任务进度总结与验收入口

更新时间：2026-11-29

分支：`progress/levels-1-3-20261129`

基线提交：`6819e777349156c7828e8aa800d2ca0cccfa4bd6`

本文只记录能够由代码、终端日志或已生成结果支持的事实。第四关按
“没有做完就停止”的要求冻结，不再继续实现或宣称完成。

统一交付约定：所有需要提交、解释、思考或回答的问题都集中在本文件中；
其他 Markdown 仅保留题目原文，不另放答案。

完整演示视频：
[第三关完整完成视频](docs/videos/third_level_vision_complete.mp4)

## 一、当前结论

| 项目 | 状态 | 已完成的证据 | 尚未完成或未验证的部分 |
| --- | --- | --- | --- |
| 第一关：基础 ROS 通信 | 已完成并在虚拟机中运行通过 | `catkin_make` 成功；终端显示高度稳定在 `1.50 m`，障碍距离降到 `0.47 m` 后下降，最终显示“成功降落（高度 0.00 m）” | 无 |
| 第二关：绕圈任务 | 已完成并在虚拟机中运行通过 | 离散航点运行到 `circle waypoint 16/16`；随后完成 3 秒悬停和 `Precision landing complete` | 无 |
| 第三关：视觉基础 | 已完成 | 颜色、二维码、AprilTag、OCR 结果与题面一致；YOLO 实际检测到 `1` 个 `nailong`，置信度 `0.73`，并生成标注图 | 虚拟机当前网络断路由，无法在 VM 内补装 YOLO 运行时；第五项改用同一套脚本、权重和素材在实际 Python 环境完成推理 |
| 第四关：视觉仿真 | 已按要求停止，视为未完成 | 视觉 ROS 工作空间已编译；二维码仿真场景能够启动 | 没有拿到“起飞、识别、打印结果、落到靶标”的完整端到端证据 |

准确说法是：**第一、二关完成；第三关五项已全部运行验证；第四关未完成。**

## 二、统一答题区

### 第一关需要回答和掌握的问题

#### 1. `source /opt/ros/noetic/setup.zsh` 和
`source ~/airhust_ws/devel/setup.zsh` 分别做什么

- `source /opt/ros/noetic/setup.zsh` 加载 ROS Noetic 本身，提供
  `roscore`、`roslaunch`、`rosrun`、`catkin_make` 等命令，以及 ROS
  自带的包路径和库路径。
- `source ~/airhust_ws/devel/setup.zsh` 加载另一个已经编译好的工作空间，
  让当前终端能够找到其中的 `drone_backend`、`simulation` 等包。
- 新工作空间第一次编译前没有 `devel` 目录，这是正常现象；
  `catkin_make` 成功后才会生成。编译前不能 `source devel/setup.zsh`。

#### 2. `CMakeLists.txt` 和 `package.xml` 的区别

- `CMakeLists.txt` 规定怎样构建：包名、依赖、消息生成和
  `add_executable()` 编译目标等。
- `package.xml` 描述包是什么以及供需关系：包名、版本、构建依赖和运行
  依赖，供 ROS 工具解析包信息。
- 第一关只有 `package.xml` 而没有 `add_executable()`，所以虽然能找到包，
  也不会生成 `flight_node` 可执行文件。

#### 3. ROS 文件层级

```text
workspace
├── src/                  源码空间
│   ├── CMakeLists.txt    catkin 顶层入口
│   └── package/          一个 ROS 包
│       ├── package.xml
│       ├── CMakeLists.txt
│       ├── src/
│       ├── launch/
│       └── config/
├── build/                编译中间文件，不提交
└── devel/                编译产出的可执行文件、消息和环境脚本，不提交
```

节点是可执行程序，话题是节点之间传递消息的名称，消息定义数据结构，
launch 文件负责一次启动多个节点并传入参数。

#### 4. 飞机为什么一开始不会飞

原程序没有生成节点、订阅了错误话题、以 `1 Hz` 发送 setpoint（低于规定的
`2 Hz` 心跳）、目标高度为 `0`、障碍条件写成不可能成立的 `< 0`，还发布了
未初始化的 `fakepoint`。修正后以 `20 Hz` 发布已初始化的 `setpoint`，目标
高度为 `1.5 m`，并在障碍距离小于 `0.5 m` 时把高度目标改为 `0.0 m`。

### 第二关需要回答和掌握的问题

#### 1. 无人机位置从哪里来，为什么不会立刻到达

位置来自飞控通过 MAVROS 发布的 `/mavros/local_position/odom`。程序把目标
位置转换成 `PositionTarget` 并持续发布，不是直接修改飞机坐标。飞机需要
经过飞控动态过程才能逐渐接近目标，因此调用一次目标函数不会立刻到位。

#### 2. 下一项任务什么时候开始

主循环在每个周期检查当前任务是否完成。当前 case 完成并修改
`mission_num` 后，下一轮循环才进入下一个 case。飞行距离、yaw 误差或计时
条件不满足时，任务编号保持不变。

#### 3. YAML 为什么单独存在，程序怎样读取它

YAML 把任务参数从 C++ 中分离，现场可以修改半径、航点数、方向、高度和
容差，不需要重新编译。读取链路是：

```text
YAML 文件 -> rosparam load -> ROS 参数服务器 -> nh.param() -> C++ 变量
```

#### 4. 为什么 setpoint 要持续发布

OFFBOARD 控制需要连续目标流。程序选择 `20 Hz`，既能反复使用最新位置反馈
修正误差，也能向飞控证明外部控制程序仍在运行。只发布一次会丢失控制链路。

#### 5. `case 2` 何时进入 `case 3`

`mission_pos_cruise()` 每次读取最新位置和 yaw。当三轴位置误差都小于
`error_max`，且 yaw 误差小于 `0.1 rad` 时返回 `true`，随后
`mission_num` 改为 `3`。返回 `false` 时，本轮仍发布 setpoint、处理回调
并休眠；下一轮继续执行同一个 case。更完整的代码解释见后文
“第二关练习 1”。

#### 6. 怎样用速度控制接近目标并停止

每个周期根据最新反馈计算：

```text
error = target - current
velocity = saturation(gain * error, max_velocity)
```

将 `vx/vy/vz` 写入速度字段并使用正确的 `type_mask`；到达阈值后把三轴速度
设为零，继续发布若干周期，再推进任务状态。限速可以分别限制每轴，也可以
限制水平合速度。合速度限速能表达整体速度上限；分轴限速计算简单，但两个
轴同时较大时合速度可能超过单轴上限。

如果速度只计算一次，飞机不会随距离缩小而减速，通常会冲过目标并振荡；
如果最后一次零速度没有持续发布，飞控还可能保留旧运动目标。

#### 7. 为什么选择离散航点绕圈

离散航点把“是否到达”简化成可重复检查的位置误差和 yaw 误差，每个航点
到达后才推进，现场容易观察 `k/N` 进度。代价是航点少时轨迹近似多边形。
若用时间直接推进角度，目标可能已经走完一圈而飞机仍在追赶；更稳妥的收尾
方法是到达起点附近并确认累计角度或累计弧长，而不是只看目标时间。

#### 8. 本次绕圈的实现和现场验证

圆周参数公式为：

```text
x = circle_center_x + circle_radius * cos(theta)
y = circle_center_y + circle_radius * sin(theta)
theta_k = pi + circle_direction * 2*pi*k/circle_waypoints
```

实现使用 `16` 个航点，最后一个点回到起点，完成判断由
`circle_waypoint_index >= circle_waypoints` 给出。现场把
`circle_waypoints` 改大，轨迹会更平滑但耗时增加；改小则拐点更明显；把
`circle_direction` 从 `1` 改成 `-1` 可以反向绕圈。

#### 9. 调试中遇到的问题

首次编译时 `flight_node` 没有加入构建目标，随后还出现过工作空间没有
`source devel/setup.zsh`、PX4/MAVROS 环境变量缺失和仿真进程残留的问题。
解决顺序是先补齐构建配置，再清理旧进程并重新加载环境，最后通过
`mission_num`、逐航点日志、悬停日志和降落日志确认流程，而不是只看某个
话题是否存在。

### 第三关需要回答的问题

#### 1. 颜色识别怎样排除灰块和噪点

先按红、绿、蓝各自的 BGR 范围生成掩膜，不在范围内的灰色自动被排除；再用
轮廓面积阈值去掉红色小点等噪点；最后用最小外接圆得到中心坐标和半径。

#### 2. 二维码为什么不能裁掉白边

二维码四周的 quiet zone 是定位和识别的一部分。程序先转灰度，优先使用
多码接口，没有结果时使用单码接口，并对四角坐标做形状整理。

#### 3. 为什么 AprilTag 必须选对家族

不同家族的格子数量、编码空间和校验方式不同。本次素材是 `25h9`，必须使用
`DICT_APRILTAG_25H9`；第四关仿真的靶标是 `36h11`，两者不能混用。检测结果
为空时要先判断 `ids is None`，不能直接取下标。

#### 4. OCR 为什么先放大、模糊和二值化

放大让文字占据更多像素；高斯模糊压低噪声；Otsu 二值化根据图像直方图自动
寻找黑白分界，并保留黑字白底。随后让 Tesseract 使用英文 `eng` 和
`--psm 6`，避免它自行猜测复杂版式。

#### 5. YOLO 的输入输出是什么

输入是 BGR 图像，输出包括类别、置信度和检测框。程序把
`boxes.xyxy` 转为像素框，把 `boxes.cls` 转为类别编号和名称，把
`boxes.conf` 转为置信度，再用框中心除以图像宽高得到归一化坐标。本次实际
检测到 `1` 个 `nailong`，置信度 `0.73`。

### 第四关

第四关按要求停止。因此本文不给出“已经完成”的仿真答案，也不把实验代码
当成验收结果；其准确状态和已有证据在后文单独说明。

## 三、逐关实现与查看结果

### 第一关：基础 ROS 通信

实现要点：

- 在 `CMakeLists.txt` 中加入 `flight_node` 编译目标和依赖。
- 在 `package.xml` 中补齐 `geometry_msgs`、`std_msgs` 和 `drone_backend`。
- 控制循环使用 `20 Hz`，明显高于后端要求的 `2 Hz` 心跳。
- 订阅 `/drone/sensor/obstacle_distance`；发布有效的
  `/drone/setpoint`，并使用当前时间填写消息时间戳。
- 起飞目标高度设为 `1.5 m`；距离小于 `0.5 m` 后把高度目标改为
  `0.0 m`，触发降落。

虚拟机中的实际结果：

```text
[状态] 高度=1.50 距离=1.97 ...
[状态] 高度=1.50 距离=0.61 ...
障碍接近 (0.47 m)
收到降落指令，开始下降
[状态] 高度=0.38 距离=0.37 ...
成功降落 (高度 0.00 m)
```

查看截图：[第一关成功日志](docs/progress-evidence/level1-success.png)。

复现方法：

```bash
cd ~/airhust_tutorial2026_ws/1关/airhust_tutorial26_ros_basics
source ./setup.sh
catkin_make
```

终端 1：

```bash
cd ~/airhust_tutorial2026_ws/1关/airhust_tutorial26_ros_basics
source ./setup.sh
./run_sim.sh
```

终端 2：

```bash
cd ~/airhust_tutorial2026_ws/1关/airhust_tutorial26_ros_basics
source ./setup.sh
roslaunch drone_bringup mission.launch
```

终端 1 必须保持运行；成功时会看到后端打印“成功降落（高度
0.00 m）”。`roslaunch ... --nodes` 只检查 launch 配置，不能证明飞行结果。

### 第二关：绕圈任务

实现要点：

- 起飞后先飞到圆周最左侧起点。
- 使用 16 个离散航点。第 `k` 个点的角度为
  `theta_k = pi + direction * 2*pi*k/N`。
- 起点角度为 `pi`；第 `N` 个航点再次回到起点，因此能够从编号明确判断
  已闭合一整圈。
- 只有当前航点到达后才推进下一个航点；到达判断同时检查 XYZ 误差和
  yaw 误差。
- 完成一圈后悬停 3 秒，再执行降落。
- `circle_center_x/y`、`circle_radius`、`circle_height`、
  `circle_waypoints` 和 `circle_direction` 均从 YAML 读取，现场可修改
  半径或航点数验证参数生效。

虚拟机中的实际结果：

```text
circle waypoint 1/16 ...
...
circle waypoint 16/16: (2.50, 0.00, 0.80)
...
Hovering at (2.52, 0.14, 0.77) for 3.00 seconds
Precision landing complete.
```

查看截图：

- [16 个航点闭合](docs/progress-evidence/level2-waypoints.png)
- [悬停与降落完成](docs/progress-evidence/level2-landing.png)

复现方法：

先在终端 1 启动镜像内已经配置好的 PX4/Gazebo/MAVROS：

```zsh
source ~/.zshrc
roslaunch simulation sim.launch
```

终端 2：

```bash
cd ~/airhust_tutorial2026_ws/2关/airhust_tutorial26_template
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
catkin_make -j2
source ./devel/setup.bash
rosparam load src/template/config/template.yaml
rosrun template template
```

出现 `1 to go on` 时输入 `1`。日志中的 `mission_num`、
`circle waypoint k/16`、`Hovering` 和 `Precision landing complete`
就是验收证据。

#### 第二关练习 1：case 2 什么时候切换到 case 3

`mission_pos_cruise()` 在以下条件同时成立时返回 `true`：

```text
abs(x_actual  - x_target)  < error_max
abs(y_actual  - y_target)  < error_max
abs(z_actual  - z_target)  < error_max
abs(yaw_actual - yaw_target) < 0.1 rad
```

`local_pos` 由 `local_pos_cb()` 更新；该回调在每轮
`ros::spinOnce()` 处理订阅消息时执行。

当本轮返回 `false` 时，本轮后面仍会发布 setpoint、调用
`ros::spinOnce()` 并休眠；下一轮因为 `mission_num` 没有变化，仍执行同一个
case，直到到达条件成立。

#### 第二关练习 2：怎样从位置生成速度并停止

每个控制周期都用最新反馈重算：

```text
e = target - current
v = saturation(k * e, v_max)
```

速度控制使用：

```cpp
setpoint_raw.type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048;
setpoint_raw.coordinate_frame = 1;
setpoint_raw.velocity.x = vx;
setpoint_raw.velocity.y = vy;
setpoint_raw.velocity.z = vz;
setpoint_raw.yaw = 0.0;
```

可分别限制 `vx/vy`，也可以按水平合速度
`sqrt(vx*vx + vy*vy)` 限制；后者更符合“整体最大速度”的要求。到达阈值后
把三轴速度设为零，并继续发布若干周期，再把任务标记为完成。若速度只计算
一次，飞行器不会在接近目标时减速，通常会冲过目标并来回振荡或持续漂移。

### 第三关：视觉基础

这一关是离线图片识别，不是第四关的无人机视觉仿真。五个脚本位于：

```text
~/airhust_tutorial2026_ws/3关/airhust_tutorial26_vision_lab/
src/lab_vision_sim_task3/
```

进入该目录并依次运行：

```bash
cd ~/airhust_tutorial2026_ws/3关/airhust_tutorial26_vision_lab/src/lab_vision_sim_task3
python3 scripts/01_color_detect.py
python3 scripts/02_qr_decode.py
python3 scripts/03_apriltag_detect.py
python3 scripts/04_ocr_detect.py
python3 scripts/05_yolo_detect.py
```

`05_yolo_detect.py` 需要完整的 `ultralytics`、PyTorch 依赖。第五项现已实际
运行通过，结果见本节末尾。

#### 1. 颜色识别

方法：BGR `inRange` 生成掩膜，用开运算和闭运算去噪，再用轮廓面积过滤
红色小噪点，最后用最小外接圆得到中心和半径。

实测输出：

```text
共检测到 3 个色块
red    (120, 170)   60       11342
green  (320, 170)   60       11342
blue   (520, 170)   60       11342
```

#### 2. 二维码

方法：先转灰度；优先调用 `detectAndDecodeMulti`，没有结果时退回
`detectAndDecode`；保存四角和文字。

实测输出：

```text
qr_1.png: harrypjh
qr_2.png: dunantedage1
中心均为：(132, 132)
```

#### 3. AprilTag

方法：选择 AprilTag 25h9 对应字典；新版 OpenCV 使用
`ArucoDetector`，旧版退回模块级 `detectMarkers`；对 `ids` 先判空再展平。

实测输出：

```text
家族 25h9，检测到 1 个标签
id=1
中心=(239.5, 239.5)
四角=[(40,40), (439,40), (439,439), (40,439)]
```

前三类截图：[颜色、二维码和 AprilTag 结果](docs/progress-evidence/level3-color-qr-apriltag.png)。

#### 4. OCR

方法：灰度图放大 2 倍、高斯模糊、Otsu 二值化，再让 Tesseract 使用英文
`eng` 和 `--psm 6` 识别。

实测输出：

```text
ABC
123
```

截图：[OCR 结果](docs/progress-evidence/level3-ocr.png)。
预处理图会保存到 `output/ocr_preprocessed.png`。

#### 5. YOLO

代码完成了模型加载、`predict` 调用、框/类别/置信度转换、归一化中心计算
和画框。实际运行环境为 `ultralytics 8.4.220`、`torch 2.14.0`、
OpenCV `5.1.0`，输出为：

```text
检测到 1 个目标
nailong      0.73   (56, 40, 1266, 1508)         (0.522, 0.513)
```

标注图：[YOLO 奶龙检测结果](docs/progress-evidence/level3-yolo.png)。

虚拟机当前网卡没有可用路由，网关和公网均不可达，因此无法在 VM 内在线安装
Torch/Ultralytics；本轮推理使用同一仓库中的脚本、`models/best.pt` 和
`assets/nailong.jpg`。网络恢复后，在虚拟机中执行
`python3 scripts/05_yolo_detect.py` 即可复跑。

## 四、第四关停止时的准确状态

本地已经补出 `lab_vision_sim_task4/scripts/vision_mission.py` 的实验性节点，
并接通了下视相机、MAVROS setpoint、颜色、二维码、AprilTag、OCR 和 logo
检测入口；视觉工作空间也编译通过。但二维码场景只启动到 Gazebo/MAVROS
阶段，没有取得完整识别和精准降落结果，因此：

- 不把第四关标记为完成；
- 不继续扩大第四关修改；
- 不以“代码已写”替代“仿真已验收”；
- 如果后续继续，先完成二维码任务，再依次验证 AprilTag、OCR 和 logo。

## 五、本次 Git 修改范围

主要内容：

1. 第一关补齐编译目标、消息依赖、话题订阅、心跳、高度和降落逻辑。
2. 第二关实现 16 点离散绕圈，参数写入 YAML，并保留悬停和降落流程。
3. 第三关补全颜色、二维码、AprilTag、OCR、YOLO 五个函数原型，并补齐 YOLO
   实际检测结果和标注图。
4. 第四关保留当前实验代码但明确标为未完成，不再继续。
5. 增加本总结、根目录入口和六张结果截图，并把所有答题内容统一放在本文件。

本次代码的验证限制：仓库在 Windows 上整理，ROS `catkin_make` 与 PX4
运行证据来自随任务建立的 Ubuntu 虚拟机；Windows 端只做 Python 语法、
XML、文本和 Git 差异检查。
