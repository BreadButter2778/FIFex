# IFR TF 树坐标变换（ROS 2 Humble · 静态广播 + 动态广播 + 监听）

三个节点分别对应课件里的三种用法：

| 题目 | 节点 | 干什么 | 发布/订阅 |
| --- | --- | --- | --- |
| 第 1 题 | `static_tf` | 把雷达相对底盘的位置发成**静态边** `base_link → laser` | 发 `/tf_static` |
| 第 2 题 | `dynamic_tf` | 订阅乌龟位姿，实时发**动态边** `world → turtle1` | 订阅 `/turtle1/pose`，发 `/tf` |
| 第 3 题 | `tf_listener` | 每 1 s 查一次 `base_link → laser` 并打印平移 + 旋转 | 订阅 `/tf`、`/tf_static` |

- 环境：Ubuntu 22.04 + ROS 2 Humble（VirtualBox 虚拟机），C++17，`rclcpp` + `tf2` + `tf2_ros`。
- 工作空间：`~/tf_task_ws`，只有一个包 `tf_task`。

## 1. 目录结构

```
tf_task_ws/
├── src/
│   └── tf_task/
│       ├── src/static_tf.cpp        # 第 1 题：静态广播 base_link -> laser
│       ├── src/dynamic_tf.cpp       # 第 2 题：动态广播 world -> turtle1
│       ├── src/tf_listener.cpp      # 第 3 题：1 Hz 查询并打印
│       ├── CMakeLists.txt
│       └── package.xml
├── docs/代码讲解.md                  # 逐函数、逐语句的实现说明
├── resource/                        # 实操截图（前缀 zsq_ = 提交者姓名缩写）
│   ├── zsq_01_static_tf2echo.png
│   ├── zsq_02_turtle_moving.png
│   ├── zsq_03_view_frames.png
│   ├── zsq_04_listener_print.png
│   └── zsq_05_node_list.png
└── README.md
```

## 2. 依赖

```bash
sudo apt install -y ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-tools \
                    ros-humble-turtlesim ros-humble-rviz2
```

`package.xml` 里声明的依赖：`rclcpp`、`tf2`、`tf2_ros`、`geometry_msgs`、`turtlesim`。
其中 `turtlesim` 只为第 2 题订阅 `turtlesim::msg::Pose` 用，第 1、3 题不需要。

## 3. 编译

```bash
cd ~/tf_task_ws
colcon build --symlink-install --packages-select tf_task
source install/setup.bash          # 每个新终端都要 source
```

实测：干净构建 4.6 s，`-Wall -Wextra -Wpedantic` 下 0 warning。

## 4. 运行

### 4.1 第 1 题：静态坐标变换

```bash
# 终端 1
ros2 run tf_task static_tf
# [INFO] [static_tf_broadcaster]: 已发布静态 TF：base_link -> laser  (0.35, 0.00, 0.18)  pitch=-10deg

# 终端 2
ros2 run tf2_ros tf2_echo base_link laser
```

期望输出（实测）：

```
At time 0.0
- Translation: [0.350, 0.000, 0.180]
- Rotation: in Quaternion (xyzw) [0.000, 0.087, 0.000, 0.996]
- Rotation: in RPY (radian) [0.000, 0.175, 0.000]
- Rotation: in RPY (degree) [0.000, 10.000, 0.000]
- Matrix:
  0.985  0.000  0.174  0.350
  0.000  1.000  0.000  0.000
 -0.174  0.000  0.985  0.180
  0.000  0.000  0.000  1.000
```

> 刚启动的一两秒会先报 `Invalid frame ID "base_link" ... does not exist`，那是缓冲区还没收到数据，属正常。

### 4.2 第 2 题：动态坐标变换

```bash
# 终端 1：乌龟仿真器
ros2 run turtlesim turtlesim_node     # 若用 ssh，先 export DISPLAY=:0

# 终端 2：键盘控制（必须是真终端，按方向键才动）
ros2 run turtlesim turtle_teleop_key

# 终端 3：动态 TF 广播
ros2 run tf_task dynamic_tf
# [INFO] [dynamic_tf_broadcaster]: 已启动：订阅 /turtle1/pose，每 100 ms 发布 world -> turtle1

# 终端 4：查看
ros2 run tf2_ros tf2_echo world turtle1
```

期望：静止时 `Translation: [5.544, 5.544, 0.000]`、`RPY (degree) [0.000, -0.000, 0.000]`；
按方向键后平移连续变化，且**只有 RPY 的第三个数（yaw）变**，roll / pitch 恒为 0。
实测跑一段后：`Translation: [6.786, 8.214, 0.000]`、`RPY (degree) [0.000, -0.000, 97.174]`。

RViz 里看：`rviz2` → `Fixed Frame` 设 `world` → `Add` → `TF`，能看到 `world → turtle1` 跟着乌龟动。

### 4.3 第 3 题：TF 监听

```bash
# 终端 1：先把第 1 题的静态节点跑起来
ros2 run tf_task static_tf

# 终端 2
ros2 run tf_task tf_listener
```

期望每秒一条（实测）：

```
[INFO] [tf_listener]: base_link -> laser | 平移 (0.350, 0.000, 0.180) m | 四元数 (0.000, 0.087, 0.000, 0.996) | RPY 角度 (0.0, 10.0, 0.0)°
```

若静态节点没起，会走异常分支，每秒打印一次：

```
[WARN] [tf_listener]: 查询失败：Could not find a connection between 'laser' and 'base_link' ...
```

### 4.4 查看整棵 TF 树

```bash
cd ~/tf_task_ws
ros2 run tf2_tools view_frames      # 生成 frames_YYYY-MM-DD_HH.MM.SS.pdf
evince frames_*.pdf
```

`view_frames` 的控制台输出即为树结构（实测）：

```
"laser: parent 'base_link' broadcaster 'default_authority' rate: 10000.000
 turtle1: parent 'world'   broadcaster 'default_authority' rate: 10.423"
```

`rate: 10000.000` 是静态边（`/tf_static` 一次性发布，工具按"无穷频率"显示）；`10.423` 就是动态边的实际发布频率（100 ms 定时器）。

## 5. 话题与帧

| 话题 | 类型 | 谁发 | 谁收 | 频率 |
| --- | --- | --- | --- | --- |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `static_tf` | `tf2_echo`、`tf_listener` | 一次（transient_local，晚到也能收到） |
| `/tf` | `tf2_msgs/msg/TFMessage` | `dynamic_tf` | 同上 | 10 Hz（100 ms 定时器续期） |
| `/turtle1/pose` | `turtlesim/msg/Pose` | `turtlesim` | `dynamic_tf` | 约 62.5 Hz（turtlesim 内部定时器） |

两张树互不相连：

```
world ──► turtle1          （第 2 题）
base_link ──► laser        （第 1 题）
```

所以查 `world → laser` 必然失败；要连通得再加一条把 `base_link` 挂到 `world`（或反过来）的边。

## 6. 关键参数

| 参数 | 值 | 依据 |
| --- | --- | --- |
| `base_link → laser` 平移 | `(0.35, 0.00, 0.18)` m | 题目：正前方 0.35 m、高 0.18 m |
| `base_link → laser` 旋转 | `setRPY(0, +10°, 0)` | 向下倾斜 10°，ROS 中 +pitch = 低头 |
| 第 2 题定时器 | 100 ms | 10 Hz，小于 tf2 的 10 s 缓存窗口 |
| 第 3 题定时器 | 1 s | 题目要求每秒打印 |
| 订阅队列长度 | 10 | 回调只存指针，处理极快 |

## 7. 实操图

统一放 `resource/`，文件名前缀 `zsq_` 为提交者姓名缩写（提交身份 `hsq_butter@163.com`）。

| 文件 | 内容 |
| --- | --- |
| `zsq_01_static_tf2echo.png` | `static_tf` 终端 + `tf2_echo base_link laser` 的 Translation / Quaternion / RPY |
| `zsq_02_turtle_moving.png` | turtlesim + teleop + `dynamic_tf` + `tf2_echo world turtle1`，平移与 yaw 随运动变化 |
| `zsq_03_view_frames.png` | `view_frames` 输出的两条边与频率 |
| `zsq_04_listener_print.png` | `static_tf` + `tf_listener`，连续多行每秒一条 |
| `zsq_05_node_list.png` | `ros2 node list` 四个节点（无重名警告） |

## 8. 设计说明

**为什么第 1 题用 `StaticTransformBroadcaster`，第 3 题却仍要节点"常驻"？**
静态边走 `/tf_static`，QoS 是 `transient_local`：消息会被保存，后来才启动的订阅者照样能收到，因此"只发一次"就够。但发布者进程一旦退出，历史消息随之消失，所以 `main` 里仍然 `rclcpp::spin` 保持节点活着。
如果误用 `TransformBroadcaster` 发这条边，它会走 `/tf`，而 `/tf` 的缓存只有约 10 s——不重发就"过期"，`tf2_echo` 会开始报 `Lookup would require extrapolation into the past`。

**为什么第 2 题要 100 ms 定时器重新发，而不是收到位姿就直接发？**
三个理由：① 位姿是 62.5 Hz，而 TF 只需要维持 10 Hz 的"心跳"，降频能省带宽；② 乌龟停下后 `/turtle1/pose` 仍在发，但即使某帧丢失，定时器也能用最后一帧补发，保证 TF 不过期；③ 定时器独立于订阅回调，`turtlesim` 意外断流时树上仍保留最后已知位姿。

**为什么 `last_pose_` 存 `SharedPtr` 而不是拷贝 x/y/theta？**
ROS 2 的订阅回调参数本身就是 `std::shared_ptr<const Msg>`，直接存指针是零拷贝，消息的生命周期由引用计数接管；拷贝三个 double 虽然开销可忽略，但多一层冗余，也让"最新一帧"的语义变模糊。

**为什么第 3 题要 `try/catch`？**
`lookupTransform` 在找不到连通路径、或请求的时间超出缓存范围时**抛 `tf2::TransformException`**，不 catch 就会直接终止进程。作业场景下"监听节点先起、静态节点后起"很常见，所以异常分支必须存在，只是降级为 WARN 打印。

**为什么 `lookupTransform` 的实参顺序是 `("base_link", "laser")`？**
签名是 `lookupTransform(target_frame, source_frame, time)`：**target 是"在谁的坐标系里看"，source 是"被描述的对象"**。作业要的是"激光雷达在底盘坐标系下的位姿"，所以 target=`base_link`、source=`laser`。
命令行工具的顺序正好相反：`tf2_echo <source> <target>`，即 `tf2_echo base_link laser` 与代码里 `lookupTransform("base_link","laser")` 等价。写反了不会报错，只会拿到逆变换 `(-0.313, 0.000, -0.238)`。

**`turtlesim::msg::Pose` 没有 `header`，时间戳哪来的？**
该消息只有 `x, y, theta, linear_velocity, angular_velocity` 五个 `float32`，没有 `std_msgs/Header`。所以时间戳只能用 `this->now()`（节点时钟），这也是为什么第 2 题不需要额外做时间同步。

## 9. 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `ros2 run tf2_ros tf2_echo` 按 Ctrl+C 后弹 "Ubuntu has experienced an internal error"，报 `BrokenPipeError` | `ros2` 是 Python 包装脚本，被中断时子进程管道已断。属良性，关掉弹窗即可；不影响任何结果 |
| `tf2_echo world turtle1` 一直无输出 | `turtlesim` **不发布任何 TF**，必须同时跑 `dynamic_tf` |
| `Lookup would require extrapolation into the past` | 边长已过期：动态边没在 10 s 内重发，或用了 `TransformBroadcaster` 发静态边。检查定时器是否在跑 |
| `Could not find a connection between 'laser' and 'base_link'` | 两棵树互不相连：`static_tf` 没起，或查的是 `world → laser` |
| `ros2 node list` 出现重名节点 + `WARNING: nodes ... share an exact name` | 旧终端没关。`pkill -f tf_task/lib/tf_task` 清掉残留 |
| `ros2 node list` 多出 `transform_listener_impl_xxx` | 正常：`TransformListener` 内部会建一个自己的节点收 TF，`tf2_echo` 也一样 |
| ssh 里 `turtlesim_node` 报 `qt.qpa.xcb: could not connect to display` | 先 `export DISPLAY=:0` |
| `Package 'tf_task' not found` | 当前终端没 source：`source ~/tf_task_ws/install/setup.bash`（每次 build 后旧终端都要重新 source） |
| 同一台机器上有别人的 ROS 节点混进来 | 设置隔离域：`export ROS_DOMAIN_ID=42` |

## 10. 提交

```bash
cd ~/tf_task_ws
git init
git add .
git commit -m "feat: ROS 2 TF 树（静态广播 + 动态广播 + 监听）"
git branch -M main
git remote add origin git@github.com:BreadButter2778/FIFex.git
git push -u origin main
```

`.gitignore` 已排除 `build/ install/ log/ .vscode/`。
