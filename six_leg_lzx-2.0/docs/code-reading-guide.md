# 代码导读：`ros2_ws/src` 里到底用了哪些语言

> 目的：让你能在 30 分钟内看懂这套代码的分工，知道哪些文件该读、哪些**永远不要读**。

---

## 0. 一句话结论

`src` 里不是"一种奇怪的语言"，而是 **5 类文件混在一起，各干一件事**：

| 你以为 | 实际 |
|---|---|
| 一门看不懂的语言 | C++（22 个文件）+ Python（5 个）+ 接口定义 `*.msg`（3 行）+ XML 宏 `*.xacro` + 构建脚本 |
| "写得很奇怪" | 大概率你打开的是 `ros2_ws/build/` 或 `install/` 里**机器生成**的代码 |

---

## 1. 先排除最大的坑：`build/` 和 `install/`

```
ros2_ws/
├── src/        ← 人写的（你只需要看这里）
├── build/      ← colcon 编译中间产物（别看）
├── install/    ← colcon 安装产物（别看）
└── log/        ← 编译日志（别看）
```

`build/` 和 `install/` 里是 ROS 的**代码生成器**（rosidl）自动生成的桥接代码。
你看到的这些"外星文件"全在这里：

| 文件 | 它是什么 |
|---|---|
| `_motor_command_s.c` | 自动生成的 C 代码，把 msg 转成 Python 对象 |
| `motor_command__struct.hpp` | 自动生成的 C++ 结构体 |
| `_hexapod_interfaces_s.ep.rosidl_typesupport_c.c` | 自动生成的序列化代码 |
| `rmw.rs` | 自动生成的 **Rust** 绑定 |
| `motor_command__type_support.cpp` | 自动生成的类型支持 |

**规则：`build/` 和 `install/` 里的东西一个字都不用看，也永远不要手改——`colcon build` 会全部覆盖。**
真想看清楚，用 `Ctrl+P` 搜索时排除这两个目录。

---

## 2. `src` 里真实的语言分布

| 扩展名 | 语言 | 数量 | 干什么 | 要不要读 |
|---|---|---|---|---|
| `.cpp` | C++ | 16 | 机器人本体逻辑 | ✅ 要读（其中 6 个是测试） |
| `.h` | C++ 头文件 | 6 | 声明类/函数 | ✅ 要读 |
| `.hpp` | C++ 头文件 | 1 | 和 `.h` 同一门语言，只是命名风格 | ✅ |
| `.py` | Python | 5 | 启动脚本 + 契约测试 | 以后再看 |
| `.msg` | 接口定义（IDL） | 3 | 定义话题里传什么字段 | ✅ 3 行，先看 |
| `.xacro` / `.urdf` | XML 宏 | 8 | 机器人几何/关节/限位 | 用到再看 |
| `CMakeLists.txt` | CMake | 6 | 编译规则 | 出问题再看 |
| `package.xml` | XML | 6 | 包的依赖声明 | 出问题再看 |
| `.yaml` | YAML | 6 | 参数（电机地址、控制器参数） | ✅ 要读 |

> `.h` / `.hpp` / `.cpp` / `.cc` 都是 **C++**，没有区别，只是不同人的命名习惯。
> 这个工程用 `.h` + 一个 `.hpp`，混用是历史原因，不影响编译。

---

## 3. 你大概是被这几行"劝退"的——逐条翻译

### 3.1 头文件里那些奇怪的修饰

```cpp
[[nodiscard]] std::optional<CanFrame> encode(float kp, ...) const noexcept;
```

拆开看：

| 写法 | 中文意思 | 类比 Python |
|---|---|---|
| `[[nodiscard]]` | "我这个返回值你别丢掉"（丢了编译器警告） | 无 |
| `std::optional<CanFrame>` | 返回值**可能没有**（成功给帧，失败给空） | `Optional[CanFrame]` |
| `encode(...)` | 函数名 | 同 |
| `const` | 这个函数不改类里的成员变量 | 无 |
| `noexcept` | 承诺不抛异常 | 无 |

再看：

```cpp
static MotorCanConverter dm4310(std::uint16_t can_id) noexcept;
```
`static` 在这里表示"用类名直接调用的工厂函数"，等价于：
```python
MotorCanConverter.dm4310(0x11)   # 不需要先建对象
```

```cpp
struct MotorFeedback {
  float position = 0.0F;   // 0.0F 就是 float 的 0.0
  float velocity = 0.0F;
  float torque   = 0.0F;
};
```
就是 **带默认值的结构体**，等价于 Python 的 dataclass：
```python
@dataclass
class MotorFeedback:
    position: float = 0.0
    velocity: float = 0.0
    torque: float = 0.0
```

### 3.2 位运算打包（`motor_can_converter.cpp` 的核心）

```cpp
const std::uint16_t q_raw = float_to_uint(q, -12.5F, 12.5F, 16);  // 浮点 → 16 位整数
frame.data[0] = static_cast<std::uint8_t>(q_raw >> 8);            // 取高 8 位
frame.data[1] = static_cast<std::uint8_t>(q_raw & 0xFFU);         // 取低 8 位
```

这就是把 5 个物理量塞进 8 个字节（64 bit）：
`q` 16 位 + `dq` 12 位 + `kp` 12 位 + `kd` 12 位 + `tau` 12 位 = 64 位。
`>>` 是右移（取高位），`&` 是按位与（取低位），`static_cast<uint8_t>` 是"截断成 1 字节"。
**这是整份代码里唯一需要动脑的地方，其余都是搬运。**

### 3.3 插件注册（`hexapod_system_hardware.cpp` 最后一行）

```cpp
PLUGINLIB_EXPORT_CLASS(hexapod_hardware::HexapodSystemHardware,
                       hardware_interface::SystemInterface)
```

意思是：**把 `HexapodSystemHardware` 这个类登记成"可被 ROS 按名字动态加载的插件"**。
所以 `hexapod.ros2_control.xacro` 里只写一个字符串：

```xml
<plugin>hexapod_hardware/HexapodSystemHardware</plugin>
```

ROS 运行时按这个名字找到 `.so`、创建对象、调用 `on_init/on_configure/on_activate`。
类比 Python 的 entry_points；不是"奇怪的语法"，是插件机制的固定写法。

### 3.4 生命周期回调

```cpp
CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
```

`override` = "我这是在实现父类规定的接口"。
`on_init → on_configure → on_activate → (read/write 循环) → on_deactivate → on_cleanup`
是 `ros2_control` 规定的固定顺序，不是作者自己发明的。
`CallbackReturn::SUCCESS / ERROR` 就是"成功/失败"。

### 3.5 实时缓冲

```cpp
realtime_tools::RealtimeBuffer<BufferedCommand> command_buffer_;
```

话题回调（非实时线程）不能直接改控制循环（实时线程）的数据，会打架。
这类 `RealtimeBuffer` 就是"无锁的交接箱"：这边放、那边取，不阻塞、不分配内存。
**实时系统里不能用 `std::mutex` / `new` / `printf`，所以才要这种写法。**

### 3.6 定长数组

```cpp
std::array<double, 18> state_position_{};
```

就是 C 的 `double state_position[18]`，但更安全（能用 `.fill()`、知道长度）。
18 就是 18 个关节，写死是当前设计。

---

## 4. 五个包各是什么角色（一张图看懂）

```
hexapod_interfaces   ── 定义"消息长什么样"        (.msg, 3 行)
        │
hexapod_can          ── 字节 ↔ 物理量，CAN 收发     (纯 C++，不依赖 ROS)
        │
hexapod_hardware     ── 把 CAN 包装成 ros2_control 的"硬件"
        │
hexapod_controllers  ── 决定每个关节发什么命令
        │
hexapod_bringup      ── 把所有东西启动起来
        │
hexapod_description  ── 机器人长什么样（URDF + MuJoCo）
```

数据流：

```
话题 /motor_command_controller/commands  (MotorCommandArray)
      ↓  MotorCommandController（控制器）
ros2_control 的 90 个命令接口
      ↓  HexapodSystemHardware::write()
18 条 MIT CAN 帧
      ↓  can0 / can1
电机
      ↑  反馈帧
HexapodSystemHardware::read() → 54 个状态接口 → /joint_states
```

---

## 5. 建议阅读顺序（5 个文件，覆盖 80%）

| 顺序 | 文件 | 行数 | 读什么 |
|---|---|---|---|
| 1 | `hexapod_interfaces/msg/MotorCommand.msg` | 10 | 一条命令有哪 5 个字段 |
| 2 | `hexapod_can/include/hexapod_can/motor_can_converter.h` | 89 | 只有函数声明，当"目录"看 |
| 3 | `hexapod_can/src/motor_can_converter.cpp` | 162 | 位运算打包/解包（§3.2） |
| 4 | `hexapod_hardware/include/hexapod_hardware/hexapod_system_hardware.h` | 78 | 18 关节怎么存 |
| 5 | `hexapod_hardware/src/hexapod_system_hardware.cpp` | 448 | 只看 `on_init`、`read`、`write` 三个函数 |

**先跳过**：`launch/*.py`、`*.xacro`、`CMakeLists.txt`、所有 `test/`、`tools/`。
这些是"脚手架"，等你改到那一层再看，不影响理解主干。

---

## 6. 常见名词对照

| 词 | 意思 | 类比 |
|---|---|---|
| 包（package） | 一个可编译单元 | 一个 Python 模块 |
| 节点（node） | 一个进程 | 一个 main |
| 话题（topic） | 发布/订阅的数据管道 | 消息队列 |
| 消息（msg） | 话题里传的结构体 | dict / dataclass |
| 插件（plugin） | 按名字动态加载的类 | entry_points |
| 控制器（controller） | 每周期算命令的插件 | 控制律 |
| 硬件接口（hardware interface） | 每周期读写设备的插件 | 驱动 |
| 生命周期（lifecycle） | init→configure→activate→deactivate | 状态机 |
| 参数（parameter） | 运行时配置 | 配置文件里的键 |

---

## 7. 如果你打开的是 `open-dog-damiao` 的 `src`

那套是 **ROS 1** 的 C++，语法同源但 API 不同：
`ros::NodeHandle`（ROS2 里是 `rclcpp::Node`）、`boost::bind`（ROS2 用 lambda）、
`catkin`（ROS2 用 `colcon`）、`ros_control`（ROS2 用 `ros2_control`）。
看到 `#include <ros/ros.h>` 就是 ROS 1，不用怀疑语言。

---

## 8. 一句话

> C++ 只是"带类型的 Python"，真正陌生的不是语言，是**ROS 2 的插件与生命周期约定**。
> 先把 `build/` `install/` 排除，再从 §5 的 5 个文件读起，半天就能串起来。
