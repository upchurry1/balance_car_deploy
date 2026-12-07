# balance_car_velocity 实车部署

部署程序使用 C++17、ONNX Runtime CPU 和 Linux 单调时钟。父进程每 20 ms 生成一次策略动作，两个子进程分别独占 IMU 和电机串口。各进程只有一个应用线程。IMU 子进程按 `imu_period_ms: 5`（200 Hz）读取串口，电机子进程以 250 Hz 检查共享内存中的动作和超时。`motor_period_ms` 独立设置每轮串口发帧周期，当前是每轮 20 ms（50 Hz），双轮交错发送。`38400` 波特下，两个请求和两个应答所需的 400 个线位无法装进 4 ms。默认运行固定样例 `dry-run`，两条真实串口都不会打开。

两条串口均使用非阻塞读写。电机子进程通过 `ppoll` 监听串口可读事件，并在下一次发送、动作检查或限时停机到期时唤醒。运行中收到反馈就读取和解帧。启停和模式确认仍按顺序等待回执，每条回执的等待上限为 35 ms。

## 构建与离线运行

需要 CMake、C++17 编译器、`libyaml-cpp-dev` 和与机器架构匹配的 [ONNX Runtime CPU C/C++ SDK](https://onnxruntime.ai/docs/install/)。实测版本为 ARM64 ONNX Runtime 1.22.0。若从 [官方 NuGet 包](https://www.nuget.org/packages/Microsoft.ML.OnnxRuntime/1.22.0) 解压，包内 `runtimes/linux-arm64/native/libonnxruntime.so` 的 SONAME 为 `libonnxruntime.so.1`，解压后需要在同目录为其建立 `libonnxruntime.so.1` 软链接。`ONNXRUNTIME_ROOT` 指向 SDK 或解压根目录。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DONNXRUNTIME_ROOT=/path/to/onnxruntime
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/balance_car --check-model
./build/balance_car --dry-run --steps 8
```

没有 ONNX Runtime SDK 时，可用 `-DBALANCE_CORE_ONLY=ON` 构建观测和协议测试。`--config FILE` 可替换部署配置。配置中的 `model` 和 `policy_config` 路径相对于该配置文件所在目录。两者应始终指向同次训练导出的文件。

## 策略契约

- `policy/deploy.yaml` 在启动时校验。当前 ONNX 图为 `Gemm/Elu` actor，输入 `obs` 为 `float32[1,52]`，输出 `actions` 为 `float32[1,2]`。程序在 ONNX Runtime 加载时检查 dtype 和 shape。
- 姿态四元数使用 `[w,x,y,z]`。适配器把 IMU 的 roll/pitch/yaw 解释为 `R_WI = Rz(yaw) Ry(pitch) Rx(roll)`，将 IMU 坐标转换到世界坐标。配置的 `imu_from_body_wxyz` 表示 `R_IB`，将车体坐标转换到 IMU 坐标。于是 `R_WB = R_WI R_IB`，重力用 `R_WB.T * [0,0,-1]`，IMU 角速度用 `R_IB.T` 转到车体后再转 rad/s。
- 观测按重力、角速度、轮速、速度命令和上一动作的顺序拼接。每项独立保存四帧，按旧到新排列。角速度乘 `0.2`，轮速乘 `0.1`。第一次有效观测填满缓存，停机或故障后重新初始化，上一动作从零开始。
- 输出和轮速观测按 `[left_joint,right_joint]` 排列。当前 `JointVelocityAction` 使用 `action = clip(raw, -1, 1)`，轮速目标为 `29 * action` rad/s。`last_action` 保存限幅后的无量纲动作。仿真速度伺服参数由仿真使用，部署直接发送驱动器速度目标。
- 旧的 `JointEffortAction` 仍可使用。它保存原始动作，按 `clamp(raw * 0.15, -0.15, 0.15)` 得到 N·m。实车配置的 `motor_protocol` 必须与策略动作类型匹配。
- 样例将命令限制为零，作为静止平衡的初始部署设定。实测后可分别设置 `commands.vy`、`commands.wz` 的范围，`vx` 固定为 0。速度设定保持到下次更新或撤销使能。

## 硬件接口与启停

可以先在样例配置下检查串口，以下命令仅采集 IMU 或发送电机位置查询 `0x74`。确认串口未被其他程序使用。这里的电机 ID `1` 和 `2` 来自原串口测试的默认值，仅作为查询候选。IMU 安装四元数填好后，探测输出会附带车体坐标系的重力、角速度和倾角。

```sh
./build/balance_car --probe-imu --steps 8
./build/balance_car --probe-motor 1 --probe-motor 2
```

`deployment.example.yaml` 已记录本车的硬件确认和零电流验证结果。更换硬件时，需重新核对下列参数。

- IMU 串口、波特率、输出帧 `0x52/0x53`、姿态旋转和陀螺仪轴约定、实际安装四元数。需用直立及已知方向倾斜验证姿态和陀螺仪同轴同向。
- 左右关节各自的电机 ID 和方向。`motor_uart_speed_v1` 以 `encoder_sign` 统一反馈和速度指令的关节方向，协议设定值为 `round(rad/s * 60 / (2π) * 10 * encoder_sign)`。`motor_speed_accel_raw` 默认 `0`，对应已采集的速度环试验配置。
- `motor_uart_current_v1` 使用 `torque_sign`、`joint_kt_nm_per_amp`、电流满量程和电流上限，通过 `I = tau / Kt` 得到电流指令。
- 使能顺序为 `失能 → 开启断联保护 → 选择电流模式 → 写零电流 → 使能`。速度策略随后切两轮到速度环，通过 `0x75/0x76` 确认两轮均为 `0x02`，再等两轮有效反馈。断联保护使用 `0x10` 开启，驱动器无信息超过约 3 秒停止动作。软件动作超时默认 60 ms。

若协议或使能顺序不同，实现 `deploy/uart.hpp` 中的 `MotorIo` 接口并在电机进程接入该适配器，IMU 则使用同文件的 `ImuSample` 约定。确认配置后，以同一用户启动程序并通过本地控制接口操作。电机输出只有在显式 `arm`、姿态满足条件及双轮反馈有效后才进入策略控制。

先在车架固定、两轮离地且有可操作断电开关时运行 `./build/balance_car --bench-zero-motors`。该测试执行和策略相同的使能顺序，只发送零设定值，检查两轮反馈及最终失能回执。

使用 `ctl arm` 进入连续策略控制，使用 `ctl disarm` 停止输出。`ctl arm-for MS` 支持 100 到 120000 ms，从进入策略控制开始计时，期满后发送零设定值和失能帧。`ctl telemetry` 可查看两轮轮速、电流、温度、反馈年龄和车体倾角。速度模式的电流由驱动器内部闭环决定。

```sh
./build/balance_car --config deployment.example.yaml --hardware
./build/balance_car --config deployment.example.yaml ctl status
./build/balance_car --config deployment.example.yaml ctl arm
./build/balance_car --config deployment.example.yaml ctl cmd 0.0 0.0
./build/balance_car --config deployment.example.yaml ctl disarm
./build/balance_car --config deployment.example.yaml ctl estop
./build/balance_car --config deployment.example.yaml ctl stop
```

若四路数据均未过期、IMU 两帧同步而轮速与 IMU 暂时超出同步窗口，策略跳过一轮推理，沿用上次有效指令且保留它的原始到期时间。`ctl status` 的 `sensor_holds` 记录这种情况。下一轮仍不同步，或任何传感器过期、倾角越界、驱动故障或推理失败时，程序锁存故障并撤销输出。软件急停同样锁存，重启后需重新使能。电机 UART 故障时零设定值和失能属于尽力发送。电机进程退出或串口断开时，驱动器自身的保护按设备资料需约 3 秒。传感器时间戳取自系统收到串口字节的时刻。

## 验证范围

`balance_core` 测试覆盖 52 项历史索引、动作限幅、轮速与电流编码，以及传感器故障。`policy_dry_run` 运行实际 ONNX，打印五项观测历史、原始动作和目标。`uart_control_simulation` 用固定测试模型和虚拟串口检查速度和力矩两种下发路径、模式确认及停机流程。
