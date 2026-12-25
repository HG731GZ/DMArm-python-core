# DMArm-python-core

Windows x64 上的本机机械臂驱动和 PyQt5 控制台。六个关节使用 CAN FD，节点 7 为可拆卸的末端示教器。启动、显示装配和控制机械臂所需的代码、模型、标定参数及 ZLG 运行库均在本目录。

## 启动

在 PyCharm 打开本目录，选择 `dmarm` 解释器，运行 [main.py](main.py)。也可以在已激活的 `dmarm` 环境运行 `python main.py`。启动窗口只预览装配，点击“打开设备”才访问 CAN FD。

如需在另一台 Windows x64 电脑创建环境，可在本目录的 Anaconda PowerShell 中运行以下命令。

```powershell
conda create -n dmarm -c conda-forge python=3.10 pinocchio-python=4.1.0 pip
conda activate dmarm
python -m pip install -r requirements.txt
python main.py
```

设备型号沿用 USBCANFD-100U-mini，默认设备 0、通道 0，仲裁段 1 Mbit/s、数据段 5 Mbit/s。厂商 DLL、设备配置和许可文件在 [vendor/zlgcan_x64](vendor/zlgcan_x64/)。

## 界面和本机操作

- 勾选“只听”后打开设备，仅接收报文。正常打开会读取模式、量程和电机状态。“刷新状态”会重新探测示教器。
- 零位预览、实测姿态和重力补偿共用 `main.py` 的 `ARM_MODEL_PATH`。默认的[六轴模型](ur_master_arm_compact/ur_master_arm_compact.urdf)包含示教器，节点 7 离线时仍按该模型的质量和质心计算重力矩。
- “连续读取失能姿态”在失能状态下更新姿态。灰色模型为六个电机位置均为零时的姿态，蓝色为根据六轴实测位置计算的姿态。左键拖动旋转，滚轮缩放，双击恢复视角。
- “电机设定”保留整臂使能、失能、清错、周期收发、六轴 MIT / PV、逐轴锁定与释放、零位设定、重力补偿和回预设位。夹钳区保留 MIT / PVT 和本机测量值。夹持力由夹钳电机力矩折算，仅供显示。
- “回预设位”会切换到六轴 PV 并移动到 `UR_HOME_RAD` 指定的电机角，同时开启重力补偿开关。当前预设位依次为 −90°、−90°、+90°、−90°、+90°、0°。补偿只作用于 MIT 轴。换入 PV 锁定时使用实测电机位置。
- **停止发送后电机仍可保持使能。** 关闭设备只释放通信通道。需要失能时使用“整臂失能”，核对各节点状态回读及收发记录。

## 模型与电机坐标

六轴的位置、速度、目标角和重力矩都按电机节点 J1～J6 排列。关节表角度使用度，计算接口使用 rad 和 rad/s。连续角保留实际圈数，[Robot_UR.py](dmarm/control/Robot_UR.py) 仅在交给 Pinocchio 计算时用 `pin.integrate` 构造模型配置。界面与控制线程各自持有独立的 `ArmModel` 实例。

当前模型已把 J2、J4 的装配角写入关节 `origin`，J3 的局部轴为 `0 0 -1`。J3 电机角增大时，模型绕该轴正转。关节表的 J3 角度和速度与电机反馈同号，原来的回位电机目标保持不变。更换模型文件不会向电机写入零位。

同类机械臂可直接更换 [main.py](main.py) 的 `ARM_MODEL_PATH` 并重启。制作 URDF 时遵循以下约定。

1. 从基座到末端依次为六个单自由度转动关节，顺序对应节点 1～6。关节名和连杆名自定，允许固定连杆。
2. 电机反馈为关节输出角。用各关节的 `origin` 定义该轴电机读数为零时的父子连杆位姿，按右手定则使 `axis` 正向与读数增大方向一致。安装角可以是任意角度。
3. 在连杆系下定义质量、质心、惯量和外观。当前预览器使用以米为单位的二进制 STL 网格，文件路径相对于 URDF，颜色取自模型顶层的具名材质。基座为 URDF 根坐标系，末端为第六个活动关节的坐标系。

换机时需单独核对电机型号及量程、实际设零位置、预设位、重力补偿倍率和速度标定。若反馈是额外减速器之前的电机转子角，需先在驱动侧完成传动换算。

## 接入其他程序

[main.py](main.py) 集中保存常调参数，只有图形入口导入 Qt。可直接导入 `create_worker`，也可以单独使用 [dmarm/canfd](dmarm/canfd/) 和 [dmarm/control](dmarm/control/)。

| 接口 | 用途 |
| --- | --- |
| `create_worker(listen_only=..., limits_warning=...)` | 创建控制线程。量程不符时在工作线程调用 `limits_warning(message)`。构造时加载配置和模型，调用 `start()` 后才打开设备。 |
| `worker.submit(action, nodes=())` | 异步投递操作，返回值表示是否入队。动作名及参数可对照 [MainWindow.py](dmarm/ui/MainWindow.py) 和 [CanWorker.py](dmarm/canfd/CanWorker.py) 的 `dispatch`。 |
| `worker.snapshot()` | 返回状态快照和自上次获取以来的事件，并取走这些事件。执行结果以回读为准。 |
| `worker.latest_state()` | 读取最近确认的状态，保留事件。周期指令过期时可返回 `None`。 |
| `worker.can_close()` | 判断是否能提交 `close`。关闭请求入队后用 `join()` 等待控制线程退出。 |

Windows 使用 `spawn` 创建 CAN FD 收发子进程。独立脚本启动线程的代码放在 `if __name__ == "__main__":` 下。[CanProcess.py](dmarm/canfd/CanProcess.py) 负责周期调度、指令时限和停机处理，[USBCANFD.py](dmarm/canfd/USBCANFD.py) 负责收发、模式核对和失能确认，[DMMotor.py](dmarm/canfd/DMMotor.py) 负责电机帧编解码。设备索引、时限、夹钳发送间隔和软件输出上限见 [CanConfig.py](dmarm/canfd/CanConfig.py)。

用 `Robot_UR.joint_state(feedback)` 取得六轴电机角和角速度，直接传给 `ArmModel.pose(angles, velocity)`。快照的 `T10`～`T60` 为各活动关节相对 URDF 基座的位姿。`Tau_G_Motor` 和关节表的重力矩均为倍率前的电机侧模型值。

**旧版调用方迁移**　实时反馈直接使用电机读数，去掉 J3 取反和 J2、J4 装配角偏移。若目标或轨迹按本机旧版 DH 角保存，导入时只需将其中的 J3 角度转换一次符号。当前模型的位姿原点由 J1 中心移至基座底面，六个关节的 Z 坐标均比旧控制系高 0.0995 m。`T20`、`T30` 的朝向直接采用连杆系，已去掉局部 Z 轴的额外半周旋转。

### 作为 Git 子模块使用

在使用方的项目根目录执行 `git submodule add -b main https://github.com/HG731GZ/DMArm-python-core.git core`。主项目记录选用的 core 提交，其他工作区用 `git submodule update --init core` 取回该版本。引用 `core/requirements.txt` 安装依赖，Pinocchio 仍由 conda 安装。

当子模块目录名为 `core` 时，使用方统一从 `core.dmarm` 导入，DLL 和示教器装配路径均以子模块为基准。下面的代码只加载配置和模型。

```python
from core.dmarm import ARM_MODEL_URDF
from core.dmarm.canfd.CanConfig import create_joint_can_bus, VELOCITY_CALIBRATION_FILE
from core.dmarm.control.Robot_UR import ArmModel

bus = create_joint_can_bus(VELOCITY_CALIBRATION_FILE, apply_correction=True)
model = ArmModel.from_urdf(ARM_MODEL_URDF)
```

- `create_joint_can_bus` 接受使用方的标定文件路径。`create_raw_can_bus` 省去速度零偏校正，可指定位置估速参数和派生自 `CanSession` 的会话类。会话类定义在模块顶层，供 Windows 收发子进程导入。逐帧记录可在子进程中设置 `self.bus.on_feedback`，回调接收电机对象。
- 派生自 `CanWorker` 的控制线程可重写 `make_snapshot` 追加状态字段，在 `cycle` 中依次调用 `refresh_cycle_feedback()`、计算目标、`send_targets(sampled_at, ...)`。可用 `expires_at` 指定更早的 `perf_counter()` 截止时刻（秒），用 `wait_applied=True` 等待本批实际收发确认。
- 需要六轴 MIT 超速保护时，启动前调用 `bus.device.set_joint_speed_limits(limits)` 设置六轴限速（rad/s），在相应批次传 `guard_mit_speed=True`。收发进程在首帧前及每帧状态反馈时核对速度，越限时递增 `bus.latest.overspeed_generation`、整批下发失能并逐轴回读。未指定的批次沿用原控制流程。
- `ArmModel.end_jacobian_t(angles)` 返回末关节局部雅可比转置。输入为六轴电机角，矩阵的行对应电机节点，前三列对应局部力，后三列对应局部力矩。

### 扩展六轴控制

- 每次回读电机量程后，可按轴调用 `bounds = motor.torque_bounds(limit)` 计算向内取整的 MIT 力矩码区间。`limit` 是正的电机侧总力矩上限（N·m），不得超过电机软件输出上限。零增益控制用 `motor.encode_mit(0, 0, torque, 0, 0, torque_bounds=bounds)` 限制包含前馈的总指令。省略关键字时沿用电机原有输出范围。`encode_mit_offset(base_torque, offset, offset_limit)` 仍限制相对基础力矩的增量。
- 在控制线程确认六轴反馈后调用 `current_joint_sample()`，可读取同一轮 `JointSample`。按 J1～J6 排列的 `feedback` 和 `times` 分别保存电机反馈和主机接收时刻（s）。`sampled_at` 为收齐时刻，`oldest_at` 为最早反馈时刻。逐轴积分用各自的时间差，整批指令有效期从 `oldest_at` 起算。
- `latest_state()` 默认用较新的已确认收发结果刷新运动数据。若业务状态与指令必须保持同批，可在派生线程中重写 `allow_latest_motion(state)` 并在相应阶段返回 `False`。原有的指令过期和示教器反馈时限检查仍生效。
- [ArmController.py](dmarm/control/ArmController.py) 中的 `checked_motor_targets(angles, motors)` 逐轴核对目标电机角（rad）与量程，返回按节点编号索引的电机位置。`motor_gravity(angles)` 根据同一组电机角返回应用逐轴开关和倍率后的电机重力矩（N·m）。

### 复用本机主窗

使用相同本机控件的项目可继承 [MainWindow](dmarm/ui/MainWindow.py)，将 `form_class` 指向自己的 `Ui_Form1`。设备开关、零位对话框、三维模型、状态表和定时刷新由基类处理。扩展窗口可在 `start_worker()` 启动前读取控制参数，通过 `refresh_motion_controls()` 更新操作权限，并在 `show_commands()` 中按同一份快照追加显示列。

## 维护

- 修改 [Form1.ui](dmarm/ui/Form1.ui) 或 [ZeroDialog.ui](dmarm/ui/ZeroDialog.ui) 后，在根目录用当前解释器运行 `python tools/generate_ui.py`，再调整窗口绑定。
- [velocity_calibration.json](config/velocity_calibration.json) 沿用原机六轴速度零偏和死区。更换机械臂时要核对量程及标定参数。[静止标定工具](tools/calibrate_velocity_zero.py) 调用[标定模块](dmarm/canfd/VelocityCalibration.py)，会占用设备、使能六轴并发送 MIT 空指令，正常采样结束时停发并保留使能。只在已支撑机械臂并安排实机标定时运行。
