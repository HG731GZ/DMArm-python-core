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
- 装配预览、姿态计算和重力补偿固定使用[示教器模型](ur_master_arm_compact/ur_master_arm_compact.urdf)。节点 7 离线时仍按装有示教器的质量和质心计算重力矩。
- “连续读取失能姿态”在失能状态下更新姿态。灰色模型为装配预览，蓝色为根据六轴实测位置计算的姿态。左键拖动旋转，滚轮缩放，双击恢复视角。
- “电机设定”保留整臂使能、失能、清错、周期收发、六轴 MIT / PV、逐轴锁定与释放、零位设定、重力补偿和回预设位。夹钳区保留 MIT / PVT 和本机测量值。夹持力由夹钳电机力矩折算，仅供显示。
- “回预设位”会切换到六轴 PV 并移动到 `UR_HOME_RAD`，同时将重力补偿开关置为开启。补偿只作用于 MIT 轴。换入 PV 锁定时使用实测电机位置。
- **停止发送后电机仍可保持使能。** 关闭设备只释放通信通道。需要失能时使用“整臂失能”，核对各节点状态回读及收发记录。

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

[Robot_UR.py](dmarm/control/Robot_UR.py) 将电机读数转换为连续 DH 角和角速度，J3 反向，其余五轴同向。关节表角度使用度，计算接口使用 rad 和 rad/s。表中的重力矩是倍率前的电机侧模型值。[ArmController.py](dmarm/control/ArmController.py) 处理逐轴重力补偿和预设角换算。界面与控制线程各自持有独立的 `ArmModel` 实例。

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
- 需要六轴 MIT 超速保护时，启动前调用 `bus.device.set_joint_speed_limits(limits, Robot_UR.ratio)` 设置六轴限速（rad/s），在相应批次传 `guard_mit_speed=True`。收发进程在首帧前及每帧状态反馈时核对速度，越限时递增 `bus.latest.overspeed_generation`、整批下发失能并逐轴回读。未指定的批次沿用原控制流程。
- `ArmModel.dh6_jacobian_t(q_dh)` 返回 DH6 局部雅可比转置。

### 扩展六轴控制

- 每次回读电机量程后，可按轴调用 `bounds = motor.torque_bounds(limit)` 计算向内取整的 MIT 力矩码区间。`limit` 是正的电机侧总力矩上限（N·m），不得超过电机软件输出上限。零增益控制用 `motor.encode_mit(0, 0, torque, 0, 0, torque_bounds=bounds)` 限制包含前馈的总指令。省略关键字时沿用电机原有输出范围。`encode_mit_offset(base_torque, offset, offset_limit)` 仍限制相对基础力矩的增量。
- 在控制线程确认六轴反馈后调用 `current_joint_sample()`，可读取同一轮 `JointSample`。按 J1～J6 排列的 `feedback` 和 `times` 分别保存电机反馈和主机接收时刻（s）。`sampled_at` 为收齐时刻，`oldest_at` 为最早反馈时刻。逐轴积分用各自的时间差，整批指令有效期从 `oldest_at` 起算。
- `latest_state()` 默认用较新的已确认收发结果刷新运动数据。若业务状态与指令必须保持同批，可在派生线程中重写 `allow_latest_motion(state)` 并在相应阶段返回 `False`。原有的指令过期和示教器反馈时限检查仍生效。
- `ArmController.checked_motor_targets(angles, motors)` 将六轴 DH 角（rad）换算成按节点编号索引的电机位置并核对量程。`ArmController.motor_gravity(angles)` 根据同一组 DH 角返回应用逐轴开关和倍率后的电机重力矩（N·m）。

### 复用本机主窗

使用相同本机控件的项目可继承 [MainWindow](dmarm/ui/MainWindow.py)，将 `form_class` 指向自己的 `Ui_Form1`。设备开关、零位对话框、三维模型、状态表和定时刷新由基类处理。扩展窗口可在 `start_worker()` 启动前读取控制参数，通过 `refresh_motion_controls()` 更新操作权限，并在 `show_commands()` 中按同一份快照追加显示列。

## 维护

- 修改 [Form1.ui](dmarm/ui/Form1.ui) 或 [ZeroDialog.ui](dmarm/ui/ZeroDialog.ui) 后，在根目录用当前解释器运行 `python tools/generate_ui.py`，再调整窗口绑定。
- [velocity_calibration.json](config/velocity_calibration.json) 沿用原机六轴速度零偏和死区。更换机械臂时要核对量程及标定参数。[静止标定工具](tools/calibrate_velocity_zero.py) 调用[标定模块](dmarm/canfd/VelocityCalibration.py)，会占用设备、使能六轴并发送 MIT 空指令，正常采样结束时停发并保留使能。只在已支撑机械臂并安排实机标定时运行。
