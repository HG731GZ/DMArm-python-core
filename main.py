"""DMArm Core 的运行参数和 PyQt5 入口。选择 dmarm 解释器后直接运行本文件。"""

from math import pi
import sys

from dmarm import PROJECT_DIR
from dmarm.canfd.CanConfig import VELOCITY_CALIBRATION_FILE, create_joint_can_bus
from dmarm.canfd.CanWorker import CanWorker
from dmarm.control.ArmController import ArmController
from dmarm.control.Robot_UR import ArmModel


CANFD_USE_TX_QUEUE = True  # CAN FD 周期发送方式，True 为队列发送，False 为直接批发
POSE_PERIOD_S = 0.10  # 连续读取失能姿态的轮间隔，单位 s
UI_REFRESH_MS = 10  # 界面快照刷新间隔，单位 ms
POSE_DISPLAY_MS = 50  # 姿态图、关节表及电机反馈的显示间隔，单位 ms
ARM_MODEL_PATH = PROJECT_DIR / "ur_master_arm_compact" / "ur_master_arm_compact.urdf"  # 示教器装配模型
PYTHON_SWITCH_INTERVAL_S = 0.00025  # 主进程中控制和界面线程的切换间隔，单位 s

# 按 J1～J6 排列，False 关闭该轴的重力分量，重启主窗生效。
GRAVITY_AXES = (True, True, True, True, True, True)
GRAVITY_GAIN = (1.0, 1.05, 1.05, 1.1, 1.05, 1.0)  # J1～J6 的电机侧重力补偿系数，无量纲，1.0 表示使用模型原值

VELOCITY_CALIBRATION_ENABLED = True  # 六轴反馈速度 v 的零偏和死区开关，位置差分估速独立运行
VELOCITY_CALIBRATION_PATH = VELOCITY_CALIBRATION_FILE  # 静止标定脚本写入，打开 CAN FD 时读取

UR_HOME_RAD = (-pi / 2, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0)  # DH 预设关节角，单位 rad
PV_SPEED_LIMIT_RAD_S = 0.5  # PV 位置指令的速度上限，单位 rad/s


def create_can_bus(*, raw_velocity=False):
    """主窗口和静止标定使用相同的设备配置和周期收发进程。"""
    return create_joint_can_bus(VELOCITY_CALIBRATION_PATH, VELOCITY_CALIBRATION_ENABLED, raw_velocity=raw_velocity)


def create_worker(*, listen_only, limits_warning):
    """按本项目参数构建控制线程。调用 start() 才会打开设备，量程差异通过回调报告。"""
    controller = ArmController(UR_HOME_RAD, GRAVITY_GAIN, GRAVITY_AXES, arm_model=ArmModel.from_urdf(ARM_MODEL_PATH))
    return CanWorker(
        create_can_bus(), listen_only, speed_limit=PV_SPEED_LIMIT_RAD_S, pose_period=POSE_PERIOD_S,
        queued_cycles=CANFD_USE_TX_QUEUE, controller=controller, limits_warning=limits_warning,
    )


def main():
    # 仅图形入口加载 Qt，标定工具和 CAN FD 收发子进程不创建界面。
    from PyQt5 import QtWidgets

    from dmarm.ui.MainWindow import MainWindow

    sys.setswitchinterval(PYTHON_SWITCH_INTERVAL_S)
    app = QtWidgets.QApplication(sys.argv)
    try:
        window = MainWindow(create_worker, ARM_MODEL_PATH, UI_REFRESH_MS, POSE_DISPLAY_MS)
    except (OSError, ValueError) as error:
        QtWidgets.QMessageBox.critical(None, "机械臂控制启动失败", str(error))
        return 1
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
