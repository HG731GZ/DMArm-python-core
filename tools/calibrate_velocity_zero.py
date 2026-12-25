"""先支撑好主臂并释放 CAN FD 通道，再采集六轴 MIT 空指令反馈。"""

from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dmarm import PROJECT_DIR
from dmarm.canfd.VelocityCalibration import calibrate
from main import CANFD_USE_TX_QUEUE, VELOCITY_CALIBRATION_PATH, create_can_bus


if __name__ == "__main__":
    calibrate(create_can_bus(raw_velocity=True), queued_cycles=CANFD_USE_TX_QUEUE,
              calibration_path=VELOCITY_CALIBRATION_PATH, output_dir=PROJECT_DIR / "logs" / "velocity_calibration")
