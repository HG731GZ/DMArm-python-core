"""DMArm 主端程序与项目资源的根目录。"""

from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parents[1]
ARM_MODEL_URDF = PROJECT_DIR / "ur_master_arm_compact" / "ur_master_arm_compact.urdf"
