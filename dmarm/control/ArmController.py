"""机械臂 MIT 重力补偿和 PV 预设位目标。"""

from .Robot_UR import six_values


class ArmController:
    def __init__(self, home, gravity_gain, gravity_axes, *, arm_model):
        self.home = six_values("预设角", home)
        self.arm_model = arm_model
        self.gravity_gain = six_values("重力补偿倍率", gravity_gain)
        self.gravity_axes = six_values("重力补偿轴", gravity_axes)
        self.gravity_on = False

    def motor_home(self, motors):
        """核对预设位的六轴电机角。"""
        return self.checked_motor_targets(self.home, motors)

    def checked_motor_targets(self, angles, motors):
        """逐轴核对电机目标角（rad）与实际位置量程。"""
        targets = self.motor_targets(angles)
        for node, target in targets.items():
            if abs(target) > motors[node].max_position:
                raise ValueError(f"J{node} 目标超出电机位置量程")
        return targets

    @staticmethod
    def motor_targets(angles):
        return dict(enumerate(six_values("目标角（rad）", angles), 1))

    def gravity_commands(self, feedback):
        return self.motor_gravity([f.position for f in feedback])

    def motor_gravity(self, angles):
        """由六轴电机角（rad）计算应用补偿倍率和轴开关后的电机重力矩（N·m）。"""
        return self.arm_model.motor_gravity(angles) * self.gravity_gain * self.gravity_axes
