"""六轴电机坐标下的姿态快照和 Pinocchio 刚体模型。"""

import numpy as np
import pinocchio as pin


def six_values(name, values):
    """按电机节点顺序读取六个有限值。"""
    result = np.asarray(values, dtype=float)
    if result.shape != (6,) or not np.isfinite(result).all():
        raise ValueError(f"{name} 须按 J1～J6 填写六个有限值")
    return result


class Robot_UR:
    """保存连续电机角、角速度、各关节相对基座的位姿和电机重力矩。"""

    def __init__(self, angles, velocity, cad_poses, motor_gravity):
        self.Angle = np.array(angles, dtype=float, copy=True)
        self.Velocity = six_values("关节角速度（rad/s）", velocity).copy()
        self.cad_poses = cad_poses
        self.transforms = cad_poses[1:]
        self.T10, self.T20, self.T30, self.T40, self.T50, self.T60 = self.transforms
        self.Tau_G_Motor = motor_gravity

    @staticmethod
    def joint_velocity(feedback):
        """读取电机反馈角速度（rad/s）。"""
        return np.array([f.velocity for f in feedback])

    @classmethod
    def joint_state(cls, feedback):
        """原样保留电机反馈的方向和圈数。"""
        return np.array([f.position for f in feedback]), cls.joint_velocity(feedback)


class ArmModel:
    """每个计算线程独立持有一套装配模型和 Pinocchio 计算数据。"""

    @classmethod
    def from_urdf(cls, path):
        return cls(pin.buildModelFromUrdf(str(path)))

    def __init__(self, model):
        if list(model.parents)[1:] != list(range(6)) or model.nv != 6:
            raise ValueError("URDF 需要从基座到末端依次对应 J1～J6 的六个单自由度串联关节")
        self.model = model
        model.gravity.linear = np.array((0., 0., -9.80665))
        self.neutral = pin.neutral(model)
        self.data = model.createData()
        self.assembly = self._joint_poses(self.neutral)
        # 单自由度关节的运动子空间后三项是角速度轴，移动关节不能接收电机角。
        for node in range(1, model.njoints):
            if not self.data.joints[node].S[3:].any():
                raise ValueError(f"URDF 中 J{node} 必须是转动关节")

    def configuration(self, angles):
        """由电机角（rad）构造配置。连续关节仅在 Pinocchio 内部用余弦和正弦表示。"""
        return pin.integrate(self.model, self.neutral, six_values("关节角（rad）", angles))

    def _joint_poses(self, config):
        """索引 0 为基座，索引 1～6 与电机节点一致。"""
        pin.forwardKinematics(self.model, self.data, config)
        return np.stack([pose.homogeneous for pose in self.data.oMi])

    def motor_gravity(self, angles):
        """按 URDF 关节正向计算倍率前的电机抗重力矩（N·m）。"""
        return pin.computeGeneralizedGravity(self.model, self.data, self.configuration(angles))

    def end_jacobian_t(self, angles):
        """末关节局部雅可比转置，行对应 J1～J6，前三列对应力，后三列对应力矩。"""
        config = self.configuration(angles)
        return pin.computeJointJacobian(self.model, self.data, config, self.model.njoints - 1).T

    def pose(self, angles, velocity):
        """从同一组电机角取得基座、关节位姿和电机力矩的独立快照。"""
        config = self.configuration(angles)
        poses = self._joint_poses(config)
        gravity = pin.computeGeneralizedGravity(self.model, self.data, config)
        return Robot_UR(angles, velocity, poses, gravity)
