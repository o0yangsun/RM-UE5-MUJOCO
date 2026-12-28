"""底盘 + 机械臂控制（发布端侧）。

控制包（UE -> 发布端，UDP）: "<4s H 6f" = magic 'RMCL', uint16 按键位, 6 个关节目标角(rad)

按键位: bit0 W 前  bit1 S 后  bit2 A 左  bit3 D 右  bit4 Q 左转  bit5 E 右转

底盘实现（详见 docs/18_全向与闭环控制.md）:
  · 平移 = 速度级全向控制：按车体坐标系给 vx/vy，与车体朝向解耦（可斜向、可横移）
  · 转向 = 物理轮差速前馈 + 角速度闭环（用实测偏航率反馈）

为什么平移不做成纯轮驱动：本模型的轮胎碰撞体是光滑圆柱，MuJoCo 各向同性摩擦下无法横向滚动
（实测侧移 0.05 m/s）。把视觉滚子改成可自转的碰撞 body 后实测反而丧失驱动力
（vx 0.47 -> 0.023 m/s），故采用速度级方案，详见文档。
"""
from __future__ import annotations

import struct
import math

import numpy as np

MAGIC = b"RMCL"
PACKET = struct.Struct("<4s H 6f")
PACKET_V2 = struct.Struct("<4s I 6f")
MAGIC_V2 = b"RMC2"

KEY_W, KEY_S, KEY_A, KEY_D, KEY_Q, KEY_E = (
    1 << 0, 1 << 1, 1 << 2, 1 << 3, 1 << 4, 1 << 5,
)
KEY_SPRINT = 1 << 15
KEY_SPAWN = 1 << 16
KEY_GENTLE = 1 << 20
KEY_RESCUE = 1 << 21
KEY_BITS = {"W": KEY_W, "S": KEY_S, "A": KEY_A, "D": KEY_D, "Q": KEY_Q, "E": KEY_E}

# ---- 速度参数 ----
V_MAX = 0.95          # m/s   前后
V_LAT = 0.80          # m/s   横移
W_MAX = 1.80          # rad/s 转向
WHEEL_R = 0.06        # m     轮胎半径
K_WHEEL = 1.0 / WHEEL_R
K_YAW_FF = 8.0 / 0.9061   # 轮速 / 偏航率（实测前馈）
YAW_KP = 2.2              # 角速度闭环增益（轮速 per rad/s 误差）
VEL_GAIN = 0.55           # 平移速度每步逼近目标的份额
YAW_RATE_CLAMP = 8.0      # rad/s 实测偏航率限幅
YAW_RATE_LP = 0.7         # 一阶低通系数（越大越平滑）
YAW_TORQUE_KP = 6.0       # N·m per rad/s 偏航力矩增益（主控制手段）
YAW_TORQUE_MAX = 15.0     # N·m 力矩限幅
STRAFE_YAW_DAMP = 0.0     # 保留位（闭环已接管转向）


def decode(pkt: bytes):
    if len(pkt)==PACKET_V2.size and pkt[:4]==MAGIC_V2:
        magic, keys, *joints = PACKET_V2.unpack(pkt)
    elif len(pkt)==PACKET.size and pkt[:4]==MAGIC:
        magic, keys, *joints = PACKET.unpack(pkt)
    else:
        return None
    if not all(map(math.isfinite, joints)):
        return None
    return int(keys), [float(x) for x in joints]


def encode(keys: int, joints) -> bytes:
    if keys>65535:
        return PACKET_V2.pack(MAGIC_V2,int(keys),*[float(x) for x in joints])
    return PACKET.pack(MAGIC, int(keys), *[float(x) for x in joints])


class CarController:
    def __init__(self, model, prefix: str = "robot/"):
        import mujoco

        self.mj = mujoco
        self.model = model
        self.prefix = prefix
        self._base_id = None

        def find(joint_name):
            for cand in (joint_name, prefix + joint_name):
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, cand)
                if jid >= 0:
                    return next((k for k in range(model.nu)
                                 if model.actuator_trnid[k][0] == jid), None)
            return None

        self.wheel_acts = [find(f"wheel_{w}_joint") for w in ("A0", "B1", "B2", "A3")]
        self.arm_acts = [find(f"Joint_{i}") for i in range(1, 7)]
        self.keys = 0
        self.joints = [0.0] * 6
        self._last_yaw = None
        self._last_time = 0.0
        self.yaw_rate = 0.0        # 实测偏航率，调试/日志用
        self.vx_meas = 0.0
        self.vy_meas = 0.0

    @staticmethod
    def _yaw(q):
        w, x, y, z = q
        return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def apply(self, data, keys: int, joints) -> None:
        self.keys = keys
        self.joints = joints

        fwd = 1.0 * bool(keys & KEY_W) - 1.0 * bool(keys & KEY_S)
        lat = 1.0 * bool(keys & KEY_A) - 1.0 * bool(keys & KEY_D)
        yaw_cmd = 1.0 * bool(keys & KEY_Q) - 1.0 * bool(keys & KEY_E)

        vx, vy, wz = fwd * V_MAX, lat * V_LAT, yaw_cmd * W_MAX

        # --- 实测偏航率（四元数差分）---
        yaw_now = self._yaw(data.qpos[3:7])
        if self._last_yaw is not None:
            dt = max(1e-3, data.time - self._last_time)
            d = yaw_now - self._last_yaw
            r = ((d + np.pi) % (2 * np.pi) - np.pi) / dt
            if not np.isfinite(r):
                r = 0.0
            # 接触抖动会让差分出尖峰（实测出现过 2500 rad/s），先限幅再一阶滤波
            r = max(-YAW_RATE_CLAMP, min(YAW_RATE_CLAMP, r))
            self.yaw_rate = YAW_RATE_LP * self.yaw_rate + (1.0 - YAW_RATE_LP) * r
        self._last_yaw = yaw_now
        self._last_time = float(data.time)

        # --- 转向：前馈 + 角速度闭环 ---
        s_a = vx * K_WHEEL
        s_b = -(K_YAW_FF * wz + YAW_KP * (wz - self.yaw_rate))
        for k, sign in zip(self.wheel_acts, (1, -1, 1, -1)):
            if k is not None:
                data.ctrl[k] = s_a + sign * s_b

        # --- 偏航力矩主控：横移时轮子拖拽会带转车身，靠力矩把偏航锁在目标上 ---
        base_id = getattr(self, "_base_id", None)
        if base_id is None:
            for cand in ("base_link", self.prefix + "base_link"):
                bid = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_BODY, cand)
                if bid >= 0:
                    base_id = bid
                    break
            self._base_id = base_id
        if base_id is not None and base_id > 0:
            tau = YAW_TORQUE_KP * (wz - self.yaw_rate)
            tau = max(-YAW_TORQUE_MAX, min(YAW_TORQUE_MAX, tau))
            data.xfrc_applied[base_id, 3:6] = 0.0
            data.xfrc_applied[base_id, 5] = tau

        # --- 平移：速度级全向（车体坐标 -> 世界坐标），与朝向解耦 ---
        c, s = np.cos(yaw_now), np.sin(yaw_now)
        tgt = np.array([c * vx - s * vy, s * vx + c * vy])
        data.qvel[:2] += (tgt - data.qvel[:2]) * VEL_GAIN
        self.vx_meas = float(data.qvel[0])
        self.vy_meas = float(data.qvel[1])

        # --- 机械臂 ---
        for k, v in zip(self.arm_acts, joints):
            if k is not None:
                data.ctrl[k] = v
