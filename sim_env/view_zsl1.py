import json
import socket
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from input_controller import GamepadController, RLPolicyController

# 严格基于当前工作区定位官方 URDF 与 Mesh 目录（不修改任何原文件）
WORKSPACE_DIR = Path(__file__).resolve().parent.parent
DOG_PKG_DIR = WORKSPACE_DIR / "官方提供资料" / "智身四足机器人ZSL-1+URDF" / "DOG"
URDF_PATH = DOG_PKG_DIR / "urdf" / "DOG.urdf"
MESH_DIR = DOG_PKG_DIR / "meshes"

JOINT_ORDER = [
    "FL_ABAD_JOINT", "FL_HIP_JOINT", "FL_KNEE_JOINT",
    "FR_ABAD_JOINT", "FR_HIP_JOINT", "FR_KNEE_JOINT",
    "RL_ABAD_JOINT", "RL_HIP_JOINT", "RL_KNEE_JOINT",
    "RR_ABAD_JOINT", "RR_HIP_JOINT", "RR_KNEE_JOINT",
]

# 官方 SDK CmdCode 映射表（源自 zsibot_define.h）
OFFICIAL_CMD_CODES = {
    "stand": 0x7A,          # CMD_STAND_UP (站立)
    "sit_down": 0x6A,       # CMD_SIT_DOWN (趴下)
    "balance_stand": 0x9A,  # CMD_BALANCE_STAND_MODE (平衡站立)
    "lock": 0x9B,           # CMD_LOCK_MODE (锁定模式)
    "estop": 0x5A,          # CMD_EMERGENCY_STOP (紧急停止)
    "walk_slow": 0xAE,      # CMD_SLOW_SPEED (慢速行走)
    "walk_normal": 0xAF,    # CMD_NORMAL_SPEED (正常速度行走)
    "walk_fast": 0xB0,      # CMD_FAST_SPEED (快速行走)
    "greet": 0x04,          # CMD_GREET (招手/打招呼)
    "unload_squat": 0x0C,   # CMD_UNLOAD_SQUAT (卸货下蹲)
    "jump": 0x01,           # CMD_JUMP (原地跳跃)
    "forward_jump": 0x02,   # CMD_FORWARD_JUMP (前跳)
    "two_leg_stand": 0x05,  # CMD_TWO_LEG_STAND (双腿站立)
    "back_flip": 0x03,      # CMD_BACK_FLIP (后空翻)
}

LAB_REQUIRED_MODES = {"greet", "unload_squat", "jump", "forward_jump", "two_leg_stand", "back_flip"}

# 基准屈膝站立关节角（严格在 DOG.urdf 限位范围内）
STAND_Q = np.array([
    0.06, 0.72, -1.44,   # 左前腿 (FL)
   -0.06, 0.72, -1.44,   # 右前腿 (FR)
    0.06, 0.72, -1.44,   # 左后腿 (RL)
   -0.06, 0.72, -1.44,   # 右后腿 (RR)
], dtype=np.float64)

# 趴下姿态关节角
SIT_Q = np.array([
    0.08, 1.38, -2.58,
   -0.08, 1.38, -2.58,
    0.08, 1.38, -2.58,
   -0.08, 1.38, -2.58,
], dtype=np.float64)

# 卸货下蹲低姿关节角
UNLOAD_Q = np.array([
    0.10, 1.18, -2.26,
   -0.10, 1.18, -2.26,
    0.10, 1.18, -2.26,
   -0.10, 1.18, -2.26,
], dtype=np.float64)


class RealDogUdpBridge:
    """实机 UDP JSON 协议桥接器（192.168.234.1:8081），未连接真机时静默安全降级"""

    def __init__(self, ip: str = "192.168.234.1", port: int = 8081):
        self.ip = ip
        self.port = port
        self.enabled = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def send_json(self, payload: dict):
        if not self.enabled:
            return
        try:
            data = json.dumps(payload).encode("utf-8")
            self.sock.sendto(data, (self.ip, self.port))
        except OSError:
            pass

    def trigger_official_action(self, mode_key: str):
        if not self.enabled:
            return
        cmd_val = OFFICIAL_CMD_CODES.get(mode_key)
        if cmd_val is None:
            return
        if mode_key in LAB_REQUIRED_MODES:
            # 特技动作前先下发 CMD_ENTER_LAB_MODE (0xC1)
            self.send_json({"type": "cmd", "role": "remote", "cmd": 0xC1})
            time.sleep(0.03)
        if mode_key in {"walk_slow", "walk_normal", "walk_fast"}:
            self.send_json({"type": "cmd", "role": "remote", "cmd": 0x8A})  # CMD_MOVE_MODE
            time.sleep(0.02)
        self.send_json({"type": "cmd", "role": "remote", "cmd": cmd_val})


def build_mujoco_model() -> mujoco.MjModel:
    urdf_text = URDF_PATH.read_text(encoding="utf-8")
    mesh_dir_posix = MESH_DIR.as_posix() + "/"
    urdf_text = urdf_text.replace("package://DOG/meshes/", mesh_dir_posix)

    root = ET.fromstring(urdf_text)

    mujoco_node = ET.Element("mujoco")
    ET.SubElement(
        mujoco_node,
        "compiler",
        {
            "meshdir": MESH_DIR.as_posix(),
            "strippath": "false",
            "balanceinertia": "true",
            "discardvisual": "false",
        },
    )
    root.insert(0, mujoco_node)

    world_link = ET.Element("link", {"name": "world"})
    root.insert(1, world_link)

    base_joint = ET.Element("joint", {"name": "floating_base_joint", "type": "floating"})
    ET.SubElement(base_joint, "origin", {"xyz": "0 0 0.35", "rpy": "0 0 0"})
    ET.SubElement(base_joint, "parent", {"link": "world"})
    ET.SubElement(base_joint, "child", {"link": "BASE_LINK"})
    root.insert(2, base_joint)

    for joint in root.findall("joint"):
        if joint.attrib.get("type") == "revolute":
            dyn = joint.find("dynamics")
            if dyn is None:
                ET.SubElement(joint, "dynamics", {"damping": "1.8", "friction": "0.08"})

    patched_urdf = ET.tostring(root, encoding="unicode")
    temp_model = mujoco.MjModel.from_xml_string(patched_urdf)

    tmp_dir = Path(__file__).resolve().parent / "tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    mjcf_path = tmp_dir / "zsl1_generated.xml"
    mujoco.mj_saveLastXML(str(mjcf_path), temp_model)

    mjcf_root = ET.parse(mjcf_path).getroot()

    option = mjcf_root.find("option")
    if option is None:
        option = ET.SubElement(mjcf_root, "option")
    option.set("timestep", "0.002")
    option.set("iterations", "80")

    for geom in mjcf_root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")

    worldbody = mjcf_root.find("worldbody")

    for body in worldbody.iter("body"):
        if body.attrib.get("name") == "BASE_LINK":
            ET.SubElement(
                body,
                "geom",
                {
                    "name": "BASE_BOX_COL",
                    "type": "box",
                    "pos": "0 0 0",
                    "size": "0.17 0.075 0.042",
                    "contype": "1",
                    "conaffinity": "1",
                    "friction": "0.8 0.02 0.001",
                    "rgba": "0.2 0.8 0.3 0.0",
                },
            )
            break

    for leg_prefix in ["FL", "FR", "RL", "RR"]:
        knee_name = f"{leg_prefix}_KNEE_LINK"
        for body in worldbody.iter("body"):
            if body.attrib.get("name") == knee_name:
                ET.SubElement(
                    body,
                    "geom",
                    {
                        "name": f"{leg_prefix}_FOOT_SPHERE_COL",
                        "type": "sphere",
                        "pos": "0 0 -0.21366",
                        "size": "0.024",
                        "contype": "1",
                        "conaffinity": "1",
                        "friction": "1.2 0.02 0.001",
                        "solref": "0.015 1.0",
                        "rgba": "0.15 0.65 1.0 0.7",
                    },
                )

    asset = mjcf_root.find("asset")
    if asset is None:
        asset = ET.SubElement(mjcf_root, "asset")
    ET.SubElement(
        asset,
        "texture",
        {
            "name": "grid",
            "type": "2d",
            "builtin": "checker",
            "rgb1": "0.20 0.24 0.28",
            "rgb2": "0.30 0.34 0.38",
            "width": "512",
            "height": "512",
        },
    )
    ET.SubElement(
        asset,
        "material",
        {"name": "grid_mat", "texture": "grid", "texrepeat": "10 10", "reflectance": "0.0"},
    )

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": "floor",
            "type": "plane",
            "size": "0 0 0.05",
            "material": "grid_mat",
            "contype": "1",
            "conaffinity": "1",
            "friction": "1.2 0.02 0.001",
            "solref": "0.015 1.0",
        },
    )
    ET.SubElement(
        worldbody,
        "light",
        {"pos": "1 -1 3", "dir": "-0.3 0.3 -1", "diffuse": "0.95 0.95 0.95", "castshadow": "true"},
    )

    joint_ctrl_ranges = {
        "ABAD": "-0.4887 0.4887",
        "HIP": "-1.1519 2.967",
        "KNEE": "-2.723 -0.602",
    }
    actuator = ET.SubElement(mjcf_root, "actuator")
    for jname in JOINT_ORDER:
        jtype = jname.split("_")[1]
        ET.SubElement(
            actuator,
            "position",
            {
                "name": f"{jname}_act",
                "joint": jname,
                "kp": "185.0",
                "kv": "5.2",
                "ctrllimited": "true",
                "ctrlrange": joint_ctrl_ranges[jtype],
                "forcelimited": "true",
                "forcerange": "-120 120",
            },
        )

    final_xml = ET.tostring(mjcf_root, encoding="unicode")
    return mujoco.MjModel.from_xml_string(final_xml)


class SimState:
    def __init__(self):
        self.lock = threading.Lock()
        self.mode = "stand"
        self.mode_start_time = 0.0
        self.paused = False
        self.reset_flag = False
        self.running = True
        self.sim_time = 0.0
        self.height = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.joint_angles = np.zeros(12)
        self.udp_bridge = RealDogUdpBridge()
        # 键盘 / 手柄遥控与 RL 策略状态
        self.kb_vel = np.zeros(3, dtype=np.float64)
        self.pad_vel = np.zeros(3, dtype=np.float64)
        self.cmd_vel = np.zeros(3, dtype=np.float64)
        self.use_rl_policy = False
        self.rl_policy = RLPolicyController(STAND_Q)
        self.rl_status = "未加载（当前使用规则步态）"
        self.gamepad_status = "正在检测手柄..."


def quat_to_euler_deg(q):
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.degrees(np.arctan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (w * y - z * x)
    pitch = np.degrees(np.arcsin(np.clip(sinp, -1.0, 1.0)))
    return roll, pitch


def reset_robot(model: mujoco.MjModel, data: mujoco.MjData):
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 0.50]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    for idx, jname in enumerate(JOINT_ORDER):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        qadr = model.jnt_qposadr[jid]
        data.qpos[qadr] = STAND_Q[idx]
    data.ctrl[:] = STAND_Q
    mujoco.mj_kinematics(model, data)

    foot_gids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{p}_FOOT_SPHERE_COL")
        for p in ["FL", "FR", "RL", "RR"]
    ]
    min_foot_z = min(float(data.geom_xpos[gid][2]) for gid in foot_gids)
    data.qpos[2] -= (min_foot_z - 0.024)
    mujoco.mj_forward(model, data)


def _trot_gait(t: float, freq: float, lift: float, stride: float) -> np.ndarray:
    """对角小跑步态生成器（支持原地及前进推进）"""
    target = STAND_Q.copy()
    phase = 2.0 * np.pi * freq * t
    # A组: FL + RR; B组: FR + RL
    sin_a, cos_a = np.sin(phase), np.cos(phase)
    sin_b, cos_b = -sin_a, -cos_a

    lift_a = max(0.0, sin_a) * lift
    lift_b = max(0.0, sin_b) * lift

    # 抬腿收膝 + 前后摆动推进（摆动相向前迈腿，支撑相向后蹬地推动机身前进）
    target[[1, 10]] += lift_a + stride * cos_a
    target[[2, 11]] -= 1.85 * lift_a
    target[[4, 7]] += lift_b + stride * cos_b
    target[[5, 8]] -= 1.85 * lift_b
    return target


def _omni_trot_gait(t: float, vx: float, vy: float, wz: float) -> np.ndarray:
    """全向对角小跑步态生成器（支持前后 vx、横移 vy、原地转向 wz）"""
    speed = abs(vx) + abs(vy) + 0.5 * abs(wz)
    if speed < 0.03:
        return STAND_Q.copy()

    target = STAND_Q.copy()
    # 固定平稳步频避免变速时相位跳变，后退/横移时适当提高抬腿高度减少蹭地
    freq = 2.2
    base_lift = 0.28 if (vx < -0.05 or abs(vy) > 0.05) else 0.24
    lift = float(np.clip(base_lift + 0.08 * speed, 0.24, 0.36))
    phase = 2.0 * np.pi * freq * t

    sin_a, cos_a = np.sin(phase), np.cos(phase)
    sin_b, cos_b = -sin_a, -cos_a

    lift_a = max(0.0, sin_a) * lift
    lift_b = max(0.0, sin_b) * lift

    # 差速前后摆幅：左侧腿(FL/RL) 与 右侧腿(FR/RR) 按 wz 叠加差速
    # 后退(vx<0)时略微增大步幅增益并配合膝关节补偿，使后退更流畅
    vx_gain = 0.38 if vx < 0.0 else 0.32
    stride_l = float(np.clip(vx_gain * vx - 0.25 * wz, -0.34, 0.34))
    stride_r = float(np.clip(vx_gain * vx + 0.25 * wz, -0.34, 0.34))
    # 侧向摆幅：vy > 0 向左移，增大 ABAD 侧摆幅度以克服地面摩擦
    lat = float(np.clip(0.60 * vy, -0.24, 0.24))

    # A组: FL(0,1,2) + RR(9,10,11)
    target[0] += -lat * cos_a
    target[1] += lift_a + stride_l * cos_a
    target[2] -= 1.95 * lift_a + 0.25 * stride_l * cos_a
    target[9] += -lat * cos_a
    target[10] += lift_a + stride_r * cos_a
    target[11] -= 1.95 * lift_a + 0.25 * stride_r * cos_a

    # B组: FR(3,4,5) + RL(6,7,8)
    target[3] += -lat * cos_b
    target[4] += lift_b + stride_r * cos_b
    target[5] -= 1.95 * lift_b + 0.25 * stride_r * cos_b
    target[6] += -lat * cos_b
    target[7] += lift_b + stride_l * cos_b
    target[8] -= 1.95 * lift_b + 0.25 * stride_l * cos_b

    return target


def compute_target_joints(
    mode: str,
    t: float,
    dt_mode: float,
    roll_deg: float,
    pitch_deg: float,
    current_q: np.ndarray,
    cmd_vel: np.ndarray = None,
) -> np.ndarray:
    target = STAND_Q.copy()

    # 0. 键盘/手柄实时遥控模式
    if mode == "teleop":
        if cmd_vel is None:
            return target
        return _omni_trot_gait(t, float(cmd_vel[0]), float(cmd_vel[1]), float(cmd_vel[2]))

    # 1. 基础姿态与保护模式
    if mode == "stand":
        return target

    if mode == "sit_down":
        alpha = min(1.0, dt_mode / 1.2)
        return (1.0 - alpha) * STAND_Q + alpha * SIT_Q

    if mode == "unload_squat":
        alpha = min(1.0, dt_mode / 1.0)
        return (1.0 - alpha) * STAND_Q + alpha * UNLOAD_Q

    if mode == "lock" or mode == "estop":
        return current_q.copy()

    if mode == "balance_stand":
        # 平衡站立模式：通过前后/左右腿协同屈伸（HIP 与 KNEE 联动）实现闭环调平
        roll_rad = np.radians(roll_deg)
        pitch_rad = np.radians(pitch_deg)
        pitch_comp = float(np.clip(0.40 * pitch_rad, -0.25, 0.25))
        roll_comp = float(np.clip(0.35 * roll_rad, -0.22, 0.22))
        # 俯仰调平：低头(pitch>0)时前腿伸直、后腿微屈
        target[[1, 4]] -= pitch_comp
        target[[2, 5]] += 2.0 * pitch_comp
        target[[7, 10]] += pitch_comp
        target[[8, 11]] -= 2.0 * pitch_comp
        # 横滚调平：右倾(roll>0)时右腿伸直、左腿微屈
        target[[1, 7]] += roll_comp
        target[[2, 8]] -= 2.0 * roll_comp
        target[[4, 10]] -= roll_comp
        target[[5, 11]] += 2.0 * roll_comp
        return target

    # 2. 三档速度行走（慢 / 中 / 快）
    if mode == "walk_slow":
        return _trot_gait(t, freq=1.3, lift=0.22, stride=0.12)
    if mode == "walk_normal":
        return _trot_gait(t, freq=2.0, lift=0.28, stride=0.20)
    if mode == "walk_fast":
        return _trot_gait(t, freq=2.8, lift=0.34, stride=0.28)

    # 3. 实验室特技动作
    if mode == "greet":
        # 招手/打招呼：先微蹲后腿并右移重心（抬高前躯），再高抬左前腿(FL)向前上方挥手
        prep = min(1.0, dt_mode / 0.45)
        # 后腿微蹲让机身略微抬头，重心稳落在 FR-RL-RR 支撑三角内
        target[[7, 10]] = 0.72 + 0.35 * prep
        target[[8, 11]] = -1.44 - 0.65 * prep
        # 右前腿略微伸展支撑，支撑腿 ABAD 正偏将重心压向右侧
        target[4] = 0.72 - 0.08 * prep
        target[5] = -1.44 + 0.16 * prep
        target[[3, 6, 9]] += 0.10 * prep
        # 重心稳定后（0.25s 起）抬起左前腿向前上方挥手
        lift = float(np.clip((dt_mode - 0.25) / 0.45, 0.0, 1.0))
        target[0] = 0.06 + 0.12 * lift
        target[1] = 0.72 - 1.75 * lift        # FL_HIP 向前高抬至 -1.03 rad
        target[2] = -1.44 + 0.52 * lift       # FL_KNEE 向前伸展至 -0.92 rad
        if dt_mode > 0.70:
            wave = np.sin(2.0 * np.pi * 2.2 * (dt_mode - 0.70))
            target[0] += 0.22 * wave
            target[2] += 0.28 * wave
        return target

    if mode == "jump":
        # 原地跳跃周期（每 2.4 秒一次：蓄力下蹲 -> 爆发蹬伸 -> 空中收腿 -> 缓冲落地）
        cycle = dt_mode % 2.4
        if cycle < 0.6:
            # 蓄力下蹲
            k = cycle / 0.6
            target[[1, 4, 7, 10]] += 0.42 * k
            target[[2, 5, 8, 11]] -= 0.80 * k
        elif cycle < 0.85:
            # 爆发蹬地起跳
            k = (cycle - 0.6) / 0.25
            target[[1, 4, 7, 10]] = 1.14 - 0.85 * k
            target[[2, 5, 8, 11]] = -2.24 + 1.45 * k
        elif cycle < 1.35:
            # 空中收腿
            target[[1, 4, 7, 10]] = 0.85
            target[[2, 5, 8, 11]] = -1.75
        return target

    if mode == "forward_jump":
        # 前跳周期（每 2.6 秒一次：前倾蓄力 -> 向后蹬伸前跃 -> 前腿缓冲落地）
        cycle = dt_mode % 2.6
        if cycle < 0.65:
            k = cycle / 0.65
            target[[1, 4, 7, 10]] += 0.45 * k
            target[[2, 5, 8, 11]] -= 0.82 * k
        elif cycle < 0.90:
            k = (cycle - 0.65) / 0.25
            # 从蓄力态平滑过渡：前腿前伸抬起，后腿顺势向后强力蹬伸
            target[[1, 4]] = 1.17 - 0.92 * k
            target[[2, 5]] = -2.26 + 1.31 * k
            target[[7, 10]] = 1.17 + 0.28 * k
            target[[8, 11]] = -2.26 + 1.51 * k
        elif cycle < 1.45:
            target[[1, 4]] = 0.45
            target[[2, 5]] = -1.15
            target[[7, 10]] = 0.90
            target[[8, 11]] = -1.65
        return target

    if mode == "two_leg_stand":
        # 双腿站立（作揖）：先深蹲后腿并伸直前腿将前躯顶起，再收抬前腿作揖
        if dt_mode < 0.45:
            k = dt_mode / 0.45
            # 后腿深蹲降低臀部，前腿蹬伸抬高前躯
            target[[7, 10]] = 0.72 + 0.75 * k
            target[[8, 11]] = -1.44 - 1.00 * k
            target[[1, 4]] = 0.72 - 0.30 * k
            target[[2, 5]] = -1.44 + 0.65 * k
        elif dt_mode < 0.95:
            k = (dt_mode - 0.45) / 0.50
            # 后腿稳住重心支撑，前腿顺势高抬收拢作揖
            target[[7, 10]] = 1.47 + 0.18 * k
            target[[8, 11]] = -2.44 + 0.55 * k
            target[[1, 4]] = 0.42 - 1.25 * k
            target[[2, 5]] = -0.79 - 0.85 * k
        else:
            target[[7, 10]] = 1.65
            target[[8, 11]] = -1.89
            target[[1, 4]] = -0.83
            target[[2, 5]] = -1.64 + 0.22 * np.sin(2.0 * np.pi * 1.6 * (dt_mode - 0.95))
        return target

    if mode == "back_flip":
        # 后空翻爆发轨迹（每 3.0 秒一次：深蹲蓄力 -> 前腿猛蹬仰头 -> 后腿爆发离地 -> 空中紧团身 -> 落地缓冲）
        cycle = dt_mode % 3.0
        if cycle < 0.55:
            # 深蹲蓄力
            k = cycle / 0.55
            target[[1, 4]] = 0.72 + 0.65 * k
            target[[2, 5]] = -1.44 - 1.05 * k
            target[[7, 10]] = 0.72 + 0.75 * k
            target[[8, 11]] = -1.44 - 1.10 * k
        elif cycle < 0.72:
            # 前腿率先爆发蹬伸，产生强烈后仰角动量
            target[[1, 4]] = 0.15
            target[[2, 5]] = -0.62
            target[[7, 10]] = 1.47
            target[[8, 11]] = -2.54
        elif cycle < 0.90:
            # 后腿瞬间爆发离地，同时前腿急速收拢
            target[[1, 4]] = 1.85
            target[[2, 5]] = -2.65
            target[[7, 10]] = 0.55
            target[[8, 11]] = -0.62
        elif cycle < 1.45:
            # 空中全腿紧团身，减小转动惯量加速翻转
            target[[1, 4, 7, 10]] = 1.75
            target[[2, 5, 8, 11]] = -2.65
        elif cycle < 1.90:
            # 展腿准备落地缓冲
            k = (cycle - 1.45) / 0.45
            target[[1, 4, 7, 10]] = 1.75 + (0.72 - 1.75) * k
            target[[2, 5, 8, 11]] = -2.65 + (-1.44 - (-2.65)) * k
        return target

    # 4. 辅助调试动作
    if mode == "squat":
        offset = 0.30 * (0.5 - 0.5 * np.cos(2.0 * np.pi * 0.45 * t))
        target[[1, 4, 7, 10]] += offset
        target[[2, 5, 8, 11]] -= 2.0 * offset
    elif mode == "sway":
        sway = 0.14 * np.sin(2.0 * np.pi * 0.5 * t)
        target[[0, 3, 6, 9]] += sway

    return target


def start_chinese_ui(state: SimState):
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("智身 ZSL-1 全量官方动作仿真与实机控制台（中文版）")
    root.geometry("560x880")
    root.attributes("-topmost", True)

    style = ttk.Style()
    style.configure("Title.TLabel", font=("Microsoft YaHei UI", 12, "bold"))
    style.configure("Desc.TLabel", font=("Microsoft YaHei UI", 9))
    style.configure("Action.TButton", font=("Microsoft YaHei UI", 9), padding=5)
    style.configure("Stop.TButton", font=("Microsoft YaHei UI", 9, "bold"), padding=5)

    main_frame = ttk.Frame(root, padding=10)
    main_frame.pack(fill=tk.BOTH, expand=True)

    ttk.Label(main_frame, text="智身 ZSL-1 官方预设动作库 & 实时控制中心", style="Title.TLabel").pack(anchor="w")

    # 通信目标切换栏（仿真 / 实机 UDP）
    net_bar = ttk.Frame(main_frame)
    net_bar.pack(fill=tk.X, pady=(4, 8))
    udp_var = tk.BooleanVar(value=False)

    def on_toggle_udp():
        state.udp_bridge.enabled = udp_var.get()

    ttk.Checkbutton(
        net_bar,
        text="同步发送指令到真机 UDP (192.168.234.1:8081)",
        variable=udp_var,
        command=on_toggle_udp,
    ).pack(side=tk.LEFT)

    mode_desc_var = tk.StringVar(value="当前动作：【站立 (0x7A)】四足屈膝正向稳立")

    def trigger_mode(m: str, desc: str):
        with state.lock:
            state.mode = m
            state.mode_start_time = state.sim_time
            state.paused = False
        mode_desc_var.set(f"当前动作：{desc}")
        threading.Thread(target=state.udp_bridge.trigger_official_action, args=(m,), daemon=True).start()

    # 一、基础姿态与保护模式
    box_basic = ttk.LabelFrame(main_frame, text=" 一、基础姿态与保护模式（官方常规指令） ", padding=8)
    box_basic.pack(fill=tk.X, pady=(0, 8))
    basic_btns = [
        ("站立 (0x7A)", "stand", "【站立 (0x7A)】标准四足平衡站立姿态"),
        ("趴下 (0x6A)", "sit_down", "【趴下 (0x6A)】四腿收拢平稳卧倒贴地"),
        ("平衡站立 (0x9A)", "balance_stand", "【平衡站立 (0x9A)】开启机身 Roll/Pitch 自适应闭环平衡"),
        ("卸货下蹲 (0x0C)", "unload_squat", "【卸货下蹲 (0x0C)】降低机身高度便于装载货物"),
        ("锁定模式 (0x9B)", "lock", "【锁定模式 (0x9B)】冻结当前关节目标位置"),
        ("紧急停止 (0x5A)", "estop", "【紧急停止 (0x5A)】最高优先级急停切断动作"),
    ]
    for idx, (label, key, desc) in enumerate(basic_btns):
        ttk.Button(
            box_basic,
            text=label,
            style="Stop.TButton" if key == "estop" else "Action.TButton",
            command=lambda k=key, d=desc: trigger_mode(k, d),
        ).grid(row=idx // 3, column=idx % 3, sticky="ew", padx=3, pady=3)
    for c in range(3):
        box_basic.columnconfigure(c, weight=1)

    # 二、三档行走速度步态
    box_walk = ttk.LabelFrame(main_frame, text=" 二、移动模式与三档行走步态（Trot 对角小跑） ", padding=8)
    box_walk.pack(fill=tk.X, pady=(0, 8))
    walk_btns = [
        ("慢速行走 (0xAE)", "walk_slow", "【慢速行走 (0xAE)】低频小步幅平稳前进"),
        ("正常行走 (0xAF)", "walk_normal", "【正常行走 (0xAF)】标准对角小跑步态推进"),
        ("快速奔跑 (0xB0)", "walk_fast", "【快速奔跑 (0xB0)】高频大步幅快速推进"),
    ]
    for idx, (label, key, desc) in enumerate(walk_btns):
        ttk.Button(
            box_walk,
            text=label,
            style="Action.TButton",
            command=lambda k=key, d=desc: trigger_mode(k, d),
        ).grid(row=0, column=idx, sticky="ew", padx=3, pady=3)
        box_walk.columnconfigure(idx, weight=1)

    # 三、官方实验室特技动作（ZSL-1 点足版支持全集）
    box_stunt = ttk.LabelFrame(main_frame, text=" 三、官方实验室特技动作（自动激活 Lab Mode 0xC1） ", padding=8)
    box_stunt.pack(fill=tk.X, pady=(0, 8))
    stunt_btns = [
        ("招手打招呼 (0x04)", "greet", "【招手打招呼 (0x04)】重心右移并抬起左前腿挥手"),
        ("原地跳跃 (0x01)", "jump", "【原地跳跃 (0x01)】四足蓄力蹬地垂直起跳并缓冲"),
        ("向前跳跃 (0x02)", "forward_jump", "【向前跳跃 (0x02)】前倾蓄力向前上方跃出"),
        ("双腿站立 (0x05)", "two_leg_stand", "【双腿站立 (0x05)】后双腿支撑，前躯抬起作揖"),
        ("后空翻 (0x03)", "back_flip", "【后空翻 (0x03)】高爆发蹬伸与空中团身翻转演示"),
        ("呼吸下蹲 (调试)", "squat", "【呼吸下蹲】四足周期性连续深蹲关节协同测试"),
    ]
    for idx, (label, key, desc) in enumerate(stunt_btns):
        ttk.Button(
            box_stunt,
            text=label,
            style="Action.TButton",
            command=lambda k=key, d=desc: trigger_mode(k, d),
        ).grid(row=idx // 3, column=idx % 3, sticky="ew", padx=3, pady=3)
    for c in range(3):
        box_stunt.columnconfigure(c, weight=1)

    # 四、键盘 / 手柄遥控与 RL 策略切换
    box_teleop = ttk.LabelFrame(main_frame, text=" 四、实时遥控（键盘 WASD/QE + 手柄）与 RL 策略 ", padding=8)
    box_teleop.pack(fill=tk.X, pady=(0, 8))

    teleop_row1 = ttk.Frame(box_teleop)
    teleop_row1.pack(fill=tk.X, pady=(0, 4))
    ttk.Button(
        teleop_row1,
        text="进入遥控模式 (Teleop)",
        style="Action.TButton",
        command=lambda: trigger_mode("teleop", "【实时遥控】键盘 WASD/QE 或手柄摇杆控制（Space 急停）"),
    ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))

    rl_var = tk.BooleanVar(value=False)

    def on_load_rl():
        ok, msg = state.rl_policy.load()
        with state.lock:
            state.rl_status = msg
            if ok:
                state.use_rl_policy = True
                rl_var.set(True)
                state.mode = "teleop"
                state.mode_start_time = state.sim_time
                state.paused = False
                mode_desc_var.set("当前动作：【RL 策略遥控】已启用 PPO 模型推理")

    def on_toggle_rl():
        want_rl = rl_var.get()
        if want_rl and not state.rl_policy.is_loaded:
            ok, msg = state.rl_policy.load()
            with state.lock:
                state.rl_status = msg
                state.use_rl_policy = ok
            if not ok:
                rl_var.set(False)
                return
        with state.lock:
            state.use_rl_policy = rl_var.get()
            if state.use_rl_policy:
                state.rl_policy.reset()

    ttk.Button(
        teleop_row1,
        text="加载最新 PPO 模型",
        style="Action.TButton",
        command=on_load_rl,
    ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(4, 0))

    teleop_row2 = ttk.Frame(box_teleop)
    teleop_row2.pack(fill=tk.X)
    ttk.Checkbutton(
        teleop_row2,
        text="遥控时使用 RL 策略 (PPO) 替代规则步态",
        variable=rl_var,
        command=on_toggle_rl,
    ).pack(side=tk.LEFT)

    ttk.Label(
        box_teleop,
        text="键盘: W/S 前后  A/D 横移  Q/E 转向  Space 急停 | 手柄: 左摇杆移动 右摇杆转向 A站/B趴/X招手/Y跳/RB急停",
        style="Desc.TLabel",
        foreground="#444444",
    ).pack(anchor="w", pady=(4, 0))

    # 键盘按键状态采集（窗口聚焦时生效）
    pressed_keys = set()

    def update_kb_vel():
        vx = (0.6 if "w" in pressed_keys else 0.0) - (0.6 if "s" in pressed_keys else 0.0)
        vy = (0.3 if "a" in pressed_keys else 0.0) - (0.3 if "d" in pressed_keys else 0.0)
        wz = (0.6 if "q" in pressed_keys else 0.0) - (0.6 if "e" in pressed_keys else 0.0)
        with state.lock:
            state.kb_vel[:] = [vx, vy, wz]
            if abs(vx) + abs(vy) + abs(wz) > 0.0:
                if state.mode != "teleop":
                    state.mode = "teleop"
                    state.mode_start_time = state.sim_time
                state.paused = False

    def on_key_press(event):
        ks = event.keysym.lower()
        if ks == "space":
            pressed_keys.clear()
            with state.lock:
                state.kb_vel[:] = 0.0
            trigger_mode("estop", "【紧急停止 (Space)】键盘触发急停")
            return
        if ks in {"w", "a", "s", "d", "q", "e"}:
            pressed_keys.add(ks)
            update_kb_vel()

    def on_key_release(event):
        ks = event.keysym.lower()
        if ks in pressed_keys:
            pressed_keys.discard(ks)
            update_kb_vel()

    def on_focus_out(_event):
        if pressed_keys:
            pressed_keys.clear()
            update_kb_vel()

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    root.bind("<FocusOut>", on_focus_out)

    ttk.Label(
        main_frame,
        textvariable=mode_desc_var,
        foreground="#0055AA",
        font=("Microsoft YaHei UI", 9, "bold"),
    ).pack(anchor="w", pady=(2, 6))

    # 仿真控制栏
    ctrl_box = ttk.LabelFrame(main_frame, text=" 仿真器控制 ", padding=6)
    ctrl_box.pack(fill=tk.X, pady=(0, 8))

    pause_btn_var = tk.StringVar(value="暂停仿真")

    def toggle_pause():
        with state.lock:
            state.paused = not state.paused
            paused = state.paused
        pause_btn_var.set("继续仿真" if paused else "暂停仿真")

    def trigger_reset():
        with state.lock:
            state.reset_flag = True
            state.mode = "stand"
            state.mode_start_time = 0.0
            state.paused = False
            state.kb_vel[:] = 0.0
            state.pad_vel[:] = 0.0
        pause_btn_var.set("暂停仿真")
        mode_desc_var.set("当前动作：【已重置】恢复原点标准站立姿态")

    ttk.Button(ctrl_box, textvariable=pause_btn_var, command=toggle_pause).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)
    ttk.Button(ctrl_box, text="重置位置与姿态", command=trigger_reset).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)

    # 实时中文遥测区
    tele_box = ttk.LabelFrame(main_frame, text=" 机身姿态与 12 关节实时遥测 ", padding=8)
    tele_box.pack(fill=tk.BOTH, expand=True)

    tele_text = tk.StringVar()
    ttk.Label(tele_box, textvariable=tele_text, font=("Consolas", 9), justify="left").pack(anchor="w")

    def refresh_telemetry():
        with state.lock:
            if not state.running:
                root.destroy()
                return
            t = state.sim_time
            h = state.height
            r = state.roll_deg
            p = state.pitch_deg
            q = state.joint_angles.copy()
            paused = state.paused
            cmd = state.cmd_vel.copy()
            gp_status = state.gamepad_status
            rl_status = state.rl_status
            use_rl = state.use_rl_policy
            mode = state.mode

        status_str = "已暂停" if paused else "运行中"
        ctrl_src = "RL(PPO)" if (mode == "teleop" and use_rl) else ("规则步态" if mode == "teleop" else mode)
        lines = [
            f"仿真状态: {status_str}      仿真时间: {t:6.2f} 秒    控制: {ctrl_src}",
            f"速度指令: vx={cmd[0]:+5.2f}  vy={cmd[1]:+5.2f}  wz={cmd[2]:+5.2f}",
            f"手柄状态: {gp_status}",
            f"RL 策略:  {rl_status}",
            f"机身高度: {h:6.3f} 米     横滚角: {r:+5.1f}°   俯仰角: {p:+5.1f}°",
            "-" * 52,
            "腿部        侧摆(ABAD)    髋关节(HIP)   膝关节(KNEE)",
            f"左前(FL)    {q[0]:+7.2f} rad   {q[1]:+7.2f} rad   {q[2]:+7.2f} rad",
            f"右前(FR)    {q[3]:+7.2f} rad   {q[4]:+7.2f} rad   {q[5]:+7.2f} rad",
            f"左后(RL)    {q[6]:+7.2f} rad   {q[7]:+7.2f} rad   {q[8]:+7.2f} rad",
            f"右后(RR)    {q[9]:+7.2f} rad   {q[10]:+7.2f} rad   {q[11]:+7.2f} rad",
        ]
        tele_text.set("\n".join(lines))
        root.after(80, refresh_telemetry)

    def on_close():
        with state.lock:
            state.running = False
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    refresh_telemetry()
    root.mainloop()


def main():
    model = build_mujoco_model()
    data = mujoco.MjData(model)
    reset_robot(model, data)

    state = SimState()

    def on_pad_vel(vx: float, vy: float, wz: float):
        with state.lock:
            state.pad_vel[:] = [vx, vy, wz]
            if abs(vx) + abs(vy) + abs(wz) > 0.05:
                if state.mode != "teleop":
                    state.mode = "teleop"
                    state.mode_start_time = state.sim_time
                state.paused = False

    def on_pad_mode(mode_key: str):
        with state.lock:
            state.mode = mode_key
            state.mode_start_time = state.sim_time
            state.paused = False
        threading.Thread(target=state.udp_bridge.trigger_official_action, args=(mode_key,), daemon=True).start()

    def on_pad_status(msg: str):
        with state.lock:
            state.gamepad_status = msg

    gamepad = GamepadController(on_vel=on_pad_vel, on_mode=on_pad_mode, on_status=on_pad_status)
    gamepad.start()

    ui_thread = threading.Thread(target=start_chinese_ui, args=(state,), daemon=True)
    ui_thread.start()

    joint_qpos_ids = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)]
        for jn in JOINT_ORDER
    ]
    joint_dof_ids = [
        model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)]
        for jn in JOINT_ORDER
    ]

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = False
        viewer.cam.distance = 1.25
        viewer.cam.elevation = -18
        viewer.cam.azimuth = 135
        base_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "BASE_LINK")

        while viewer.is_running():
            step_start = time.time()

            with state.lock:
                if not state.running:
                    break
                if state.reset_flag:
                    reset_robot(model, data)
                    state.rl_policy.reset()
                    state.reset_flag = False
                paused = state.paused
                mode = state.mode
                t0 = state.mode_start_time
                cmd_vel = np.clip(
                    state.kb_vel + state.pad_vel,
                    [-0.8, -0.35, -0.8],
                    [0.8, 0.35, 0.8],
                )
                state.cmd_vel = cmd_vel
                use_rl = state.use_rl_policy

            roll, pitch = quat_to_euler_deg(data.qpos[3:7])
            current_q = np.array([data.qpos[adr] for adr in joint_qpos_ids])
            current_dq = np.array([data.qvel[adr] for adr in joint_dof_ids])

            if not paused:
                dt_mode = max(0.0, data.time - t0)
                if mode == "teleop" and use_rl and state.rl_policy.is_loaded:
                    data.ctrl[:] = state.rl_policy.compute_target_q(
                        data.time,
                        data.qpos[3:7],
                        data.qvel[3:6],
                        cmd_vel,
                        current_q,
                        current_dq,
                    )
                else:
                    data.ctrl[:] = compute_target_joints(
                        mode, data.time, dt_mode, roll, pitch, current_q, cmd_vel=cmd_vel
                    )
                mujoco.mj_step(model, data)

            viewer.cam.lookat[0] = data.xpos[base_bid][0]
            viewer.cam.lookat[1] = data.xpos[base_bid][1]
            viewer.cam.lookat[2] = 0.25

            with state.lock:
                state.sim_time = data.time
                state.height = float(data.qpos[2])
                state.roll_deg = roll
                state.pitch_deg = pitch
                state.joint_angles = current_q

            viewer.sync()

            elapsed = time.time() - step_start
            if elapsed < model.opt.timestep:
                time.sleep(model.opt.timestep - elapsed)

    gamepad.stop()
    with state.lock:
        state.running = False


if __name__ == "__main__":
    main()
