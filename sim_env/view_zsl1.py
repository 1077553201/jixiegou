import threading
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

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

# 严格遵守 DOG.urdf 关节物理限位：
# ABAD_JOINT: [-0.4887,  0.4887]
# HIP_JOINT : [-1.1519,  2.9670]
# KNEE_JOINT: [-2.7230, -0.6020]  <-- 之前设 +1.38 超出上限被硬卡在 -0.602，导致膝盖僵硬无法弯曲！
#
# 标准屈膝站立姿势（全部在合法限位范围内）：
# ABAD：左腿 +0.06、右腿 -0.06 微外八字加宽支撑面
# HIP = +0.72 rad（大腿向后倾斜），KNEE = -1.44 rad（小腿向前弯曲，足端正好落在髋关节正下方）
STAND_Q = np.array([
    0.06, 0.72, -1.44,   # 左前腿 (FL)
   -0.06, 0.72, -1.44,   # 右前腿 (FR)
    0.06, 0.72, -1.44,   # 左后腿 (RL)
   -0.06, 0.72, -1.44,   # 右后腿 (RR)
], dtype=np.float64)


def build_mujoco_model() -> mujoco.MjModel:
    urdf_text = URDF_PATH.read_text(encoding="utf-8")

    # 1. 内存中映射 Mesh 路径
    mesh_dir_posix = MESH_DIR.as_posix() + "/"
    urdf_text = urdf_text.replace("package://DOG/meshes/", mesh_dir_posix)

    root = ET.fromstring(urdf_text)

    # 2. 注入 MuJoCo 编译参数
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

    # 3. 添加浮动基座（6 自由度，正立 rpy="0 0 0"，绝不倒扣）
    world_link = ET.Element("link", {"name": "world"})
    root.insert(1, world_link)

    base_joint = ET.Element("joint", {"name": "floating_base_joint", "type": "floating"})
    ET.SubElement(base_joint, "origin", {"xyz": "0 0 0.35", "rpy": "0 0 0"})
    ET.SubElement(base_joint, "parent", {"link": "world"})
    ET.SubElement(base_joint, "child", {"link": "BASE_LINK"})
    root.insert(2, base_joint)

    # 4. 为驱动关节补充适中阻尼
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

    # 禁用所有原始 STL 网格的物理碰撞（仅作视觉显示），避免复杂网格互撞弹飞
    for geom in mjcf_root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")

    worldbody = mjcf_root.find("worldbody")

    # 为机身添加防穿地盒子碰撞体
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

    # 在四个 *_KNEE_LINK 的足端偏移位置 (0, 0, -0.21366) 添加光滑球形接触碰撞体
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

    # 添加网格地面与照明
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

    # 添加高刚度高阻尼 PD 位置执行器
    actuator = ET.SubElement(mjcf_root, "actuator")
    for jname in JOINT_ORDER:
        ET.SubElement(
            actuator,
            "position",
            {
                "name": f"{jname}_act",
                "joint": jname,
                "kp": "120.0",
                "kv": "4.5",
                "ctrlrange": "-3.14 3.14",
            },
        )

    final_xml = ET.tostring(mjcf_root, encoding="unicode")
    return mujoco.MjModel.from_xml_string(final_xml)


class SimState:
    def __init__(self):
        self.lock = threading.Lock()
        self.mode = "stand"
        self.paused = False
        self.reset_flag = False
        self.running = True
        self.sim_time = 0.0
        self.height = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.joint_angles = np.zeros(12)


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
    # 严格设置正立四元数 [w=1, x=0, y=0, z=0]，保证激光雷达朝上、四足朝下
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
    # 足端球体半径 0.024m，自动平移机身 Z 使四足刚好轻触地面
    data.qpos[2] -= (min_foot_z - 0.024)
    mujoco.mj_forward(model, data)


def compute_target_joints(mode: str, t: float) -> np.ndarray:
    target = STAND_Q.copy()
    if mode == "stand":
        return target
    elif mode == "squat":
        # 缓慢下蹲起立：HIP 增大（0.72 -> 1.02），KNEE 同步更负（-1.44 -> -2.04），完全在限位内流畅弯曲
        offset = 0.30 * (0.5 - 0.5 * np.cos(2.0 * np.pi * 0.45 * t))
        target[[1, 4, 7, 10]] += offset
        target[[2, 5, 8, 11]] -= 2.0 * offset
    elif mode == "sway":
        # 左右重心摇摆：ABAD 限位 [-0.488, 0.488]
        sway = 0.14 * np.sin(2.0 * np.pi * 0.5 * t)
        target[[0, 3, 6, 9]] += sway
    elif mode == "trot":
        # 原地对角踏步：抬腿时 HIP 增大、KNEE 更负，顺畅收腿抬脚
        phase = 2.0 * np.pi * 1.4 * t
        lift_a = max(0.0, np.sin(phase)) * 0.28
        lift_b = max(0.0, -np.sin(phase)) * 0.28
        target[[1, 10]] += lift_a
        target[[2, 11]] -= 1.8 * lift_a
        target[[4, 7]] += lift_b
        target[[5, 8]] -= 1.8 * lift_b
    return target


def start_chinese_ui(state: SimState):
    root = tk.Tk()
    root.title("智身 ZSL-1 四足机器人仿真控制台（中文版）")
    root.geometry("440x570")
    root.attributes("-topmost", True)

    style = ttk.Style()
    style.configure("Title.TLabel", font=("Microsoft YaHei UI", 12, "bold"))
    style.configure("Desc.TLabel", font=("Microsoft YaHei UI", 9))
    style.configure("Action.TButton", font=("Microsoft YaHei UI", 10), padding=6)

    main_frame = ttk.Frame(root, padding=12)
    main_frame.pack(fill=tk.BOTH, expand=True)

    ttk.Label(main_frame, text="智身 ZSL-1 仿真控制与状态监控", style="Title.TLabel").pack(anchor="w")
    ttk.Label(
        main_frame,
        text="说明：左侧 3D 窗口可旋转观察；本面板全部汉化，用于切换动作与查看状态。",
        style="Desc.TLabel",
        foreground="#555555",
        wraplength=400,
    ).pack(anchor="w", pady=(4, 10))

    action_box = ttk.LabelFrame(main_frame, text=" 动作模式选择（点击立即生效） ", padding=10)
    action_box.pack(fill=tk.X, pady=(0, 10))

    mode_desc_var = tk.StringVar(value="当前状态：【静止稳立】四足屈膝正向站立并保持稳定")

    def set_mode(m: str, desc: str):
        with state.lock:
            state.mode = m
            state.paused = False
        mode_desc_var.set(f"当前状态：{desc}")

    btn_grid = ttk.Frame(action_box)
    btn_grid.pack(fill=tk.X)

    ttk.Button(
        btn_grid,
        text="1. 静止稳立（默认）",
        style="Action.TButton",
        command=lambda: set_mode("stand", "【静止稳立】四足屈膝正向站立并保持稳定"),
    ).grid(row=0, column=0, sticky="ew", padx=4, pady=4)

    ttk.Button(
        btn_grid,
        text="2. 缓慢下蹲起立",
        style="Action.TButton",
        command=lambda: set_mode("squat", "【缓慢下蹲】四条腿同步弯曲与伸展，测试关节协同"),
    ).grid(row=0, column=1, sticky="ew", padx=4, pady=4)

    ttk.Button(
        btn_grid,
        text="3. 左右重心摇摆",
        style="Action.TButton",
        command=lambda: set_mode("sway", "【左右摇摆】侧摆关节(ABAD)驱动机身左右平移"),
    ).grid(row=1, column=0, sticky="ew", padx=4, pady=4)

    ttk.Button(
        btn_grid,
        text="4. 原地对角踏步",
        style="Action.TButton",
        command=lambda: set_mode("trot", "【对角踏步】左前+右后 / 右前+左后交替抬腿"),
    ).grid(row=1, column=1, sticky="ew", padx=4, pady=4)

    btn_grid.columnconfigure(0, weight=1)
    btn_grid.columnconfigure(1, weight=1)

    ttk.Label(action_box, textvariable=mode_desc_var, foreground="#0055AA", font=("Microsoft YaHei UI", 9, "bold")).pack(
        anchor="w", pady=(6, 0)
    )

    ctrl_box = ttk.LabelFrame(main_frame, text=" 仿真运行控制 ", padding=10)
    ctrl_box.pack(fill=tk.X, pady=(0, 10))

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
            state.paused = False
        pause_btn_var.set("暂停仿真")
        mode_desc_var.set("当前状态：【已重置】恢复正向站立初始姿态")

    ttk.Button(ctrl_box, textvariable=pause_btn_var, command=toggle_pause).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)
    ttk.Button(ctrl_box, text="重置机器狗姿态", command=trigger_reset).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=4)

    tele_box = ttk.LabelFrame(main_frame, text=" 机身与 12 关节实时遥测 ", padding=10)
    tele_box.pack(fill=tk.BOTH, expand=True)

    tele_text = tk.StringVar()
    ttk.Label(tele_box, textvariable=tele_text, font=("Consolas", 9), justify="left").pack(anchor="w")

    ttk.Label(
        main_frame,
        text="3D 窗口操作：左键拖拽=旋转视角 | 右键拖拽=平移 | 滚轮=缩放",
        font=("Microsoft YaHei UI", 8),
        foreground="#666666",
    ).pack(anchor="w", pady=(8, 0))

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

        status_str = "已暂停" if paused else "运行中"
        lines = [
            f"仿真状态: {status_str}    仿真时间: {t:6.2f} 秒",
            f"机身高度: {h:6.3f} 米   横滚角: {r:+5.1f}°  俯仰角: {p:+5.1f}°",
            "-" * 48,
            "腿部      侧摆(ABAD)   髋关节(HIP)  膝关节(KNEE)",
            f"左前(FL)  {q[0]:+7.2f} rad  {q[1]:+7.2f} rad  {q[2]:+7.2f} rad",
            f"右前(FR)  {q[3]:+7.2f} rad  {q[4]:+7.2f} rad  {q[5]:+7.2f} rad",
            f"左后(RL)  {q[6]:+7.2f} rad  {q[7]:+7.2f} rad  {q[8]:+7.2f} rad",
            f"右后(RR)  {q[9]:+7.2f} rad  {q[10]:+7.2f} rad  {q[11]:+7.2f} rad",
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

    ui_thread = threading.Thread(target=start_chinese_ui, args=(state,), daemon=True)
    ui_thread.start()

    joint_qpos_ids = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)]
        for jn in JOINT_ORDER
    ]

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = False
        viewer.cam.distance = 1.15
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
                    state.reset_flag = False
                paused = state.paused
                mode = state.mode

            if not paused:
                data.ctrl[:] = compute_target_joints(mode, data.time)
                mujoco.mj_step(model, data)

            viewer.cam.lookat[0] = data.xpos[base_bid][0]
            viewer.cam.lookat[1] = data.xpos[base_bid][1]
            viewer.cam.lookat[2] = 0.25

            roll, pitch = quat_to_euler_deg(data.qpos[3:7])
            with state.lock:
                state.sim_time = data.time
                state.height = float(data.qpos[2])
                state.roll_deg = roll
                state.pitch_deg = pitch
                state.joint_angles = np.array([data.qpos[adr] for adr in joint_qpos_ids])

            viewer.sync()

            elapsed = time.time() - step_start
            if elapsed < model.opt.timestep:
                time.sleep(model.opt.timestep - elapsed)

    with state.lock:
        state.running = False


if __name__ == "__main__":
    main()
