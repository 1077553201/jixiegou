import json
import os
import time
import urllib.request
from dataclasses import dataclass, field
from typing import List, Dict, Any

# 官方预设技能白名单（AI 仅能从安全技能库中调度动作）
AVAILABLE_SKILLS = {
    "stand": "标准平衡站立（0x7A）",
    "sit_down": "平稳趴下休息（0x6A）",
    "balance_stand": "自适应抗扰平衡站立（0x9A）",
    "unload_squat": "卸货低姿下蹲（0x0C）",
    "walk_slow": "慢速谨慎前进（0xAE）",
    "walk_normal": "正常速度巡航前进（0xAF）",
    "walk_fast": "快速机动前进（0xB0）",
    "greet": "抬前爪招手致意（0x04）",
    "jump": "原地蓄力跳跃（0x01）",
    "forward_jump": "向前跃越障碍（0x02）",
    "two_leg_stand": "双腿直立作揖互动（0x05）",
    "estop": "紧急停止保护（0x5A）",
}


@dataclass
class RobotPerceptionState:
    """机器狗当前实时感知状态（来自仿真器遥测或真机 ROS2/UDP 状态回传）"""
    height_m: float = 0.31
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    battery_pct: int = 95
    obstacle_front_m: float = 2.5
    detected_target: str = "none"   # 例如: "person", "cargo_box", "none"
    current_skill: str = "stand"


@dataclass
class SkillStep:
    skill: str
    duration_sec: float
    reason: str


class AutonomousAgent:
    """
    ZSL-1 AI 自主决策与技能编排引擎：
      1. 优先调用配置的 LLM API（环境变量 ZSL1_LLM_URL / ZSL1_LLM_KEY / ZSL1_LLM_MODEL）生成 JSON 动作序列；
      2. 无外部 API 时自动切换为确定性自主状态机，确保离线闭环稳定运行。
    """

    def __init__(self):
        self.llm_url = os.getenv("ZSL1_LLM_URL", "").strip()
        self.llm_key = os.getenv("ZSL1_LLM_KEY", "").strip()
        self.llm_model = os.getenv("ZSL1_LLM_MODEL", "gpt-4o-mini").strip()
        self.plan_queue: List[SkillStep] = []

    def plan_from_instruction(self, instruction: str, state: RobotPerceptionState) -> List[SkillStep]:
        """根据自然语言任务与当前感知状态生成动作编排计划"""
        if self.llm_url and self.llm_key:
            try:
                return self._query_llm_planner(instruction, state)
            except Exception as e:
                print(f"[AI规划器] 外部模型调用失败，降级到本地自主决策引擎: {e}")
        return self._rule_based_planner(instruction, state)

    def _query_llm_planner(self, instruction: str, state: RobotPerceptionState) -> List[SkillStep]:
        system_prompt = (
            "你是智身 ZSL-1 四足机器人的自主决策大脑。请根据用户指令和当前传感器状态，"
            "输出严格的 JSON 数组，每个元素包含 skill, duration_sec, reason 三个字段。"
            f"skill 必须严格选自以下列表: {json.dumps(AVAILABLE_SKILLS, ensure_ascii=False)}。"
            "若机身横滚或俯仰角绝对值大于 20 度，必须先执行 stand 或 estop。"
        )
        user_prompt = (
            f"任务指令: {instruction}\n"
            f"当前状态: 高度={state.height_m:.2f}m, 横滚={state.roll_deg:.1f}°, 俯仰={state.pitch_deg:.1f}°, "
            f"电量={state.battery_pct}%, 前方障碍物={state.obstacle_front_m:.2f}m, 视觉目标={state.detected_target}"
        )
        body = json.dumps({
            "model": self.llm_model,
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": user_prompt},
            ],
            "temperature": 0.2,
        }).encode("utf-8")

        req = urllib.request.Request(
            self.llm_url,
            data=body,
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.llm_key}",
            },
        )
        with urllib.request.urlopen(req, timeout=8) as resp:
            res_data = json.loads(resp.read().decode("utf-8"))
        content = res_data["choices"][0]["message"]["content"].strip()
        if content.startswith("```"):
            content = content.strip("`").replace("json", "", 1).strip()
        raw_steps = json.loads(content)
        return [
            SkillStep(
                skill=item["skill"] if item["skill"] in AVAILABLE_SKILLS else "stand",
                duration_sec=float(item.get("duration_sec", 2.0)),
                reason=str(item.get("reason", "")),
            )
            for item in raw_steps
        ]

    def _rule_based_planner(self, instruction: str, state: RobotPerceptionState) -> List[SkillStep]:
        """离线自主状态机规划器"""
        if abs(state.roll_deg) > 22.0 or abs(state.pitch_deg) > 22.0:
            return [SkillStep("stand", 2.0, "检测到姿态倾角过大，优先恢复站立平衡")]

        if "迎宾" in instruction or "打招呼" in instruction or state.detected_target == "person":
            return [
                SkillStep("stand", 1.0, "确认站稳准备互动"),
                SkillStep("walk_slow", 2.0, "慢速靠近前方人员"),
                SkillStep("greet", 3.0, "抬起左前爪招手致意"),
                SkillStep("two_leg_stand", 2.5, "双腿站立作揖欢迎"),
                SkillStep("stand", 1.5, "恢复标准四足站立"),
            ]

        if "卸货" in instruction or "搬运" in instruction or state.detected_target == "cargo_box":
            return [
                SkillStep("walk_normal", 2.5, "行进至卸货点位"),
                SkillStep("unload_squat", 4.0, "执行卸货下蹲降低背板高度"),
                SkillStep("stand", 1.5, "卸货完成恢复站立"),
            ]

        if "巡逻" in instruction or "越障" in instruction:
            steps = [SkillStep("walk_normal", 3.0, "常规速度巡航前进")]
            if state.obstacle_front_m < 0.8:
                steps.append(SkillStep("forward_jump", 2.6, "前方出现低矮障碍，执行前跳跨越"))
            steps.append(SkillStep("balance_stand", 2.0, "到达巡逻点警戒平衡站立"))
            return steps

        return [
            SkillStep("stand", 1.5, "保持标准站立"),
            SkillStep("greet", 2.5, "执行默认交互招手动作"),
            SkillStep("stand", 1.5, "动作结束恢复稳立"),
        ]


if __name__ == "__main__":
    agent = AutonomousAgent()
    demo_state = RobotPerceptionState(detected_target="person", obstacle_front_m=1.8)
    plan = agent.plan_from_instruction("执行迎宾互动任务", demo_state)
    print("=== ZSL-1 AI 自主规划动作序列 ===")
    for idx, step in enumerate(plan, 1):
        print(f"{idx}. 技能={step.skill} ({AVAILABLE_SKILLS[step.skill]}) | 时长={step.duration_sec}s | 原因={step.reason}")
