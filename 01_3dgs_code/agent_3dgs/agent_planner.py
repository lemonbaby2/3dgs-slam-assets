# -*- coding: utf-8 -*-
"""Agentic VLA 规划器：任务理解 → 分解 → 工具选择 → 结构化子任务 → 反思重规划。

对应开题PPT第17页三层架构：
① 规划层：LLM/VLM 规划器（本原型用可替换的规则后端，接口保持一致）
② 工具层：导航 Nav2 / 视觉定位 / 抓取 MoveIt2 / 避障安全
③ 执行层：VLA 执行器（DGX LightNav-0）
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional
import re

from .spatial_memory import tokenize


@dataclass
class SubTask:
    skill: str           # nav2 / locate / grasp / safety / return
    instruction: str
    target: Optional[str] = None
    pose: Optional[List[float]] = None
    verify: str = ""
    retry_on_fail: str = ""

    def to_dict(self) -> dict:
        return {k: v for k, v in self.__dict__.items() if v is not None}


FAILURE_ACTIONS = {
    "遮挡": "重新检索候选目标并换一个接近位姿",
    "语义歧义": "向规划器请求更具体的语言描述，重跑文本查询",
    "不可达": "调用 Nav2 全局重规划；若仍失败则弃权并回报",
    "动态目标移动": "更新时序记忆置信，重新预测目标位置",
    "证书不足": "扩大证据集后重新检索，或弃权",
    "风险超限": "切换安全策略，保持当前位姿并等待风险回落",
}


class AgentPlanner:
    """可替换后端的任务规划器。

    backend=None 时用规则模板（保证无模型也能跑通闭环）；
    传入 callable(instruction, state) -> List[SubTask] 即可接入真实 LLM/VLM。
    """

    def __init__(self, backend=None, memory=None):
        self.backend = backend
        self.memory = memory
        self.plan_count = 0
        self.replan_count = 0

    def plan(self, instruction: str, state: Optional[dict] = None) -> List[SubTask]:
        self.plan_count += 1
        if self.backend is not None:
            return self.backend(instruction, state or {})
        return self._rule_plan(instruction, state or {})

    def _rule_plan(self, instruction: str, state: dict) -> List[SubTask]:
        """默认规则：文本目标 → 定位/查询 → 接近 → 抓取(可选) → 返回。"""
        tasks: List[SubTask] = []
        tokens = tokenize(instruction)
        target = None
        if self.memory is not None:
            hit = self.memory.pick_approach_pose(instruction)
            if hit:
                target, pose, _ = hit

        if any(k in instruction for k in ("拿", "取", "抓", "pick", "grasp")) or "grasp" in tokens:
            tasks.append(SubTask(
                skill="locate",
                instruction=f"在三维语义地图中定位目标：{instruction}",
                target=target,
                verify="目标候选置信 ≥ 0.7",
                retry_on_fail=FAILURE_ACTIONS["语义歧义"],
            ))
            tasks.append(SubTask(
                skill="nav2",
                instruction="导航到目标接近位姿",
                target=target,
                pose=(state.get("approach_pose") if state else None),
                verify="到达误差 ≤ 0.3 m",
                retry_on_fail=FAILURE_ACTIONS["不可达"],
            ))
            tasks.append(SubTask(
                skill="grasp",
                instruction=f"抓取目标：{instruction}",
                target=target,
                verify="抓取成功且未碰撞",
                retry_on_fail=FAILURE_ACTIONS["遮挡"],
            ))
            tasks.append(SubTask(
                skill="return",
                instruction="携带目标返回起点",
                verify="回到起点且目标未丢失",
                retry_on_fail=FAILURE_ACTIONS["动态目标移动"],
            ))
        else:
            tasks.append(SubTask(
                skill="nav2",
                instruction=f"导航到目标：{instruction}",
                target=target,
                pose=(state.get("approach_pose") if state else None),
                verify="到达误差 ≤ 0.3 m",
                retry_on_fail=FAILURE_ACTIONS["不可达"],
            ))
        tasks.append(SubTask(
            skill="safety",
            instruction="全程动态障碍检测与安全监督",
            verify="碰撞次数 = 0",
            retry_on_fail=FAILURE_ACTIONS["风险超限"],
        ))
        return tasks

    def replan(self, failure_type: str, instruction: str,
               state: Optional[dict] = None) -> List[SubTask]:
        """反思级闭环：按失败归因重规划，不盲目重试。"""
        self.replan_count += 1
        action = FAILURE_ACTIONS.get(failure_type, FAILURE_ACTIONS["不可达"])
        tasks = self.plan(f"{instruction}（重规划：{action}）", state)
        if tasks:
            tasks[0].retry_on_fail = action
        return tasks

    def stats(self) -> dict:
        return {"plans": self.plan_count, "replans": self.replan_count}
