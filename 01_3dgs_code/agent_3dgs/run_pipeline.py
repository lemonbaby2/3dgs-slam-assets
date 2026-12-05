# -*- coding: utf-8 -*-
"""端到端闭环原型：3DGS空间记忆 → Agent规划 → RSI门控 → 执行 → 自我强化。

本机可跑（纯 numpy），无需 GPU；DGX LightNav-0 作为可选低层执行器。
"""
from __future__ import annotations

import argparse
import json
import os
import time

import numpy as np

from .spatial_memory import SpatialMemory, ObjectNode, tokenize
from .rsi_gate import (
    grounding_certificate, rollout_risk, RiskRouter,
    self_reinforce_step, gate_check,
)
from .agent_planner import AgentPlanner


def build_demo_memory() -> SpatialMemory:
    """用合成场景模拟3DGS语义高斯聚类输出。"""
    mem = SpatialMemory()
    objs = [
        ("工具箱 O1", (2.1, 1.3, 0.75), {"工具箱", "toolbox", "工具", "红色", "red"}),
        ("桌子 T1", (1.2, 3.5, 0.75), {"桌子", "table", "家具"}),
        ("机器人 R1", (0.0, 0.0, 0.4), {"机器人", "robot", "移动"}),
        ("货架 S1", (4.0, 2.0, 1.2), {"货架", "shelf", "仓储"}),
        ("人员 P1", (3.0, 4.0, 1.6), {"人员", "person", "动态"}),
    ]
    for name, pos, toks in objs:
        mem.add_node(ObjectNode(name, pos, confidence=0.97, semantic_tokens=set(toks)))
    mem.add_edge("工具箱 O1", "桌子 T1", "位于上方")
    mem.add_edge("桌子 T1", "机器人 R1", "可见")
    # 动态目标更新：人员移动 → 置信衰减
    mem.update_dynamic("人员 P1", (3.38, 4.1, 1.6), confidence=0.96)
    return mem


def run_once(instruction: str, seed: int = 0, dgx: bool = False) -> dict:
    rng = np.random.default_rng(seed)
    mem = build_demo_memory()
    planner = AgentPlanner(memory=mem)

    # ① Agent 规划
    hit = mem.pick_approach_pose(instruction)
    state = {"approach_pose": hit[1] if hit else None}
    tasks = planner.plan(instruction, state)

    # ② 工具层文本查询（对应3DGS语义地图可查询接口）
    candidates = mem.query(instruction, top_k=3)
    evidence_tokens = set()
    for c in candidates:
        evidence_tokens |= set(c["semantic_tokens"])

    # ③ 依据性证书 S104：模拟生成词元（含部分证据 + 少量无关词）
    gen_tokens = list(evidence_tokens)[:4] + ["无关词"]
    if seed == 2:  # 故意制造含禁用词元的样本，验证置零逻辑
        gen_tokens.append("[禁用引用]")
    cert = grounding_certificate(gen_tokens, evidence_tokens, banned=["[禁用引用]"])

    # ④ 世界模型隐空间风险推演 S105
    z = np.array([0.2, 0.1, 0.0, 0.0], dtype=float)
    goal = np.array([2.1, 0.5, 0.0, 0.0], dtype=float)
    T = np.eye(4) * 0.85
    actions = rng.normal(0, 0.15, size=(10, 4))
    risk = rollout_risk(z, actions, T, goal, K=5, gamma=0.9,
                        uncertainty=0.08, safety_cost=0.05)

    # ⑤ 风险路由 S106
    router = RiskRouter(cert_threshold=0.7, risk_threshold=3.0, recover_cycles=3)
    policy_action = actions[0]
    safe_action = np.zeros(4)
    decision = router.route(cert, risk.risk, policy_action, safe_action)

    # ⑥ 自我强化 S107（证书加权）
    params = np.array([0.5, -0.2, 0.1, 0.3])
    grad = rng.normal(0, 0.05, size=4)
    updated = self_reinforce_step(params, grad, cert, lr=0.01, grad_clip=1.0)

    # ⑦ 反思重规划（模拟一次失败）
    replan = planner.replan("遮挡", instruction, state)

    result = {
        "instruction": instruction,
        "seed": seed,
        "memory": mem.stats(),
        "candidates": candidates,
        "subtasks": [t.to_dict() for t in tasks],
        "grounding_certificate": round(cert, 4),
        "risk": risk.to_dict(),
        "route": {"route": decision.route, "reason": decision.reason},
        "self_reinforce": {
            "unchanged_when_zero_cert": bool(np.allclose(params, updated)) if cert == 0 else False,
            "param_delta": [round(float(x), 5) for x in (updated - params)],
        },
        "replan_count": planner.stats()["replans"],
        "replan_first": replan[0].to_dict() if replan else None,
        "gate": gate_check(run_days=4, accept_rate=0.85, vocab_size=mem.stats()["vocab_size"])[1],
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--instruction", default="拿到红色工具箱并返回起点")
    ap.add_argument("--seeds", type=str, default="0,1,2")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    results = [run_once(args.instruction, int(s)) for s in args.seeds.split(",")]
    summary = {
        "pipeline": "SpatialMemory -> AgentPlanner -> RSI Gate -> Execute -> Self-Reinforce",
        "runs": results,
        "checks": {
            "cert_zero_when_banned": any(r["grounding_certificate"] == 0 for r in results),
            "route_has_abstain": any(r["route"]["route"] == "abstain" for r in results),
            "gate_open": all(r["gate"]["gate_open"] for r in results),
        },
    }
    out = args.out or os.path.join(os.path.dirname(__file__), "pipeline_result.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print("SAVED", out)
    for r in results:
        print(f"  seed={r['seed']} cert={r['grounding_certificate']} risk={r['risk']['risk']} "
              f"route={r['route']['route']} subtasks={len(r['subtasks'])}")
    print("CHECKS", json.dumps(summary["checks"], ensure_ascii=False))


if __name__ == "__main__":
    main()
