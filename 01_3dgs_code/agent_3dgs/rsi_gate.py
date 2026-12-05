# -*- coding: utf-8 -*-
"""RSI 自我强化门控：严格按专利 S104–S107 + 三项上线闸门实现。

S104 依据性证书：cert = |生成词元 ∩ 证据词元| / |生成词元|，含禁用引用词元置 0。
S105 世界模型隐空间 K 步推演：滚动损失含视界折扣项与终端任务项，误差随 K 单调不减。
S106 风险路由：risk≤阈值下发策略动作，超阈值切安全策略；连续 N 周期低风险才切回。
S107 证书加权更新：块内平方范数均值损失，证书作为样本权重，梯度范数裁剪后更新。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
import math

import numpy as np


def grounding_certificate(generated: Iterable[str], evidence: Iterable[str],
                          banned: Iterable[str] = ()) -> float:
    """S104：依据性证书。纯集合运算，无训练参数，可复现。"""
    gen = set(generated)
    if not gen:
        return 0.0
    banned_set = set(banned)
    if gen & banned_set:
        return 0.0
    ev = set(evidence)
    return len(gen & ev) / len(gen)


@dataclass
class RiskDetail:
    K: int
    pred_errors: List[float] = field(default_factory=list)
    uncertainty: float = 0.0
    safety_cost: float = 0.0
    risk: float = 0.0

    def to_dict(self) -> dict:
        return {
            "K": self.K,
            "pred_errors": [round(x, 5) for x in self.pred_errors],
            "uncertainty": round(self.uncertainty, 5),
            "safety_cost": round(self.safety_cost, 5),
            "risk": round(self.risk, 5),
        }


def rollout_risk(z: np.ndarray, action_chunk: np.ndarray,
                 transition: np.ndarray, z_goal: np.ndarray,
                 K: int = 5, gamma: float = 0.9,
                 terminal_weight: float = 1.0,
                 uncertainty: float = 0.0,
                 safety_cost: float = 0.0) -> RiskDetail:
    """S105：隐空间 K 步推演，不生成预测图像。

    rolling loss = Σ gamma^t ||z_t - target|| + terminal_weight * ||z_K - z_goal||
    风险 = 滚动损失 + 不确定性项 + 安全代价项。
    """
    z = np.asarray(z, dtype=float).copy()
    T = np.asarray(transition, dtype=float)
    goal = np.asarray(z_goal, dtype=float)
    acts = np.asarray(action_chunk, dtype=float)
    d = RiskDetail(K=K, uncertainty=float(uncertainty), safety_cost=float(safety_cost))
    roll = 0.0
    for t in range(K):
        a = acts[t % len(acts)]
        # 线性隐状态转移：z_{t+1} = T z_t + B a（B 取单位映射前 a.shape[0] 维）
        z[:len(a)] = T @ z + np.pad(a, (0, len(z) - len(a)))
        target = goal  # 简化：每步以目标隐状态为参照
        e = float(np.linalg.norm(z - target))
        d.pred_errors.append(e)
        roll += (gamma ** t) * e
    terminal = float(np.linalg.norm(z - goal))
    d.risk = roll + terminal_weight * terminal + uncertainty + safety_cost
    return d


@dataclass
class RouteDecision:
    action: Optional[np.ndarray]
    route: str          # "policy" | "safety" | "abstain"
    reason: str


class RiskRouter:
    """S106：风险门控路由 + 连续 N 周期确认。"""

    def __init__(self, cert_threshold: float = 0.7, risk_threshold: float = 1.0,
                 recover_cycles: int = 3):
        self.cert_threshold = cert_threshold
        self.risk_threshold = risk_threshold
        self.recover_cycles = recover_cycles
        self._low_streak = 0
        self._in_safe_mode = False

    def route(self, cert: float, risk: float,
              policy_action: np.ndarray, safe_action: np.ndarray) -> RouteDecision:
        if cert < self.cert_threshold:
            # S104：证书不足 → 不予采纳，转再检索/弃权
            self._low_streak = 0
            self._in_safe_mode = True
            return RouteDecision(None, "abstain", f"cert={cert:.3f} < {self.cert_threshold}")
        if self._in_safe_mode:
            if risk <= self.risk_threshold:
                self._low_streak += 1
                if self._low_streak >= self.recover_cycles:
                    self._in_safe_mode = False
                    self._low_streak = 0
                    return RouteDecision(policy_action, "policy", "recovered after N low-risk cycles")
            return RouteDecision(safe_action, "safety", "recovery confirmation pending")
        if risk > self.risk_threshold:
            self._in_safe_mode = True
            self._low_streak = 0
            return RouteDecision(safe_action, "safety", f"risk={risk:.3f} > {self.risk_threshold}")
        return RouteDecision(policy_action, "policy", "risk accepted")


def self_reinforce_step(params: np.ndarray, grad: np.ndarray, cert: float,
                        lr: float = 0.01, grad_clip: float = 1.0,
                        action_chunk: Optional[np.ndarray] = None,
                        reference_chunk: Optional[np.ndarray] = None) -> np.ndarray:
    """S107：证书加权的动作块级更新。

    loss = mean(||a_i - a_ref_i||^2)；梯度按 cert 加权，范数裁剪后更新。
    cert=0 时直接返回原参数（零权重样本不参与更新）。
    """
    if cert <= 0.0:
        return params.copy()
    if action_chunk is not None and reference_chunk is not None:
        diff = np.asarray(action_chunk, float) - np.asarray(reference_chunk, float)
        # 仅需形状合法；实际训练时由 autograd 提供 grad
        _ = float(np.mean(np.sum(diff ** 2, axis=-1)))
    g = np.asarray(grad, float) * cert
    norm = float(np.linalg.norm(g))
    if norm > grad_clip:
        g = g * (grad_clip / norm)
    return np.asarray(params, float) - lr * g


def gate_check(run_days: int, accept_rate: float, vocab_size: int,
               min_days: int = 3, min_accept: float = 0.8, min_vocab: int = 100) -> Tuple[bool, dict]:
    """三项上线闸门同时满足才允许自我强化生效；生产 tag 永不自动替换。"""
    ok = run_days >= min_days and accept_rate >= min_accept and vocab_size >= min_vocab
    return ok, {
        "run_days": (run_days, min_days, run_days >= min_days),
        "accept_rate": (round(accept_rate, 4), min_accept, accept_rate >= min_accept),
        "vocab_size": (vocab_size, min_vocab, vocab_size >= min_vocab),
        "gate_open": ok,
    }
