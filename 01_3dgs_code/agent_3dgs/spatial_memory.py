# -*- coding: utf-8 -*-
"""Spatial Memory：三维场景图 + 时序记忆 + 动态目标置信。

对应开题PPT第16页：观测 → 建图(3DGS) → 追踪(动态目标) → 记忆更新(场景图+时序) → 辅助决策(Agent/VLA)。
本模块不依赖CUDA：把3DGS地图抽象成可查询的高斯/对象节点，便于无GPU环境先跑通逻辑闭环。
"""
from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, field
import math
import re
import time
from typing import Dict, Iterable, List, Optional, Tuple


@dataclass
class ObjectNode:
    """一个可查询的对象节点（由3DGS语义高斯聚类而来）。"""
    name: str
    position: Tuple[float, float, float]
    confidence: float = 0.95
    ts: float = field(default_factory=time.time)
    dynamic: bool = False
    semantic_tokens: set = field(default_factory=set)
    approach_offset: Tuple[float, float, float] = (0.0, -0.8, 0.0)  # 接近位姿相对偏移

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "position": list(self.position),
            "confidence": round(self.confidence, 4),
            "ts": round(self.ts, 3),
            "dynamic": self.dynamic,
            "semantic_tokens": sorted(self.semantic_tokens),
            "approach_pose": self.approach_pose(),
        }

    def approach_pose(self) -> List[float]:
        return [self.position[i] + self.approach_offset[i] for i in range(3)]


def tokenize(text: str) -> set:
    """中英文混合词元化：拉丁按词边界，中文按相邻二元组（与专利S102一致）。"""
    text = text.lower()
    tokens = set(re.findall(r"[a-z0-9]+", text))
    zh = re.findall(r"[\u4e00-\u9fff]+", text)
    for seg in zh:
        if len(seg) == 1:
            tokens.add(seg)
        else:
            tokens.update(seg[i:i + 2] for i in range(len(seg) - 1))
    return tokens


class SpatialMemory:
    """三维场景图 G=(V,E) + 时序记忆。

    - 静态节点：来自3DGS语义高斯聚类，位置稳定。
    - 动态节点：带轨迹与置信，随时间衰减，供Agent判断是否需要重观测。
    """

    def __init__(self, decay_half_life: float = 600.0, max_history: int = 2000):
        self.nodes: Dict[str, ObjectNode] = {}
        self.edges: Dict[str, set] = defaultdict(set)
        self.history: deque = deque(maxlen=max_history)
        self.decay_half_life = decay_half_life
        self.vocab: set = set()

    def add_node(self, node: ObjectNode) -> None:
        key = node.name
        if key in self.nodes:
            old = self.nodes[key]
            old.position = node.position
            old.confidence = max(old.confidence, node.confidence)
            old.ts = node.ts
            old.dynamic = node.dynamic
            old.semantic_tokens |= node.semantic_tokens
        else:
            self.nodes[key] = node
        self.vocab |= node.semantic_tokens
        self.history.append((key, list(node.position), node.ts, node.confidence))

    def add_edge(self, a: str, b: str, relation: str = "adjacent") -> None:
        self.edges[a].add(f"{relation}:{b}")
        self.edges[b].add(f"{relation}:{a}")

    def update_dynamic(self, name: str, position: Tuple[float, float, float],
                       confidence: float, ts: Optional[float] = None) -> None:
        """动态目标轨迹更新；位置变化触发置信重估。"""
        ts = ts or time.time()
        if name in self.nodes:
            node = self.nodes[name]
            delta = math.dist(node.position, position)
            # 位置变化越大、间隔越久 → 置信衰减越快
            factor = 2 ** (-max(ts - node.ts, 0.0) / self.decay_half_life)
            node.confidence = max(0.0, min(1.0, confidence * factor * (1.0 / (1.0 + delta))))
            node.position = position
            node.ts = ts
            node.dynamic = True
        else:
            self.add_node(ObjectNode(name, position, confidence, ts, dynamic=True))
        self.history.append((name, list(position), ts, confidence))

    def _score(self, node: ObjectNode, query_tokens: set) -> float:
        if not query_tokens:
            return 0.0
        inter = len(node.semantic_tokens & query_tokens)
        union = len(node.semantic_tokens | query_tokens) or 1
        # Jaccard + 置信 + 时序新鲜度
        fresh = 2 ** (-(time.time() - node.ts) / self.decay_half_life)
        return (inter / union) * 0.7 + node.confidence * 0.2 + fresh * 0.1

    def query(self, text: str, top_k: int = 5, min_score: float = 0.05,
              dynamic_penalty: float = 0.5) -> List[dict]:
        """文本 → 三维候选区域。动态目标按比例降权，不直接删除（保留可查询性）。"""
        qt = tokenize(text)
        scored = []
        for node in self.nodes.values():
            s = self._score(node, qt)
            if node.dynamic:
                s *= dynamic_penalty
            if s >= min_score:
                d = node.to_dict()
                d["score"] = round(s, 4)
                scored.append(d)
        scored.sort(key=lambda x: x["score"], reverse=True)
        return scored[:top_k]

    def pick_approach_pose(self, text: str) -> Optional[Tuple[str, List[float], float]]:
        """文本查询 → (目标名, 可达接近位姿, 置信)。这是Agent可直接调用的工具输出。"""
        cands = self.query(text, top_k=1)
        if not cands:
            return None
        c = cands[0]
        return c["name"], c["approach_pose"], c["score"]

    def stats(self) -> dict:
        return {
            "nodes": len(self.nodes),
            "static": sum(1 for n in self.nodes.values() if not n.dynamic),
            "dynamic": sum(1 for n in self.nodes.values() if n.dynamic),
            "edges": sum(len(v) for v in self.edges.values()) // 2,
            "history": len(self.history),
            "vocab_size": len(self.vocab),
        }
