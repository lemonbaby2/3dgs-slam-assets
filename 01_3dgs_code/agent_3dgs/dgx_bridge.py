# -*- coding: utf-8 -*-
"""DGX LightNav-0 执行器桥接（只读调用，不修改 DGX 上的代码/权重/config）。

DGX: spark-a8d2 / Tailscale 100.97.27.19:22 / nvidia:nvidia
checkpoint: /home/nvidia/microduck-course-run/checkpoints/LightNav-0 (9.1 GB)
注意：GB10 = sm_121；torch cu128 最高支持 sm_120，必须用 cu129/cu130 环境。
"""
from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Optional

import paramiko

HOST = "100.97.27.19"
USER = "nvidia"
PWD = "nvidia"
CKPT = "/home/nvidia/microduck-course-run/checkpoints/LightNav-0"
ENV_LIGHTNAV = "/home/nvidia/microduck-course-run/envs/lightnav/bin/python"   # torch 2.9.1+cu129
ENV_CU130 = "/home/nvidia/wallx-env/bin/python"                               # torch 2.10.0+cu130


@dataclass
class PredictResult:
    ok: bool
    stdout: str
    stderr: str
    command: str
    waypoints: Optional[list] = None


class DGXBridge:
    def __init__(self, host: str = HOST, user: str = USER, pwd: str = PWD,
                 python_bin: str = ENV_LIGHTNAV, timeout: int = 900):
        self.host = host
        self.user = user
        self.pwd = pwd
        self.python_bin = python_bin
        self.timeout = timeout
        self._client: Optional[paramiko.SSHClient] = None

    def connect(self):
        if self._client is None:
            cli = paramiko.SSHClient()
            cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            cli.connect(self.host, 22, self.user, self.pwd, timeout=45,
                        allow_agent=False, look_for_keys=False,
                        banner_timeout=45, auth_timeout=45)
            self._client = cli
        return self._client

    def close(self):
        if self._client is not None:
            self._client.close()
            self._client = None

    def run(self, command: str) -> tuple:
        cli = self.connect()
        _, so, se = cli.exec_command(command, timeout=self.timeout)
        out = so.read().decode("utf-8", "replace")
        err = se.read().decode("utf-8", "replace")
        return out, err

    def gpu(self) -> str:
        out, _ = self.run("nvidia-smi --query-gpu=name,compute_cap,memory.used,utilization.gpu --format=csv,noheader")
        return out.strip()

    def predict(self, video: str, instruction: str, task: str = "vln",
                backend: str = "hf", horizon: int = 10, device: str = "cuda") -> PredictResult:
        """调用 lightnav-predict CLI（headless，不启动服务、不改配置）。"""
        # GB10 = sm_121：必须用 cu129 环境 + 显式 arch list，否则 triton JIT 报 nvrtc -arch invalid
        runner = "/home/nvidia/microduck-course-run/envs/lightnav/bin/lightnav-predict"
        cmd = (
            f"TORCH_CUDA_ARCH_LIST=12.1 {runner} "
            f"--model_path {CKPT} "
            f"--action_tokenizer_bundle {CKPT}/action_tokenizer "
            f"--video {video} --instruction '{instruction}' "
            f"--task {task} --backend {backend} --device {device} --horizon {horizon} "
            f"--num_history_frames 4 2>&1 | tail -60"
        )
        out, err = self.run(cmd)
        ok = ("nvrtc: error" not in out) and ("Traceback" not in out) and ("error:" not in out[-500:])
        return PredictResult(ok=ok, stdout=out, stderr=err, command=cmd)
