# Gitee 推送待办（GitHub 已完成）

## 当前状态

| 平台 | 仓库 | 状态 |
|---|---|---|
| **GitHub** | `lemonbaby2/3dgs-slam-assets` | ✅ **已推送完成**：commit `aebdd457`，7 个根目录项，46 个 LFS 对象（7.2GB），README 2778 字节，在线核验 200 |
| **Gitee** | `li-zipeng123/3dgs-slam-assets` | ⏸ **待推送**：本地 commit 已就绪，缺 API 私人令牌建仓 |

## 为什么 Gitee 没自动推

1. 本机 `~/.git-credentials` 里存的是 Gitee **登录密码**（11 位），不是 API token。
2. Gitee API `/v5/user/repos` 只认私人令牌 → 用登录密码 / Basic auth 都返回 `401 Unauthorized: Access token does not exist`。
3. Gitee **不支持 push 到不存在的仓库自动建仓**（实测 `404 not found`）。

## 你需要做的（2 分钟）

1. 浏览器打开：https://gitee.com/profile/personal_access_tokens
2. 点「生成新令牌」，勾选 **`repo`** 权限（全部仓库读写），复制 token。
3. 在 Gitee 网页上手动新建空仓库 `3dgs-slam-assets`（公开/私有随意，**不要**勾选"初始化 README"）。
4. 把 token 告诉我，或自己跑下面脚本。

## 一键推送脚本（自己跑）

在 Git Bash 中执行（把 `<TOKEN>` 换成你的私人令牌）：

```bash
cd "E:/3dgs_slam_assets_stage"

# 用 token 直推（Gitee 不需要代理）
env -u HTTPS_PROXY -u HTTP_PROXY -u https_proxy -u http_proxy \
  git push -f "https://li-zipeng123:<TOKEN>@gitee.com/li-zipeng123/3dgs-slam-assets.git" HEAD:master
```

如果 LFS 报 locksverify 错误，先执行：

```bash
git config lfs.https://gitee.com/li-zipeng123/3dgs-slam-assets.git/info/lfs.locksverify false
```

> 注意：Gitee 免费版 LFS 容量有限（默认 1GB），本仓库 LFS 对象约 7.2GB，**可能需要在 Gitee 后台开通/购买 LFS 扩容**，或改用「只推代码 + 数据外链」方案。

## 资产清单（已推送到 GitHub）

| 目录 | 内容 | 体量 |
|---|---|---|
| `01_3dgs_code/` | Dy3DGS-SLAM 验证代码、3DGS 官方实现、agent_3dgs 语义原型 | 220 MB |
| `02_synthetic_data/` | 本机 Thesis 3DGS 实验复刻数据 | 8.5 MB |
| `03_slam_workspace/` | slam_nav_ws / slam_nav_pkg / slam_out | 1.1 GB |
| `04_rosbag_datasets/` | 37 个机器人传感器 rosbag | 5.0 GB |
| `05_g3d_slam_runs/` | g3d_slam 运行产物（frames 打包为 tar.gz） | 1.7 GB |

GitHub 地址：https://github.com/lemonbaby2/3dgs-slam-assets
