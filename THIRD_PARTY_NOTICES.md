# 第三方说明

本仓代码以 Apache License 2.0 发布（见 `LICENSE`）。以下第三方内容不随本仓分发，获取方式见各行链接。

## 厂商资料（不随仓库公开，只保留链接）

| 内容 | 来源 | 授权 | 处理 |
|---|---|---|---|
| A3-T URDF、STL 网格（ROS 2 包 `carm_a3t`） | [CArm 用户文档中心](https://cvte-bot.feishu.cn/wiki/GyGbwKeWMiqEfDk80QXc9zeCnjf)（飞书，需登录） | 未声明（`package.xml` 许可证一栏为 "TODO"） | `.gitignore` 排除；下载与放置步骤、SHA256 见 `assets/README.md` |
| 由上述网格导出的 GLB | 本仓 `scripts/mjcf_to_glb.py` 生成 | 随厂商网格 | `.gitignore` 排除，需要时本地生成 |
| A3-T 产品手册、软件开发手册、STEP 模型 | 同上文档中心；产品页 <https://www.cvte.com/product/flexiblemanipulator> | 未声明 | 不入库，只在 README 中引用 |

## 运行依赖（另行安装，不随本仓分发）

| 包 | 版本 | 授权 | 说明 |
|---|---|---|---|
| pycarm（包名 `carm`） | 0.1.20260731（<https://github.com/cvte-robotics/pycarm> 提交 `126fbbe`） | 仓库未附授权文件 | 厂商 SDK，从 GitHub 安装；它依赖的 zeroconf 为 LGPL-2.1-or-later |
| forge-msgs、forge-common、forge-robot | 2.1.0、2.1.0、2.0.0 | Apache-2.0 | PyPI |
| dora-rs、dora-rs-cli | 1.0.1 | MIT（以包元数据为准） | PyPI |
| mujoco_sim（operator-simulator-mujoco） | 2.0.2 | Apache-2.0 | GitHub 发布页 wheel |
| mujoco-core | 4.0.1 | Apache-2.0 | 由 mujoco_sim 带入 |
| numpy、PyYAML、opencv-python | — | BSD-3-Clause 等、MIT、Apache-2.0 | PyPI |
| trimesh、pygltflib | — | MIT | 可选，仅用于离线生成 GLB |
| pyorbbecsdk2 | 2.1.2 | 包元数据未声明，以上游仓库为准 | 可选，仅用于相机录像 |
