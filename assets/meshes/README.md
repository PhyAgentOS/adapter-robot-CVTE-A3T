# meshes

URDF 引用的 10 个厂商 STL 网格放在这里：`base_link`、`link1`–`link6`、`gripper_base`、`gripper_left`、`gripper_right`（来自厂商 ROS 2 包 `carm_a3t` 的 `meshes/`）。仿真模型 `assets/mjcf/` 加载时需要它们。

厂商文件不随仓库公开，本目录在仓库里只有这份说明。下载和放置步骤见 [`../README.md`](../README.md) 的"获取厂商文件"一节，放好后在 `assets/` 执行 `sha256sum -c SHA256SUMS` 核对。
