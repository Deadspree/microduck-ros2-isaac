# MicroDuck 与 XGO Duck 机器人工作区

[English](README.md) · [目录说明（英文）](docs/common/repository-layout.md)

请先选择机器人。模型、脚本、配置和上游版本按机器人独立管理，ROS 2 共用一个工作区。

| 机器人 | 入门 | 当前功能 |
| --- | --- | --- |
| MicroDuck | [MicroDuck 教程](robots/microduck/README.zh-CN.md) | ROS 2/RViz、MuJoCo、Isaac Sim 和 Isaac Lab 训练 |
| XGO Duck | [XGO Duck 教程（英文）](robots/xgoduck/README.md) | CPU MuJoCo 行走与技能演示，以及实验性实体运行时桥接 |

XGO 实体设计有 15 个电机，但当前厂商仿真模型只有 14 个主动关节，没有独立鸟喙关节。
MicroDuck 的 ROS 描述和 production 模型包含鸟喙，历史仿真资源还保留了 14 关节版本。
请使用对应机器人的模型和策略配置。

主要目录：

- `robots/<robot>/`：实现、资源和上游版本锁定。
- `ros2_ws/src/<robot>/`：ROS 2 包，包名保持不变。
- `docs/microduck/`、`docs/xgoduck/`、`docs/common/`：分机器人文档及公共说明。
- `tests/<robot>/`、`artifacts/<robot>/`：测试和历史结果。
- `reference/<robot>/`、`work/<robot>/`：不纳入版本控制的下载、环境和输出。

命令直接使用 `robots/<robot>/scripts/` 或 `shared/scripts/` 路径；根目录下的旧兼容入口已移除。
详细操作请进入相应机器人的教程。
原始兼容代码采用 Apache-2.0；上游模型、网格和权重的条款请查看各机器人的 `NOTICE.md`。
