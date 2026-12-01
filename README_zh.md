# adapter-robot-CVTE-A3T

[English](README.md) | [简体中文](README_zh.md)

## 节点接口与接线

CVTE A3T 机器人适配器仓库。驱动实现与虚拟设备示例正在评审中。

当前 `main` 仅有文档，运行入口、Dora 端口、版本清单、Endpoint 描述符及 Tool 映射均有待实现合入。

提案中的虚拟设备图使用 `robot-cvte-a3t run --fake --role follower`。定时器接入 `tick`，动作源接入 `action`，机器人的 `state` 回传给动作源并送至状态打印节点。 [实现 PR](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/pull/1) · [提案中的 dataflow](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/blob/de25b5c80ac25aa384cd8262a270349ccea7f154/examples/02_dora_tests/dataflow.yaml)
