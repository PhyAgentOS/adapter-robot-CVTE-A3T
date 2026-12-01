# adapter-robot-CVTE-A3T

[English](README.md) | [简体中文](README_zh.md)

## Node interfaces and wiring

Repository for the CVTE A3T robot adapter. The implementation and its fake-device example are under review.

The current `main` tree contains documentation only. A runnable entry point, Dora ports, version manifest, Endpoint descriptor and Tool bindings have yet to land on this branch.

The proposed fake-device graph starts `robot-cvte-a3t run --fake --role follower`. Its timer feeds `tick`, the action source feeds `action`, and the robot publishes `state` to a state printer and the action source. [Implementation PR](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/pull/1) · [Proposed dataflow](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/blob/de25b5c80ac25aa384cd8262a270349ccea7f154/examples/02_dora_tests/dataflow.yaml)
