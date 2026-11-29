# linker-sim-viser

[English](README.md) · [简体中文](README_zh.md)

[Linker Sim 项目总览](https://github.com/linker-bot/linker-sim/blob/main/README_zh.md) · 机械臂与灵巧手数据回放

![LinkerBot 与 Viser](docs/images/banner.png)

在浏览器中回放已录制的灵心巧手机械臂和灵巧手数据。拖动时间轴即可查看任意一帧的工作站姿态，也可显示末端轨迹和手部开合标记。内置六份 A7 Lite 配置。

CPU 物理仿真和交互操控见 [linker-sim-mujoco](https://github.com/linker-bot/linker-sim-mujoco)，其中的 Viser 查看器显示实时仿真状态。GPU 仿真与训练见 [linker-sim-isaac](https://github.com/linker-bot/linker-sim-isaac)。

## 快速开始

准备 Python 3.11 或更高版本、uv 和 Git LFS。拉取工作站模型和网格后，即可播放内置合成数据：

```bash
git lfs install
git clone --recurse-submodules https://github.com/linker-bot/linker-sim-viser.git
cd linker-sim-viser
git -C packages/linker-robot-assets lfs pull
uv sync --locked
uv run linker-sim-viser doctor
uv run linker-sim-viser replay --demo
```

`doctor` 检查六份配置，完成后输出 `All checks passed.`。打开 `replay` 打印的地址并点击 **Play**。左手在第 60 帧闭合，在第 120 帧重新张开。拖动 **Frame** 可以逐帧观察。播放自己的数据时，执行 `uv run linker-sim-viser replay --robot a7_lite_l6_dc --episode path/to/episode`。

## 工作站架构

![录制数据经过选流、解码和正运动学计算后，用于浏览器中的机器人姿态、时间轴和可选标记。](docs/images/workstation-architecture-zh.gif)

## 文档

- [回放控件、机器人配置与录制格式](docs/zh-CN/replay.md)
- [转换左侧或右侧的 UMI-Dex MCAP 录制](docs/zh-CN/replay.md#umi-dex-离线转换)
- [安装发行版 wheel](docs/zh-CN/replay.md#安装发行版-wheel) · [运行测试](docs/zh-CN/replay.md#开发与测试)

## 版本

| 组件 | 版本 |
| --- | --- |
| Python 发行包与 CLI | `linker-sim-viser` 0.1.0 · [GitHub Releases](https://github.com/linker-bot/linker-sim-viser/releases) |
| Python 导入 | `linker_sim_viser` · Python ≥3.11 |
| 锁定的查看器依赖 | Viser 1.1.0 · yourdfpy 0.0.60 |
| 录制数据 | SDK 格式 1.4 · `telemetry.npz` 与 `metadata.json` |
| 机器人资产与解码器 | [linker-sim-assets 提交 321a1af](https://github.com/linker-bot/linker-sim-assets/tree/321a1afc4db70ec5366eafc556f03626e6e848ba) |

## 许可证

查看器及内置合成数据使用 [MIT 许可证](LICENSE)。依赖和工作站资产的授权见[第三方声明](THIRD_PARTY_NOTICES.md)。
