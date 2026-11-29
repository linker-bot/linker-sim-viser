# 回放指南

## 查看器配置

`configs/viewer.yaml` 保存回放与标注的默认值（用 `--viewer-config PATH` 覆盖）。两种可视化标注**默认关闭**，可按需在此开启：

```yaml
shadows: true        # 默认光源是否投射阴影（默认：true，见下文）
trails:
  enabled: true      # 每个配置的 ee_frame 一条彗星式末端轨迹（默认：false）
  max_points: 500    # 可见尾迹长度（帧数）；更早的点会滑出
keyposes:
  enabled: true      # 在检测到的抓取/释放事件处显示 3D "grasp_close@N" / "release@N" 标记（默认：false）
```

### 回放性能

[PR #16](https://github.com/linker-bot/linker-sim-viser/pull/16) 的测试记录为服务端约 4 ms/帧，30 fps 时网络流量约 0.2 MB/s。受测场景含 140 万至 190 万个三角面。实际显示帧率还取决于客户端 GPU、屏幕分辨率和阴影设置。

回放卡顿时，有两个关键选项：

- **`shadows: false`**。阴影默认开启（与 viser 默认一致），因此开箱画面不变。Viser 默认光源会投射一张三级联 1024² PCSS 阴影贴图，且每帧重算，因此开启阴影会让每帧把整个场景绘制约 4 次（1 次颜色 pass + 3 次阴影深度 pass）。当客户端 GPU 成为瓶颈时，关闭阴影是收益最大的单项优化。
- 在查看器 URL 后加 **`?fixedDpr=0.5`**（例如 `http://localhost:8080/?fixedDpr=0.5`），或使用 viser 开发面板中的 "Device Pixel Ratio" 下拉框。Viser 的自适应 DPR 不会低于 `devicePixelRatio` 的 0.75 倍，因此高分屏上受 GPU 限制的客户端无法自行降级。

如果仍然很慢，请检查 `chrome://gpu`——若浏览器已回退到软件 WebGL，无论怎么配置该场景都只有个位数帧率。

`trails.max_points` 将可见尾迹限制为该帧数（30 fps 下 500 帧约 16.7 秒），使每帧的轨迹开销保持恒定，而不随片段长度增长。

## 添加新的机器人配置

`configs/robots/*.yaml` 把 npz 的列映射到 URDF 关节，并声明要绘制轨迹的连杆：

```yaml
urdf_path: 相对或绝对路径/指向/workstation.urdf

streams:
  - key: qpos           # npz 键名
    slice: [0, 7]       # 列范围（可选）
    joints:             # 按列顺序排列的 URDF 关节名 —— 以此为准
      - arm_left_L1_Joint
      - ...
  - key: qpos
    slice: [14, 20]
    joints: [...]
    decoder: {kind: linkerhand_l6, side: left, sdk_range: [0, 255]}

ee_frames:
  - {label: left_tcp,  link: hand_left_lh_hand_base_link,  color: [80, 140, 220]}
  - {label: right_tcp, link: hand_right_rh_hand_base_link, color: [230, 130, 60]}
```

## 录制格式与机器人配置

把含有 `telemetry.npz` 和 `metadata.json` 的目录传给 `replay --episode`。配置选用的遥测流都是二维数组，帧数必须相同且大于零。可提供正数 `dt`（秒）或 `fps`，两者均缺省时按 30 Hz 播放。允许只读取部分列。四份 DC 配置覆盖 A7 Lite 搭配 L6、O6、L20 Lite、L25；另两份 L6 UMI 配置分别驱动左侧或右侧。选择 L25 配置时还需核对录制是否保留原始 SDK 的预留槽位。

手部角度采用资产解码器的 `linear-fit-v0` 近似映射，关节回放会呈现原始数据中的传感器跳变。关键姿态取四指掌指关节的弯曲通道并应用中值滤波，标记手部开合，物体是否接触需要独立验证。UMI 转换后的手部数据以弧度保存，没有用于开合标记的原始 SDK 流。末端轨迹在工作站坐标系中通过正运动学计算。默认相机位置和轨迹尺寸按 A7 Lite 设置。

## UMI-Dex 离线转换

执行 `uv sync --locked --extra umi` 安装转换依赖。输入目录中的 MCAP 分段须含手腕位姿和 L6 手部数据。按实际录制选择一侧，百分制录制加 `--sdk-max 100`。转换后可检查终端输出的 IK 残差。

```bash
uv run --extra umi linker-sim-viser convert-umi --episode bags/left --side left --output converted/left
uv run linker-sim-viser replay --robot a7_lite_l6_umi_left --episode converted/left
uv run --extra umi linker-sim-viser convert-umi --episode bags/right --side right --output converted/right
uv run linker-sim-viser replay --robot a7_lite_l6_umi_right --episode converted/right
```

已有输出会阻止转换，显式指定 `--force` 会把上一版完整保留在旁边的备份目录。锚点和 IK 参数见 `convert-umi --help`。查看器每次播放一条 episode，目前没有人工标注编辑、多条数据浏览或相机视频同步功能。

## 安装发行版 wheel

按首页步骤检出资产子模块并拉取 Git LFS 文件。在仓库目录中，把下载的 wheel 和固定版本的资产安装到同一个 Python 环境：

```bash
uv venv
uv pip install -e ./packages/linker-robot-assets /path/to/linker_sim_viser-0.1.0-py3-none-any.whl
source .venv/bin/activate
cd /tmp
linker-sim-viser doctor
linker-sim-viser replay --demo
```

## 开发与测试

执行 `uv sync --locked --extra dev --extra umi`，再运行 `uv run --no-sync pytest -q`。内置合成数据覆盖每次检出的加载测试。额外的硬件录制测试在本地有 `data/episode_000000` 时运行。
