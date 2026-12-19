# ros2-tf-xacro-lint

> 零 ROS 2 环境 URDF / SDF / `ros_gz_bridge` / Cartographer / Nav2 / Launch 静态体检与 TF 树可视化器
>
> 纯 Python 3.10+ 标准库实现（`PyYAML` 可选，未安装时自动切换内置安全 YAML 解析器）· Zero-CDN 离线单文件 SVG/HTML 审计报告 · MIT © 2026 苏炜炜

---

## 为什么做这个工具？

在真实 ROS 2（Humble / Jazzy）与 Gazebo Harmonic 课程/项目联调中，大量最耗时的崩溃并不是算法问题，而是**启动前就能静态发现的配置级错误**——例如把 `joint_state_publisher` 复制粘贴成第二个 `robot_state_publisher`、在 `ros_gz_bridge` YAML 里把 `Clock` 写成 `clock` 或重复定义 `/clock`、在 Jazzy Nav2 里漏掉 `enable_stamped_cmd_vel` 等。

`ros2-tf-xacro-lint` 将实际排查捕获的 **6 类真实 ROS 2 课程 Bug** 沉淀为毫秒级、**无需安装 ROS 2 / Gazebo / colcon** 的 CI 静态检查器，并输出零外部依赖（Zero-CDN）、严格 XML 合法且防 XSS 的 **内联 SVG TF2 树可视化报告**。

---

## 6 类真实课程 Bug 对照表

| 编号 | 真实踩坑现象 | 典型根因与运行时后果 | 对应规则 ID | 严重级别 |
| :--- | :--- | :--- | :--- | :---: |
| **Bug #1** | `ch6` `base_urdf/launch/robot.launch.py` 启动失败 / 关节未发布 | `jonit_state_pub` 变量拼写笔误并误复制了第二个 `robot_state_publisher`，漏启动 `joint_state_publisher` | `LAUNCH-DUP-RSP` | `ERROR` |
| **Bug #2** | URDF/Xacro 运动学与物理引擎异常 | KDL 根连杆含 `<inertial>`、视觉连杆缺 `<inertial>`、负质量或非正主对角惯量、joint 引用不存在 link、TF 环路或孤立 link | `URDF-KDL-ROOT-INERTIA` / `URDF-INERTIAL` / `URDF-JOINT-REF` / `TF-CYCLE` / `TF-ORPHAN` | `ERROR` |
| **Bug #3** | `ch7` `nav_car/config/with_odom_2d.lua` 漂移与语法隐患 | 文件名与 `odom_frame` 声明启用里程计，却写了 `use_odometry = false`（及 `use_imu_data = false`）；括号未闭合或缺 `return options` | `CARTO-ODOM-FALSE` / `CARTO-IMU-FALSE` / `CARTO-LUA-SYNTAX` | `ERROR` / `WARN` |
| **Bug #4** | `ros_gz_bridge` 桥接静默失败或时钟冲突 | 重复 `/clock` 条目、`rosgraph_msgs/msg/clock` 或 `gz.msgs.Imu` 大小写错误、硬编码 `/world/empty/` 前缀、缺少 `/imu` | `GZ-DUP-TOPIC` / `GZ-TYPE-CASE` / `GZ-WORLD-EMPTY` / `GZ-MISSING-IMU` | `ERROR` / `WARN` |
| **Bug #5** | 里程计转角误差巨大 / 建图变形 | URDF 左右轮 joint Y 间距、Xacro `wheel_separation`、Gazebo `DiffDrive` `<wheel_separation>` 与 YAML 配置数值不一致 | `WHEEL-SEP-MISMATCH` / `WHEEL-RADIUS-MISMATCH` | `ERROR` / `WARN` |
| **Bug #6** | Humble → Jazzy Nav2 迁移后底盘不动或规划无解 | Jazzy 遗漏 `enable_stamped_cmd_vel`（默认翻转 `true`）、混用 `base_footprint` / `base_link`、异常 `robot_radius` 或 `inflation_radius <= robot_radius` | `NAV2-STAMPED-CMD-VEL` / `NAV2-MIXED-FRAME` / `NAV2-ROBOT-RADIUS` / `NAV2-INFLATION-VS-RADIUS` | `ERROR` / `WARN` |

此外还内置额外防护规则：`LAUNCH-ARGS-SET`（捕获 `launch_arguments={'use_sim_time', 'true'}` 集合笔误与未调用 `.items()` 的裸字典）、`LAUNCH-USE-SIM-TIME`（检查 `use_sim_time` 透传）、`SDF-DUP-PLUGIN`（跨 SDF/URDF 检测重复世界级系统插件）以及 XML `<!ENTITY` 实体注入防护。

---

## 静态检查流水线

```mermaid
flowchart LR
    WS["ROS 2 Workspace"] --> D["文件发现与分类"]
    D --> U["URDF / Xacro<br/>安全表达式展开"]
    D --> S["SDF<br/>世界名与系统插件"]
    D --> Y["YAML 安全加载<br/>PyYAML / 内置回退"]
    D --> L["Cartographer .lua<br/>词法剥离注释/字符串"]
    D --> P["launch.py<br/>Python AST 分支分析"]

    U --> TF["TF2 图构建<br/>环路 / 孤儿 / KDL 检查"]
    U --> WM["跨文件轮距一致性<br/>wheel_separation / radius"]
    S --> Y
    Y --> WM

    TF --> R["ScanReport<br/>ERROR / WARN / INFO"]
    WM --> R
    L --> R
    P --> R

    R --> CLI["终端摘要 & Exit Code (0 / 1 / 2)"]
    R --> SVG["内联 XML-valid SVG TF2 树"]
    SVG --> HTML["Zero-CDN XSS-safe HTML 报告"]
    R --> JSON["report.json"]
```

---

## 快速开始

### 1. 安装（零强制依赖）

```bash
# 直接在仓库内运行（无需 pip install）
python -m ros2lint demo --out demo_output

# 或以可编辑模式安装 CLI 命令 ros2lint（PyYAML 为可选加速依赖）
pip install -e .
pip install -e ".[yaml]"
```

### 2. 内置 Demo：Buggy 课程故障夹具 vs Clean `patrol_bot` 基线

```bash
python -m ros2lint demo --out demo_output
```

- `buggy_ws` 触发全部 `Bug #1`–`Bug #6`（**22 errors, 4 warnings**），对应 `scan` 退出码 `1`。
- `clean_ws` 对齐 `patrol_bot` 几何与双发行版契约（**0 errors, 0 warnings**，`9 links / 8 joints / 0 cycles / 0 orphans`），对应 `scan` 退出码 `0`。
- 自动输出：
  - `demo_output/report.html`：包含两棵内联 SVG TF2 树的对照审计报告（支持深浅色切换与严重度筛选）
  - `demo_output/buggy_tf_tree.svg` / `demo_output/clean_tf_tree.svg`
  - `demo_output/demo_summary.json`

### 3. 扫描真实 ROS 2 工作空间

```bash
# Jazzy 模式（默认）
python -m ros2lint scan /path/to/ros2_ws --distro jazzy --out audit_out

# Humble 模式
python -m ros2lint scan /path/to/ros2_ws --distro humble --json
```

退出码约定：
- `0`：`ERROR` 数量为 `0`（通过门禁）
- `1`：发现 ≥ 1 个 `ERROR`
- `2`：目标目录不存在或参数错误

---

## GitHub Actions CI 集成片段

```yaml
name: ROS 2 Static Lint
on: [push, pull_request]

jobs:
  ros2lint:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-python@v5
        with:
          python-version: "3.11"
      - name: Run ros2-tf-xacro-lint (zero ROS 2 install)
        run: |
          pip install ./ros2-tf-xacro-lint
          ros2lint scan ./ros2_ws --distro jazzy --out lint_report
      - uses: actions/upload-artifact@v4
        if: always()
        with:
          name: ros2lint-report
          path: lint_report/
```

---

## 运行测试

```bash
# unittest（零第三方依赖）
python -m unittest discover -s tests -v

# 若安装了 pytest，同样兼容
pytest -v
```

---

## 仓库结构

```text
ros2-tf-xacro-lint/
├── .github/workflows/ci.yml   # Python 3.10–3.13 CI 矩阵（unittest + demo）
├── .gitignore
├── LICENSE                    # MIT License (2026 苏炜炜)
├── pyproject.toml
├── README.md
├── ros2lint/
│   ├── __init__.py
│   ├── __main__.py
│   ├── cli.py                 # scan / demo 子命令与退出码
│   ├── fixtures.py            # 内置 buggy 课程故障夹具 & clean patrol_bot 基线
│   ├── rules.py               # URDF/Xacro/SDF/Bridge/Lua/Nav2/Launch 静态分析器
│   └── tf_viz.py              # Zero-CDN XML-valid SVG TF2 树与 HTML 审计报告
└── tests/
    └── test_ros2lint.py       # 15 项单元测试与集成测试（覆盖正/反例、SVG、XSS、CLI）
```

---

## 许可证

[MIT License](LICENSE) © 2026 苏炜炜
