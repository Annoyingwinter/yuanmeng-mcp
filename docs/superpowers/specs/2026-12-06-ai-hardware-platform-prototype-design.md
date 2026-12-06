# AI 硬件设计平台原型 v1 正式设计文档（甲+ / A+）

> **日期**：2026-12-06  
> **状态**：已批准（已落实评审 A1–A5 与 B1–B10 全部修订，进入实施计划阶段）  
> **技术路线**：甲+（Python MCP 主干 + 统一工程数据模型 + `build123d` 机械 CAD + 本地网页 `three.js`/`ELK.js` + 纯 Python `.kicad_pcb` 导出）  
> **3D 预览深度**：A+（静态装配与爆炸视图 + 关节树 + 4 预设姿态及过渡路径采样红标干涉检测 + 姿态间平滑插值动画 + URDF 导出）

---

## 1. 意图与背景

### 1.1 我们要造什么
一个面向**国内极客/创客与高校竞赛学生（电赛、智能车、RoboMaster 等）**的中文 AI 整机硬件设计平台。用户用自然语言描述想做的硬件（如“做一个能走路、看到人会转头、会叫的四足桌宠”），AI 追问关键需求参数，随后协同确定性工具链交付一台**机电一致、可继续打板和 3D 打印的整机设计工程**。

### 1.2 为什么这么做
- **赛道差异化**：国外 siliXon、Flux 和国内华秋芯灵、嘉立创生态主要聚焦“电路板”本身，尚未解决**小型运动机器人的机构、力矩、电源大电流、电路板形态与 3D 结构联动**。我们不做通用 text-to-PCB，而是切入“会动的小型机器人整机设计”，与嘉立创、华秋形成上游设计入口与下游制造渠道的互补关系。
- **技术瓶颈转移**：前沿大模型在电路设计基准上的单次通过率已快速提升，但仍存在约 1/4 错误率，且传统 EDA 接口频繁出现静默失败、漏连线和模型编造引脚问题。平台真正的核心价值不在于托管大模型，而在于**确定性的元件/参考电路知识库、写入即校验回读的工具层、以及机电共享的唯一工程数据源**。
- **零门槛分发与多客户端可用**：采用 **MCP 服务器（`uvx` 一键启动）** 为核心，通过 MCP 原生 `instructions` + `prompts` 以及配套 Claude Code 插件同源下发设计流程，复用用户已有客户端（Claude Code、Claude Desktop、Cursor、Trae 等）的模型订阅，不走 API Key 托管模式。

---

## 2. 目标、非目标与反目标

### 2.1 第一版原型目标（Goals）
第一版聚焦单一垂直品类：**舵机驱动的四足 8 自由度（8-DOF）桌宠**（`SG90`/`MG90S`/`MG92B` 同尺寸微型舵机，主控为 `ESP32-S3-WROOM-1` 模组），必须端到端交付以下四项产物并实现联动更新：
1. **原理图级电路**：包含电阻、电容、电感、保护器件与 `PCA9685` 舵机驱动芯片等完整外围件的 BOM、逐芯片逐引脚的连接表与网表、本地网页端由 `ELK.js` 渲染并支持一键导出 `.svg` 的模块化混合原理图（芯片矩形引脚盒 + 二端无源件/二极管标准符号 + 电源/地符号），并通过确定性电气规则（ERC）与电源树校核。
2. **电路板物理形态**：板框轮廓与尺寸（严格受上游推导的机身内腔上限约束）、安装孔位、影响外壳开孔和装配高度的关键件（USB-C、8 路舵机排针、OV2640 摄像头 FPC 座、电源开关、电池座、主控模组、储能电容）摆放位置、**公母插头 3D 禁布包络**、大电流通道与飞线朝向校核、电路板 3D 模型（STEP/GLB），以及可直接导入嘉立创 EDA 专业版或 KiCad 继续连线的 `.kicad_pcb` 文件。
3. **3D 机械结构与 A+ 预览**：参数化机身底壳/上盖（含按板框自动生成的接口开孔、PCB 定位柱、电池仓、按杜邦插头尺寸设计的过线槽）与四条腿部连杆；基于统一关节树的 **4 个预设姿态及姿态间过渡路径采样** 全自动三维布尔干涉检查（端点与中间帧碰撞均标红）；本地网页支持爆炸视图、姿态切换与平滑插值过渡动画；导出标准 **URDF XML** 文件及各连杆 STL 网格。
4. **工程改动联动机制**：所有环节读写同一份工程数据文件；上游改动（如换大扭矩舵机 `MG92B`、改腿长、增减摄像头、调整 USB 位置）自动将下游状态标为过期（`stale`），引导 AI 按依赖顺序刷新，保证电路、板框与外壳严丝合缝。

### 2.2 明确的非目标（Non-Goals，留到第二版及以后）
- **不做可直接生产的 PCB 走线与制板文件**：不接入自动布线器（如 Freerouting 或 `@tscircuit/capacity-autorouter`），不输出 Gerber、钻孔或贴片坐标文件。
- **不做固件**：不生成、不编译 ESP32/PlatformIO 嵌入式代码。
- **不做高阶运动学与仿真**：不做逆运动学（IK）、不做步态轨迹生成、不做连续行走动画、不接入 MuJoCo/PyBullet 物理引擎仿真。
- **不做 `.kicad_sch` 原理图文件导出与无头服务端 SVG 渲染**：第一版原理图磁盘产物为权威网表 JSON、引脚连接表与 `schematic_graph.json`，交互式 SVG 在本地浏览器端由 `ELK.js` 实时渲染并提供一键“导出 SVG”下载；EDA 衔接走 `.kicad_pcb`（带摆放和飞线网表）。
- **不做多格式外部 3D 模型导入装配**：导入用户自带的 STL/OBJ/STEP 外壳并在其内部装配电路板、舵机和摄像头，留到第二版。
- **不做多平台实时购买链接与下单集成**：实时电商 API 爬取、比价与一键下单留到第二版，第一版采购信息以精选库内人工整理的料号与采购参考为主。
- **不扩展多品类**：第一版仅支持 4 足 8 舵机桌宠，不覆盖双足、轮式或机械臂。

### 2.3 反目标（Anti-Goals：即便代码跑通也视为原型失败）
- 允许大模型凭记忆编造芯片引脚编号、立创料号或阻容参数。
- 暴露细粒度 GUI 点击式工具，导致模型反复调用上百次、超时重试后重复堆叠器件或状态漂移。
- 仅做零位静态或仅做端点检查，导致打印实物后出现“杜邦插头顶住上盖”“杜邦头穿不过过线孔”“腿在摆动半路穿模撞壳却未标红”等翻车。
- 在产品依赖中混入 AGPL-3.0 代码或未经授权再分发的第三方商业封装/3D 模型。
- 将未经电子工程师复核的参考子电路包装为“可直接投板生产”，未在输出报告中显式揭示复核状态。

---

## 3. 约束与合规边界

### 3.1 运行、性能与协议约束
- **客户端与多端工作流**：通过标准 MCP `stdio` 协议运行，兼容 Claude Code、Claude Desktop、Cursor、Trae 等客户端；平台侧不持有任何 LLM API Key。完整工作流必须同时通过 MCP 原生 `instructions` + `prompts` 与 Claude Code 插件同源下发，确保非 Claude 客户端同样获得完整引导。
- **`stdio` 协议隔离红线**：MCP 服务端运行在 `stdio` 上（尤其在 Windows 平台），**所有程序日志、内置 HTTP/WS 服务日志、OpenCascade/build123d 警告必须严格定向至 `stderr` 或本地日志文件，严禁向 `stdout` 写入任何非 JSON-RPC 内容**，否则会直接破坏 MCP 通信协议。
- **运行环境与首次下载预期**：以 Windows 11 为首要开发与验证平台，兼容 macOS/Linux；依赖 Python 3.11+，通过 `uv` / `uvx` 分发。**用户机无需安装 KiCad，无需安装 Java，无需配置额外外部 CAD 软件**。需在 README 与启动日志（`stderr`）中明确提示：`build123d` 依赖的 `OCP`（OpenCascade）二进制包约数百 MB，首次 `uvx` 拉起需要一次性下载耗时。
- **单次工具耗时预算**：主流 MCP 客户端单次调用默认超时约 60 秒；最重的 `mech_assembly_build`（含过渡路径采样干涉检测）必须将目标耗时控制在 **30 秒以内**（通过包围盒/粗网格初筛 + 仅对可疑零件对跑 OCC 精确布尔实现），超时前返回已完成的阶段结果与诊断信息。
- **离线可用前端资源**：本地网页预览所需的 `three.js` 与 `elkjs` 运行时静态资源随 Python 包本地打包分发，不依赖境外 CDN，避免国内网络环境下预览白屏。

### 3.2 开源协议与素材版权红线
- **严禁打包 `easyeda2kicad`**：经核实 `easyeda2kicad` 为 **AGPL-3.0** 协议，严禁作为依赖写入 `pyproject.toml` 或打包进任何分发产物。
- **精选裁剪打包 KiCad 官方库（不打包全库）**：立创商城抓取资产的再分发版权未获嘉立创确认，第一版不随产品分发立创抓包资产。第一版精选元件库（约 30–40 种器件）统一采用：
  1. **仅提取所用 30–40 个器件的 KiCad 官方封装与 3D 模型**（绝不打包数 GB 的全量 `kicad-packages3D` 仓库），随包附上完整的 CC-BY-SA 4.0（含 KiCad 设计豁免）许可与归属说明文件；
  2. **团队自建的 `build123d` 参数化几何模型**（用于舵机、2S 锂电池、OV2640 模组、小喇叭、接插件及其 3D 插头禁布包络）。

### 3.3 硬件数据真实性与子电路复核红线
- **数据手册核实门禁与页码溯源**：入库的所有核心器件电气参数——包括候选降压芯片（如 `TPS565201`、`SY8303`、`JW5068`、`MP2315`、`SY8120` 等）的耐压、最大占空比、持续电流、逐周期限流点，`ESP32-S3-WROOM-1-N16R8` 的可用 GPIO、LEDC 通道数、天线净空尺寸（须对照乐鑫硬件设计指南核实）、启动脚与 Flash/Octal-PSRAM 占用引脚，`PCA9685` 引脚与电气特性，以及 `SG90`/`MG90S`/`MG92B` 舵机的堵转电流与机械尺寸——在写入正式元件库 JSON 前**必须逐项核对官方数据手册**。每条器件与子电路块记录强制携带 `datasheet_url`、`datasheet_page` 与 `datasheet_verified: bool` 字段。
- **子电路块誊抄自检与复核状态**：所有子电路块必须以**芯片原厂公开参考设计**为底本（例如乐鑫官方 `ESP32-S3-DevKitC-1` 原理图、NXP `PCA9685` / 电源 / 功放芯片数据手册典型应用电路）。除必须通过自动化自检（检查每颗 IC 定义的引脚数与对应封装焊盘数完全一致、块内无悬空必连引脚）外，代码模型强制标注 `verification_status`（`vendor_ref_pending_ee_review` 或 `ee_verified`）。在外部电子工程师完成逐块复核签字前，所有交付物与网页工作台顶部必须常驻显式警示。

---

## 4. 备选方案与选定路线

### 4.1 整体技术栈（对应交接文档 6.1）

| 路线 | 核心做法 | 主要权衡 | 结论 |
|---|---|---|---|
| 甲（纯 Python 手搓） | Python + `build123d` + 手写原理图排布 + Freerouting | 机械强、安装轻；但纯 Python 手写原理图自动排布和元件 3D 成本高，Freerouting 依赖 Java | 升级采纳 |
| 乙（全栈 tscircuit） | TypeScript/React 写电路 + 另搭 JS CAD | 自带 SVG 和免 Java 布线器；但与 Python 机械/运动学/仿真生态割裂，数据主权弱 | 淘汰 |
| 丙（本地 KiCad 驱动） | 调用本地 KiCad 读写工程并导 STEP | EDA 原生能力强；但要求每个用户安装约 1.5GB KiCad，分发极重 | 淘汰 |
| **甲+（已选定）** | **Python MCP + Pydantic 唯一数据 + `build123d` + 精选裁剪 KiCad 官方库/参数化模型 + 本地网页 `three.js`/`ELK.js` + 纯 Python 直出 `.kicad_pcb`** | **兼顾 `uvx` 轻量安装、Python 机械核心优势与成熟前端渲染能力，零 KiCad/Java 依赖，版权清晰** | **采用** |

### 4.2 电路板形态与布线检查策略（对应交接文档 6.2）

| 路线 | 核心做法 | 主要权衡 | 结论 |
|---|---|---|---|
| 第一版强接自动布线 | 接入 Freerouting（需 Java）或 `@tscircuit/capacity-autorouter` | 能给出完整走线验证；但对初始摆件和规则格式极度敏感，易卡死报错，拖慢原型主闭环 | 留到第二版（v2 优先用免 Java 的 `@tscircuit/capacity-autorouter`） |
| 仅按面积倍率粗估 | 元件总面积 × 2–3 倍推算板框 | 实现极简单；但忽略大电流铜皮通道、24P FPC 扇出拥堵与插头 3D 拔插空间，容易误导外壳设计 | 淘汰 |
| **分区约束 + 几何通道校核（已选定）** | **在机身内腔上限内进行靠边语义分区摆放 + 公母插头 3D 禁布包络 + 4mm 大电流走廊检验 + 密集接口飞线交叉优选** | **纯几何确定性计算、毫秒级响应，聚焦直接决定机械外壳开孔、高度和内部净空的物理约束，并可导出 `.kicad_pcb` 无缝交由专业 EDA 完成后续走线** | **采用** |

### 4.3 3D 机械预览深度（对应 A / A+ / B 选型）

| 路线 | 核心做法 | 主要权衡 | 结论 |
|---|---|---|---|
| A（纯静态多姿态） | 静态装配 + 爆炸视图 + 4 姿态静态切换与干涉检查 | 工程量最小，但缺乏动态直观展示，未沉淀 URDF 资产 | 升级采纳 |
| B（完整步态仿真） | 含逆运动学（IK）、步态生成与连续走路动画 | 视觉冲击最强；但 IK 和步态是独立复杂子项目，会严重拖慢原型主闭环 | 留到第二版 |
| **A+（已选定）** | **整机装配与爆炸视图 + 统一关节树 + 4 预设姿态及过渡路径采样红标干涉检查 + 姿态间关节角度平滑插值动画 + 标准 URDF XML 导出** | **直接复用关节树完成端点与过渡路径扫描干涉（杜绝半路穿模漏检），同时获得直观动作预览并为 v2 物理仿真沉淀 URDF** | **采用** |

### 4.4 舵机驱动与原理图渲染细节（构建者审查后拍板）

| 议题 | 选定方案 | 理由与收益 |
|---|---|---|
| **舵机 PWM 驱动架构** | **1A：引入 `PCA9685`（I2C 16 路 PWM 驱动）+ 硬件 `OE` 上电防抽搐** | `ESP32-S3-WROOM-1-N16R8` 扣除 Octal-PSRAM、原生 USB、调试串口与 4 个启动配置脚后可用 GPIO 有限，且 LEDC 通道数紧张（摄像头时钟常占 1 路），直连 8 舵机无法与全套外设共存（具体引脚与通道数建块时核对乐鑫手册）。`PCA9685` 仅占 I2C 总线（可与 IMU 共用）加 1 根 `OE` 使能脚（10k 上拉至 `+3V3` 上电默认禁止输出，MCU 初始化后再使能，杜绝开机抽搐撞限位），支持启动脚全硬拦截并兼容第二版 12 自由度 |
| **网页原理图 SVG 精细度** | **2A+：功能分框 + 芯片/三脚以上件矩形引脚盒 + 二端器件标准电气符号** | 芯片按矩形带引脚名绘制，仅需为电阻、电容、电感、二极管、LED 五类二端元件补齐横/竖两向标准 SVG 路径及电源/地符号（MOSFET/三极管等三脚以上分立件第一版先画矩形），约多花 0.5–1 天前端工期即可达到工程师认可的观感 |

---

## 5. 系统架构与唯一工程数据模型

### 5.1 总体分层架构

系统由四个松耦合的组件组成，全部打包在同一个 Python 包内（暂定工作包名 `yuanmeng_mcp`，可由实施者按最终品牌名调整）：

1. **多客户端工作流引导层（单一源文件同步分发）**：
   - 维护一份单一权威流程源文件（如 `workflow_guide.md`），同时注入：① MCP 服务器 `instructions`（简版规则）；② MCP `prompts` 模板 `design_robot`（完整追问清单、调用顺序、3 轮自修闭环）；③ 配套 Claude Code 插件的 `SKILL.md` 与 `/design-robot` 命令。由此保证 Claude Code、Claude Desktop、Cursor、Trae 拿到完全一致的设计流程。
2. **MCP 工具服务层（Python, `mcp` SDK over `stdio`）**：
   - 暴露 7 个阶段级、声明式、幂等的工具函数；所有状态持久化在项目目录内，单次写入同步完成确定性校验与结构化回读；全部日志严格走 `stderr` 或文件。
3. **确定性工程内核（Python）**：
   - **精选库管理器（Catalog）**：只读加载经过数据手册核实与引脚-焊盘一致性自检的元件库、执行器库、参考子电路块库与 MCU 引脚禁忌表。
   - **运动学、机身包络与功率求解器**：管理四足关节树，**在此阶段先行推导出机身外轮廓与内部 PCB 可用内腔上限（打破机身与板框循环依赖）**，执行力矩（按全姿态及过渡路径最大水平力臂）、静稳定与 5 条硬编码电源树校核。
   - **电路拼装与 ERC 引擎**：将声明式模块配置（带黄金默认 GPIO 分配兜底）展开为完整阻容级网表与 BOM，执行电气规则与引脚冲突检查，输出模块化电路图 JSON 与权威引脚表。
   - **PCB 形态求解与导出引擎**：严格在上游内腔上限内进行语义分区摆放、3D 插头包络计算、大电流走廊与飞线交叉检查、`build123d` 整板 3D 建模、纯 Python `.kicad_pcb` 写出。
   - **参数化机械、姿态扫描干涉与 URDF 引擎**：基于 `build123d`（OpenCascade 内核）按实际板框生成机身/上下盖/四条腿，执行 4 端点姿态 + 过渡路径采样的两级加速干涉检测（包围盒粗筛 → OCC 精确布尔），计算精确三维重心，导出 STL/GLB 与 `robot.urdf`。
4. **本地交互预览服务（内置轻量化 HTTP + WebSocket，仅绑定 `127.0.0.1`）**：
   - 由 MCP 进程按需拉起，托管本地打包的静态前端资源（`three.js` + `elkjs`），通过 WebSocket 热推送更新。

### 5.2 唯一工程数据模型（Single Source of Truth）

每个设计项目对应用户工作区下的一个独立目录（默认 `<workspace>/projects/<project_id>/`）：

```text
<project_id>/
├── project.json                  # 唯一工程数据真相（Pydantic 序列化）
└── artifacts/                    # 所有派生交付物，由对应阶段工具幂等覆写
    ├── circuit/
    │   ├── bom.csv               # 含阻容的完整 BOM（附采购参考与复核警示）
    │   ├── netlist.json          # 完整电气网表
    │   ├── pinmap.md             # 人类可读的权威逐脚连接表
    │   └── schematic_graph.json  # 供前端 ELK.js 渲染与导出 SVG 的分块电路图数据
    ├── pcb/
    │   ├── board.kicad_pcb       # 可直接导入嘉立创 EDA / KiCad 的半成品 PCB（无原理图反标）
    │   ├── pcb_assembly.step     # 整板 3D CAD 模型
    │   └── pcb_assembly.glb      # 供前端加载的整板 3D 网格
    └── mech/
        ├── robot.urdf            # 标准 URDF 描述文件
        ├── assembly_manifest.json# 关节树、爆炸向量、4 姿态与过渡路径红标干涉清单
        ├── interference_report.json
        ├── meshes/               # 各独立零件（底壳、上盖、大腿、小腿、舵机、电池）STL & GLB
        └── step/                 # 机身与腿部可编辑 STEP 文件
```

### 5.3 无环依赖图与联动过期机制（Acyclic Staleness DAG）

`project.json` 按严格的单向无环依赖组织六个阶段节点，彻底消除机身与板框之间的循环依赖：

```text
spec
  └─▶ kinematics_power（确定关节树 + 机身外包络 + 内腔可用区域 pcb_cavity_max_mm + 功率账本）
        ├─▶ circuit（块级电路 + BOM + 网表 + ERC）
        │     └─▶ pcb_form（在 pcb_cavity_max_mm 上限内求真实板框 + 布局 + 插头 3D 包络 + .kicad_pcb）
        │           └─▶ mech_assembly（按真实板框与接口坐标造壳 + 腿部 + 姿态与过渡路径干涉 + URDF）
        │                 └─▶ preview_export（本地网页热刷新 + 交付汇总）
        └─────────────────┘（mech_assembly 同时读取 kinematics_power 的关节树与电池包络）
```

每个阶段节点保存 `revision`（单调递增版本）、`input_digest`（所依赖上游字段的 SHA-256 摘要）、`status`（`empty` | `valid` | `failed` | `stale`）及结构化报错/警告列表。上游更新后，所有 `input_digest` 失配的下游节点自动标为 `stale`，工具返回值明确告知 AI 需要按序刷新的下游阶段。

---

## 6. 核心子系统详细设计

### 6.1 精选库与参考子电路块（Catalog & Verified Blocks）

第一版精选库以版本化的只读 JSON 文件随包分发，并配自动化单元测试校验“器件定义引脚数 == 封装焊盘数”且“块内无悬空必连脚”：

1. **执行器规格（`ActuatorSpec`）与电池规格**：
   - 字段：`id`、`model_name`、`voltage_range_v`、`torque_kg_cm_by_v`、`idle_ma`、`run_ma`、`stall_ma_by_v`、`mass_g`、`body_dims_mm`、`mounting_ear_spec`、`horn_axis_offset_mm`、`connector_type`、`cable_length_mm`、`procurement_ref`、`datasheet_url`、`datasheet_page`、`datasheet_verified`。
   - 第一版舵机库严格限定同尺寸微型 9g–14g 包络（安装尺寸约 `23×12 mm`，参数入库前逐项核对官方数据手册）：`SG90`（低成本塑料齿）、`MG90S`（默认金属齿）、`MG92B`（同尺寸高扭矩金属齿升级档）。
   - 第一版电池库严格限定 **2S 锂电（6.6V–8.4V）**，支持在容量/续航、放电倍率（C-rate）、电芯外形尺寸与接头（`XT30` / `PH2.0`）维度选型。
2. **电子器件规格（`ComponentSpec`）**：
   - 字段：`id`、`category`、`symbol_kind`、`value`、`package`、`kicad_footprint_ref`、`courtyard_mm`、`model_3d_source`、`mating_keepout_mm`（可选：插头 3D 包络盒 `[dx, dy, dz]`、偏移与拔插方向）、`pins`（`pin_num`、`pin_name`、`electrical_type`、`power_domain`）、`procurement_ref`、`datasheet_url`、`datasheet_page`、`datasheet_verified`。
   - **MCU 引脚约束表与黄金默认分配（`ESP32-S3-WROOM-1-N16R8`）**：声明各 GPIO 能力与禁忌等级（`forbidden_flash_psram`、`strapping_forbidden`、`usb_native_reserved`、`uart0_debug_reserved`），并预置一套经核实无冲突的**全外设黄金默认引脚映射表**（确保电池采样独占 `ADC1` 且不与摄像头、I2S、I2C、PCA9685 `OE` 冲突）。
3. **参考子电路块（`SubcircuitBlockSpec`）**：
   - 每块携带 `block_id`、`name`、`source_reference`、`datasheet_page`、`verification_status`（默认 `"vendor_ref_pending_ee_review"`）、`internal_components`、`internal_nets`、`external_ports`、`parameters`。
   - **第一版 5 个必备核心块（M1 落地）+ 3 个可选外设块（按里程碑增补）**：
     - *必备 1* `power_input_2s_usb_iso`：2S 电池座（XT30/PH2.0）、总电源拨动开关、防反接保护、PPTC 自恢复保险丝、电池分压采样（强制 `ADC1`）、USB 5V 与电池防倒灌隔离电路。
     - *必备 2* `buck_servo_dual_5v`：**左右分轨双路同步降压模块**（左轨 `+5V_SERVO_L` 供左 4 舵机，右轨 `+5V_SERVO_R` 供右 4 舵机，输出 `5.0V–5.2V`）。**关键选型红线（A3）**：降压芯片持续电流与逐周期限流点必须按第一版舵机包络中**堵转电流最大的型号（`MG92B`，以核实后的手册实值为准）4 颗同时堵转**来冗余选型，并配低矮贴片固态电容 + MLCC；确保用户从 `MG90S` 升级到 `MG92B` 时无需更换电源芯片与重画电源区。
     - *必备 3* `buck_logic_3v3`：从 `VBAT` 独立同步降压至 `+3V3`（`≥ 1.5A–2A`），专供 MCU、摄像头数字电路与传感器；彻底禁止 `8.4V -> 3.3V` 线性 LDO。
     - *必备 4* `mcu_esp32s3_wroom_core`：`ESP32-S3-WROOM-1-N16R8` 最小系统（参照乐鑫官方参考原理图），含 EN 复位 RC 与按键、BOOT 按键、全套去耦电容、Type-C 16P（双 5.1k CC 下拉）与下载/调试通路。
     - *必备 5* `servo_pca9685_8ch_split`：**`PCA9685` I2C 16 路 PWM 驱动 + 左 4 / 右 4 分轨排针块**。含 `PCA9685`（`3.3V` 逻辑供电、I2C 地址配置、去耦、输出串联保护电阻）、**开机防抽搐 `OE`（低有效）10k 硬件上拉至 `+3V3` 并引出 `OE_CTRL` 给 MCU**，以及左/右各 4 路 `2.54mm 1x3P` 排针（支持直针或 90° 弯针切换）。
     - *可选 6* `camera_ov2640_fpc24`：OV2640 24P 0.5mm FPC 接口与局部供电/去耦器件。
     - *可选 7* `audio_max98357a_i2s`：MAX98357A I2S 功放 + 2P 喇叭座，自动绑定干净逻辑电源轨。
     - *可选 8* `sensor_imu_i2c`：6 轴 IMU（可与 `PCA9685` 共享 I2C 总线）+ 4.7k 上拉 + 预留 4P I2C 排针。

### 6.2 机构运动学、机身包络上限与功率树校核（Kinematics & Power Validator）

#### 1. 统一四足关节树与机身内腔上限推导（A1）
采用右手坐标系（与 ROS/URDF 一致：`+X` 前、`+Y` 左、`+Z` 上）：
- 根连杆：`base_link`；4 条对称腿链（`fl`/`fr`/`rl`/`rr`），每条腿 2 个绕 `Y` 轴旋转关节：`{leg}_hip_joint` → `{leg}_thigh_link`（长 `L_thigh`）→ `{leg}_knee_joint` → `{leg}_shin_link`（长 `L_shin`）。
- **4 个预设姿态**：`stand`、`max_forward`、`max_backward`、`crouch`（各 8 个关节角字典，受关节硬限位 `[min_deg, max_deg]` 约束）。
- **先行推导机身外包络与板框内腔上限**：根据前后髋距、左右髋宽、4 个髋部舵机安装口袋尺寸、所选 2S 电池外形、壁厚（默认 `>= 2.0 mm`）及安全间隙，在本阶段直接算出 `body_envelope_mm`（机身外长/外宽/建议最低高）与 `pcb_cavity_max_mm`（可供 PCB 占用的最大长宽净空区），写入 `kinematics_power` 供下游 `pcb_form_solve` 作为硬边界使用。

#### 2. 确定性力矩与静稳定校核（含 B2 严格公式）
- **最大水平力臂定义（`L_eff`）**：通过正向运动学扫描全部 4 个预设姿态及过渡路径采样帧，取足端接触点到对应关节转轴的**最大水平距离（`XY` 投影臂长）**作为 `L_eff`。
- **力矩裕量校核**：`T_req = (M_total * g / N_support) * L_eff * safety_factor`（默认对角双足支撑 `N_support = 2`，`safety_factor = 1.5`），要求所选执行器在供电电压下输出力矩 `T_actuator >= T_req`。
- **静态重心支撑校核**：在 `stand` 姿态下验证整机初步重心投影落入四足支撑多边形内部且保留安全裕度。

#### 3. 确定性 `PowerTreeValidator`（5 条硬编码规则，含 B2 功率折算修正）
1. **持续电流与逐周期限流点校核**：对每条舵机供电轨校验 `I_buck_cont >= 1.25 * I_run_sum`，且降压芯片逐周期限流下限 `I_buck_ocp_min > N_rail_servo * I_stall(V_rail)`。
2. **电池低电压压差校核**：校验 `V_bat_min * Duty_max >= V_rail + 0.3V`（2S 默认 `V_bat_min = 6.6V`）。
3. **LDO 热耗散红线**：电路中任意线性稳压器强制校验 `(V_in_max - V_out) * I_load <= 0.5W`，超标拦截。
4. **脏电源网络隔离规则**：严禁 MCU、摄像头、IMU 或音频功放的任何电源引脚挂接到 `+5V_SERVO*` 网络。
5. **电池放电能力校核（按功率与转换效率折算至电池端）**：
   - `P_servo_peak = sum(V_servo_rail * N_rail_servo * I_stall(V_servo_rail))`
   - `P_logic_peak = V_logic * I_logic_peak`
   - `I_bat_peak_total = (P_servo_peak / eta_servo + P_logic_peak / eta_logic) / V_bat_min`（`eta_servo`、`eta_logic` 取降压芯片实测/手册最低效率保守值，例如 `0.85`）
   - 强制校验 `Battery_Ah * C_rate >= 1.3 * I_bat_peak_total`。

### 6.3 声明式电路拼装与确定性 ERC（Circuit Composer）

- **声明式输入、黄金引脚兜底与电源域自动安全绑定**：AI 仅提交选用的 `block_ids`、块参数覆盖（如排针直插/90°弯针）及**可选的** `signal_overrides`（当未传具体 GPIO 映射时，自动套用精选库内验证通过的“全外设黄金默认引脚分配”，避免大模型在 `ADC1` 与摄像头脚之间来回试错）。MCP 接口默认自动完成安全电源域绑定，每次调用全量幂等覆写 `circuit` 节点。
- **全量展开**：确定性分配全局位号，输出完整阻容 `BOM`、`Netlist`、`PinConnectionTable` 与带 `symbol_kind` 标签的 `schematic_graph.json`。
- **确定性 ERC 引擎**（独立于精选库运行，支持单元测试直接注入坏电路校验）：
  1. 电源/地短路与跨电源域短接检查；
  2. 必连引脚悬空、输出-输出冲突，以及 `PCA9685` 的 `OE` 上拉电阻与 MCU 绑定检查；
  3. **ESP32-S3 引脚守卫（全严格硬拦截）**：对 Flash/Octal-PSRAM 占用脚与全部 4 个启动配置脚统一硬拦截（Error），校验电池采样落在 `ADC1`；
  4. I2C 上拉检查与同总线设备地址防冲突检查（`PCA9685` 与 `IMU` 共总线）；
  5. 调用 `PowerTreeValidator` 完成 5 项功率与脏电源隔离核查。

### 6.4 电路板物理形态求解与 `.kicad_pcb` 导出（PCB Form Solver）

- **在机身内腔上限内的语义布局**：读取上游 `kinematics_power.pcb_cavity_max_mm` 作为板框硬上限。AI 仅提交目标板尺寸（不可超出内腔上限）、安装孔规格（默认四角 `M2.5`）及边缘语义方位（若将两个大件冲突指派到同一条短边，如把 USB-C 强行放到已有 4 路舵机排针的左侧，求解器直接报错拦截）。
- **确定性摆放与几何校核**：
  1. 锁定安装孔与边缘接口件；左/右各 4 路舵机排针与对应左右降压模块就近对称摆放，`PCA9685` 居中就近驱动；`ESP32-S3-WROOM` 天线置于无铜净空边（具体净空尺寸以核实后的乐鑫硬件设计指南为准）；
  2. 2D Courtyard 零重叠检查；
  3. 生成所有接插件的 3D `KeepoutBox`（含 USB-C 线头、XT30 拔插行程、直针约 `15mm` 或弯针侧向 `12mm` 杜邦插头包络）；
  4. 左右降压输出至各自 4 路舵机排针间 `>= 4.0 mm` 无障碍大电流走廊检查；
  5. 密集接口（`OV2640 FPC-24P` ↔ `ESP32-S3`）`0°/90°/180°/270°` 飞线交叉优选（受削减优先级约束时可退化为预设固定朝向）；
  6. 面积密度预警提示。
- **3D 模型与 `.kicad_pcb` 导出（含已知局限声明）**：
  - 用 `build123d` 输出 `pcb_assembly.step` 与 `pcb_assembly.glb`；
  - 用纯 Python 写出合法 KiCad S-expression `board.kicad_pcb`（含板框 `Edge.Cuts`、安装孔、网络表、坐标摆放封装及采购料号属性）。**必须在交付报告与 README 中显式说明已知局限**：第一版仅导出 `.kicad_pcb` 而不导出 `.kicad_sch`，导入嘉立创 EDA 专业版或 KiCad 后可在 PCB 视图直接走线打板，但不支持反向更新原理图（无原理图反标）。

### 6.5 参数化 3D 机械结构、姿态扫描干涉检查与 URDF 导出（Mechanical Builder）

- **参数化建模（`build123d` / OpenCascade）**：
  - **机身底壳（`body_bottom`）**：按真实 `pcb_form` 板框与孔位生成定位柱、按电池尺寸生成电池仓、按关节树髋位生成 4 处舵机安装槽；在四处髋部旁开出净尺寸 `>= 9.5mm × 4.5mm` 的**过线槽**（确保 `2.54mm 3P` 杜邦塑料壳顺利穿过）。
  - **机身上盖（`body_top`）**：支持可选硬限高参数 `target_body_height_mm`（默认 `None` 自动清除内部最高件与插头 3D 包络并留 `>= 1.5mm` 余量；传入数值时作为硬高度约束，顶住插头包络时标红并提示增高外壳或改 90° 弯针重跑下游）；按 `pcb_form` 边缘坐标自动执行布尔开孔。
  - **四条腿部连杆**：参数化生成大腿与小腿连杆，应用 FDM 3D 打印规则（壁厚 `>= 2.0 mm`、装配间隙 `0.25–0.35 mm`）。
- **端点 + 过渡路径两级加速扫描干涉检测（A2 & B4）**：
  - 不仅检查 `stand`、`max_forward`、`max_backward`、`crouch` 4 个静止端点，同时对各姿态间的**插值过渡路径**按固定步长采样（例如单关节最大步长 `5°–10°` 抽帧，典型路径采样约 8–12 帧）；
  - **两级加速（确保单次工具调用 ≤ 30 秒）**：
    1. **粗筛（Broad-Phase）**：对全部端点与过渡帧使用旋转后零件的轴对齐包围盒（AABB / OBB）快速过滤明显不相交的零件对；
    2. **精算（Narrow-Phase）**：仅对粗筛命中的可疑零件对运行 `build123d`（OCC）精确三维布尔求交（体积阈值 `> 0.5 mm³` 判为有效碰撞，过滤贴面噪声）。
  - `interference_report.json` 同时包含 `poses`（4 端点碰撞清单）与 `transitions`（按 `from_pose`、`to_pose`、`frame_index`、`t` 记录中间帧碰撞对及碰撞体积/中心）。
- **整机三维重心与 URDF 导出**：按 PLA 密度 `1.24 g/cm³` 结合元件实重计算整机精确三维重心，并遍历同一棵关节树输出标准 `robot.urdf` 及各连杆 STL 网格。

### 6.6 本地交互预览工作台（A+ Web Workbench）

本地网页由 Python 内置轻量化 HTTP/WS 服务托管（静态资源本地打包，断网可用），包含：
1. **顶部全局警示与状态条**：常驻显示各阶段状态及电路复核警示（`vendor_ref_pending_ee_review`）。
2. **3D 整机装配视图（`three.js`）**：
   - 按关节树层级装配 GLB 网格，支持 **0%–100% 爆炸视图滑块**；
   - 支持 **4 预设姿态切换**与**姿态间平滑插值过渡动画**；
   - **实时红标碰撞反馈**：不仅在 4 个端点姿态标红碰撞件，在播放过渡插值动画时也实时同步查询 `interference_report.json` 的 `transitions` 帧数据，一旦扫过碰撞区间立刻将穿模零件动态高亮为半透明警示红；
   - 提供“显示插头 3D 禁布包络”“显示重心投影”辅助层开关。
3. **模块化原理图视图（`ELK.js`，2A+ 混合符号渲染）**：
   - 按子电路分框绘制，芯片/模组/连接器/三脚以上分立件画矩形引脚盒，**电阻、电容、电感、二极管、LED 使用横/竖两向标准电气 SVG 符号**，配标准电源与接地符号；
   - 支持点击网络标号全局高亮同名引脚，提供一键**“导出 SVG”**下载按钮。
   - **开发期自动化 CI 验证（不随产品分发）**：利用开发机已安装的 Node 24，在测试套件中增加 dev-only 的 `elkjs` 布局校验测试，自动验证 `schematic_graph.json` 布局后零节点重叠、零丢失网络，避免仅靠人工肉眼验收。
4. **工程核查与采购清单面板**：展示权威引脚表、完整 BOM、力矩与 5 项电源校核明细、`.kicad_pcb` 无原理图反标提示及导出目录路径。

---

## 7. MCP 工具契约与多端工作流分发

### 7.1 7 个阶段级 MCP 工具契约

所有写操作工具均为**声明式、全量幂等、写检回读一体**，完整跑通一台桌宠正常需 **8–12 次工具调用**：

| # | 工具名 | 关键输入（AI 决策层） | 内部确定性执行与单次返回（回读 + 校验） |
|---|---|---|---|
| 1 | `catalog_query` | `category`（`template`/`actuator`/`component`/`block`）、过滤关键词 | 返回认证条目详情（尺寸、扭矩、电流、引脚禁忌表、子电路块端口、`datasheet_verified`、`verification_status`） |
| 2 | `kinematics_and_power_solve` | `project_id`、需求规格、构型参数（腿长、髋距、微型舵机 ID、2S 电池 ID、关节限位与 4 姿态角） | 建关节树 → 推导机身外包络与 **`pcb_cavity_max_mm` 内腔上限** → 算全路径最大力臂 `L_eff`、力矩裕量、静稳定与功率折算账本 → 写入 `spec` 与 `kinematics_power` → 返回 Pass/Fail 与内腔尺寸 |
| 3 | `circuit_compose` | `project_id`、选用的 `block_ids`、块参数覆盖、可选 `signal_overrides`（默认自动套用黄金引脚表） | 全量幂等覆盖 `circuit` → 自动绑定安全电源域 → 展开阻容 BOM 与网表 → 跑 ERC + ESP32 引脚守卫 + 5 项 `PowerTreeValidator` → 生成分块图 JSON 与引脚表 → 返回摘要与错误/合法引脚建议 |
| 4 | `pcb_form_solve` | `project_id`、目标板尺寸（不得超过 `pcb_cavity_max_mm`）、安装孔规格、边缘语义布局意图 | 全量幂等覆盖 `pcb_form` → 算坐标、检边冲突与 Courtyard 重叠、生 3D 插头包络、检 4mm 走廊、优选 FPC 朝向 → 导出整板 STEP/GLB 与 `.kicad_pcb` |
| 5 | `mech_assembly_build` | `project_id`、机身外观参数、可选硬限高 `target_body_height_mm` | 读 `kinematics_power` 与 `pcb_form` → 调 `build123d` 造底壳/上盖/四腿 → 跑 **4 端点 + 过渡路径两级加速干涉检查**（目标 ≤ 30s）与三维重心 → 导出 STL/GLB/STEP 与 `robot.urdf` |
| 6 | `preview_and_export` | `project_id`、`open_browser`、导出选项 | 启动/热刷新本地预览服务，返回预览 URL、所有交付物路径、复核警示与 `.kicad_pcb` 无原理图反标说明 |
| 7 | `project_status` | `project_id` | 返回各阶段 `status`（`empty`/`valid`/`failed`/`stale`）、版本号、未清零错误与待刷新下游清单 |

### 7.2 多客户端同源工作流分发（A4）
维护单一源文件 `workflow_guide.md`（包含结构化追问清单、先查库再决策、按依赖顺序调用工具、最多 3 轮确定性自修复、透明披露复核警示），构建或运行时同步注入三处入口：
1. **MCP Server `instructions`**：注入精简核心规范，确保 Cursor、Trae、Claude Desktop 连上工具即可理解正确用法；
2. **MCP Prompt `design_robot`**：暴露完整中文引导提示模板，供所有支持 MCP Prompts 的客户端一键启动整机设计流程；
3. **Claude Code 插件（`SKILL.md` + `/design-robot` 命令）**：同源生成，为 Claude Code 提供最顺滑的原生技能体验。

---

## 8. 交付里程碑与削减优先级（A5）

鉴于原型涵盖电路、板级、机械与前端全链路，按以下四阶段递增交付，每完成一阶段即可独立验收：

1. **M1 — 最薄端到端电路闭环（核心基础）**：
   - 项目脚手架、Pydantic 统一工程模型与过期依赖图、`stdio` 日志隔离；
   - 精选库（先完成 `SG90`/`MG90S`/`MG92B`、2S 电池与 5 个必备核心电路块的数据手册核实与引脚-焊盘自检测试）；
   - `catalog_query`、`kinematics_and_power_solve`（含 `pcb_cavity_max_mm` 推导、力矩与 5 项功率校核）、`circuit_compose`（含黄金默认引脚表与 ERC）、`project_status`，产出完整 BOM、网表与权威引脚表。
2. **M2 — 电路板物理形态与 EDA 导出**：
   - 精选裁剪 KiCad 官方封装/3D 资产与参数化插头包络建模；
   - `pcb_form_solve`（靠边分区、防边冲突、4mm 电源走廊、3D 插头包络、PCB STEP/GLB 与 `.kicad_pcb` 纯 Python 写出）。
3. **M3 — 3D 机械结构、过渡路径干涉与 URDF**：
   - `mech_assembly_build`（`build123d` 底壳/上盖/过线槽/四条腿、可选硬限高）；
   - 4 端点 + 过渡路径采样两级加速干涉检查（≤ 30s 预算）、精确三维重心、`robot.urdf` 导出。
4. **M4 — 本地交互工作台、可选外设块与多端插件**：
   - 补齐 `camera_ov2640_fpc24`、`audio_max98357a_i2s`、`sensor_imu_i2c` 三个可选子电路块；
   - 本地 `three.js`（爆炸视图 + 4 姿态 + 插值动画实时红标干涉）与 `ELK.js`（2A+ 混合符号 + 一键导出 SVG + dev-only Node 24 布局 CI 测试）网页工作台、WebSocket 热刷新；
   - 同源下发 MCP `instructions` / `prompts` 与 Claude Code 插件。

### 工期紧张时的强制削减优先级（由先到后砍）
若开发周期受限，必须优先保住“选型 → 运动学/功率 → 核心电路 → 板框/3D → 机身/腿/静态干涉 → 基础网页预览”主闭环，按以下顺序削减非阻塞功能：
1. **先砍 3 个可选外设子电路块**（`camera_ov2640_fpc24`、`audio_max98357a_i2s`、`sensor_imu_i2c`），先只跑纯 8 舵机核心桌宠；
2. **次砍过渡路径插值动画**（保留 4 端点静止姿态切换与红标干涉检测）；
3. **再砍 WebSocket 自动热刷新**（退化为网页手动刷新按钮）；
4. **最后砍密集接口飞线朝向优选**（改为预设固定朝向）。

### 并行关键路径（非软件最大风险）
8 个子电路块按原厂参考设计逐项誊抄与电子工程师复核是项目最大外部瓶颈，**从 M1 启动起即需并行对接具备实战经验的电子工程师**，先审 5 个必备核心块，再审 3 个可选块，不与软件研发串行死等。

---

## 9. 原型验收标准与验证策略

原型 v1 完成必须同时通过以下五类可自动复现的验证门禁：

1. **端到端桌宠闭环与联动验收（含 B6 修正）**：
   - 从模拟自然语言需求（“做一个 12×8 cm 左右、8 舵机 MG90S、2S 锂电、带 OV2640 摄像头、I2S 喇叭和 IMU 的四足桌宠”）出发，在 **≤ 12 次 MCP 工具调用** 内走通全部工程阶段；
   - 产出完整 BOM（含 `PCA9685` 及全部阻容）、引脚连接表、`schematic_graph.json`（浏览器渲染 2A+ 混合符号原理图并可导出 `.svg`）、板框 3D 与 `.kicad_pcb`、机身/腿部 STL/STEP、`robot.urdf`，并在本地浏览器流畅打开爆炸视图、4 姿态及过渡路径动画；
   - **正向联动验收**：① 将 USB-C 从尾部居中调整到尾部右角（或关闭摄像头模块）→ 下游正确标为 `stale`，重跑后板框与外壳开孔同步更新；② 将腿长增加 15mm 触发力矩不足后升级舵机为 `MG92B` → 由于电源已按 `MG92B` 选型，电源块保持稳定无需重换芯片，力矩校核与机械结构联动通过。
2. **确定性拦截（故意埋错）测试**：
   - **引脚拦截**：`circuit_compose` 中故意绑定 ESP32-S3 Flash/PSRAM 或启动配置禁用引脚 → 硬拦截报错；
   - **布局边冲突反例（B6）**：`pcb_form_solve` 中故意将 USB-C 强行指派到已有 4 路舵机排针的左侧边 → 明确报边冲突错误拦截；
   - **电源校验器单元测试注入**：构造含 `MAX98357A` 错接 `+5V_SERVO_L` 或 `8.4V` 直连 `AMS1117-3.3V` 的合成网表直接喂入 `ERC` 与 `PowerTreeValidator` → 精准拦截报错；
   - **几何与路径扫描干涉拦截**：① `mech_assembly_build` 传入偏小的 `target_body_height_mm` 顶住直插杜邦插头包络 → 标红报错，切换 90° 弯针重跑 3→4→5 后干涉清零；② 构造端点不撞但过渡中间帧扫过机身的关节轨迹 → `transitions` 准确检出碰撞帧并在动画播放到该帧时标红。
3. **子电路库与前端布局自动化自检（B10 & Dev-Only Node CI）**：
   - 自动化测试校验精选库所有器件 `len(pins) == footprint.pad_count` 且每个子电路块无悬空必连脚；
   - 开发期运行 dev-only Node 24 + `elkjs` 测试脚本校验生成的 `schematic_graph.json` 布局无重叠节点、无丢网。
4. **外部文件格式可解析性验证**：
   - `board.kicad_pcb` 通过 S-expression 语法与结构校验，并在嘉立创 EDA 专业版完成人工导入抽检（板框、孔位、摆放封装、飞线正常显示）；
   - `robot.urdf` 通过 XML 解析、运动树无环路校验及网格文件路径完整性检查。
5. **合规、协议与性能门禁**：
   - 依赖树零 AGPL、零 KiCad/Java 运行时依赖；MCP `stdio` 通信全程 `stdout` 无杂散日志污染；`mech_assembly_build` 单次运行 ≤ 30 秒；前端断网离线可完整加载。

---

## 10. 留给实施者的自主空间与已确认默认决策

### 10.1 已确认的工程默认决策（负责人审阅全部同意，第 8 项附 A3 前提）
1. **文档与包名**：设计文档存于 `E:\圆梦\docs\superpowers\specs\2026-12-06-ai-hardware-platform-prototype-design.md`，暂定工作 Python 包名 `yuanmeng_mcp`。
2. **元件封装与 3D 资产来源**：第一版仅裁剪打包所用 30–40 个器件的 **KiCad 官方库（附 CC-BY-SA 4.0 归属）+ 自建 `build123d` 参数化外包络**，不打包 AGPL-3.0 的 `easyeda2kicad` 也不分发版权未明的立创抓包模型。
3. **四足 8-DOF 默认关节拓扑**：默认采用哺乳动物式双俯仰关节（髋/膝均绕 `Y` 轴旋转），坐标系遵循 ROS/URDF 右手系（`+X` 前、`+Y` 左、`+Z` 上）。
4. **本地预览前端离线打包**：将 `three.js` 与 `elkjs` 静态打包进 Python 包内。
5. **参考子电路块状态标识**：采用 `verification_status: "vendor_ref_pending_ee_review"` 字段并在界面常驻警示，与电子工程师复核解耦并行。
6. **原理图 SVG 仅在浏览器端生成并支持导出**（辅以 dev-only Node 24 `elkjs` 布局 CI 测试，不随产品分发）。
7. **电源域安全自动绑定与单元测试级故障注入**。
8. **第一版精选库硬件包络收口**：微型舵机 `SG90` / `MG90S` / `MG92B` + 2S 锂电，**前提（A3）**：舵机双路降压芯片按包络内堵转电流最大的 `MG92B` 4 颗同时堵转选型。
9. **机身上盖高度默认自动适配、可选硬限高 `target_body_height_mm`**。

### 10.2 留给后续实施计划与开发者的自主空间
- Python 内部子模块目录划分与轻量化 Web 框架选型（如 Starlette / FastAPI / aiohttp）；
- `build123d` 机身外壳美学细节（倒角样式、卡扣/螺丝柱具体排布、散热孔图案）；
- 本地前端 UI 视觉配色与交互细节；
- 精选元件库中具体电源 IC 最终锁定的料号（须在实施期逐项核对官方数据手册并填实 `datasheet_verified: true` 与 `datasheet_page`）。
