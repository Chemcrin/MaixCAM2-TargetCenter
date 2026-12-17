# AGENTS.md · 25Efork 协作与工程契约

> **本仓库唯一的协作契约**，面向 AI 编码代理与开发者协作者。**动手改代码前先读完本文件。**
>
> 分工：**本文件管"协作与流程"**（边界 / 门禁 / git / DoD）；**[`maixcam2_rect_center/README.md`](maixcam2_rect_center/README.md)
> 管"算法与上板"**（应用目录内唯一文档）；**[`docs/README.md`](docs/README.md) 是全部文档的导航**。
> 冲突时按上述分工各管各的；改一处请顺手同步另一处。
>
> ⚠ **章节编号已冻结**：源码注释引用了本文件的 §2 / §3.2 / §5 / §6 等小节号，
> **只能改内容，不能改编号**。

---

## 0. 项目一句话

2025 全国大学生电子设计竞赛本科组 **E 题《简易自行瞄准装置》** 的视觉模块：
由靶纸四周 1.8cm 黑胶带的**内边（纸边）**矩形的两条对角线交点，
反算**靶心像素坐标 `(u, v)`**，串口交给云台主控。
运行平台 **MaixCAM2**（MaixPy v4，屏 640×480）。

> 靶心是红色记号笔点，165cm 处只有约 0.67px，物理不可见 → **只能由靶纸几何反算**。
> **只认黑胶带框**：纸面同心圆又细又淡、远距离几乎不可见，**不参与黑框识别**；
> Q6 按当帧黑框的纸面透视矩阵投影第三环。
工程形态：MaixPy 应用（`app.yaml` + `main.py` + `config.py` + `vision/`），
另生成单文件版 `dist/main_single.py` 供 MaixVision「运行当前文件」。

---

## 0′. 仓库现状（单应用）

```
25Efork/
├── AGENTS.md                   ★ 本文件（唯一契约，仓库根）
├── docs/README.md              文档导航（各文档管什么、各目录放什么）
├── .workbuddy/memory/          日志与长期记忆（★ 放仓库根，不放应用目录）
│   ├── YYYY-MM-DD.md           逐日流水（append-only）
│   └── MEMORY.md               跨会话结论（≤3 KB，超了注入会被截断）
├── maixcam2_rect_center/       ★ 唯一可烧录应用（id 与目录名一致）
│   ├── main.py / config.py / target_api.py / vision/*.py
│   ├── dist/main_single.py     单文件版（自动生成）
│   ├── tools/                  门禁 / PC 复现（不进应用包）
│   └── README.md               算法与上板说明（★ 应用目录内唯一文档）
├── reports/                    工具产物（★ 应用目录**之外**，不进库）：
│   video/ precision/ subpixel/ e2e/ —— tools/ 下的回放/验证脚本默认写这里
└── 存档/                       历史资料（只读）：项目自检(现行运维参考) / 分析文档 /
                                提示词 / 历史脚本 / 历史快照 / reference(upstream 2025E)
```

> ⚠ **为什么产物必须放在应用目录外**：MaixVision「运行项目」打包的是整个项目目录，
> **不按 `app.yaml` 的 exclude 裁剪**，合计超 30MB 直接拒绝运行。报告、标注视频、
> 逐帧 json 一律落 `reports/`；`check_app.py` 的 C11 会量目录总体积兜底。

- **只有一个应用**。历史实现一律进 `存档/` 或 git 历史（`git log` / `git show` 可取回）。
- **文档归位**：契约 → 本文件；导航 → `docs/README.md`；算法/上板 → 应用目录 `README.md`；
  新增现行文档 → `docs/`；历史资料 → `存档/` 对应子类（存量三篇运维文档在 `存档/项目自检/`）。
  **应用目录除 README 外不放任何 `*.md`**。
- **提交前缀**按改动性质：`code:`（应用源码）/ `docs:` / `tools:` / `repo:`。
  `deepseek:` / `gpt:` 是历史遗留，不再使用。
- **不要**在 `maixcam2_rect_center/` 内新建 `AGENTS.md` / 日志文件。

---

## 1. ★ 工作边界（最容易出事，先看这条）

仓库里只有一块"能烧录的代码"，其余都是资料——动代码只动应用目录，动文档先想清楚它属于哪一层。

1. 只改 `maixcam2_rect_center/` 内的代码；不要往仓库根放 `main.py` / `config.py` / `vision/`。
2. 文档归位，口径见 §0′。
3. `dist/main_single.py` 是生成物，**不要手改**——用 `tools/build_single.py` 重生成。
4. `main.py` 是唯一反复被并发覆写的文件（见 §5.1）：改完**立刻** `build_single.py` + 门禁 + 提交。
5. `存档/` 只读：不 import、不打包、不顺手修。
所有功能要求**封装为api**，由主函数调用，出问题只找相应的代码分区，不要影响其他部分的内容

---

## 2. ★ 电机顺序与轴映射（实机定案，别凭直觉改）

两台电机**并联在同一条 UART 上**（多机共线，省一路串口），靠帧头地址区分：

| 代码里的轴     | 串口    | 丝印          | 引脚        | 设备路径         | 驱动器 ID | pinmap                                  |
| --------- | ----- | ----------- | --------- | ------------ | ------ | --------------------------------------- |
| **yaw**   | UART0 | `U0T`/`U0R` | A28 / A29 | `/dev/ttyS0` | **2**  | ★ **必须显式 pinmap**（空表静默不通；ttyS0 也是系统日志口） |
| **pitch** | UART0 | `U0T`/`U0R` | A28 / A29 | `/dev/ttyS0` | **1**  | 同上（同一条线，共用一套引脚）                 |

驱动器地址：yaw = 2、pitch = 1，**跟着电机走，不跟端口**（yaw 被云台结构固定，地址不动，改的是 pitch）；**同一条线上两个地址必须不同**
（撞地址会被 `zdt.bus_plan` 判 `conflict` 并拒绝开总线，避免一条指令两台电机一起动）。
串口与 pinmap 落点见 `config.py` 的 `PITCH_DEV`/`PITCH_PINS`、`YAW_DEV`/`YAW_PINS`；
两个 `*_DEV` 写成同一路径即共用总线，写回两条不同路径也照样能用（驱动按设备归并）；
`PINMAP_STRICT=False`——pinmap 失败只告警，避免把真故障藏成"打不开"；
U0 混有内核日志，开机清 RX（`FLUSH_RX_ON_START`）。
两轴 TX 并联到 MCU 的 RX：若两轴都设 `Response=Receive`，回帧可能同时上线互相踩，
建议两轴设 `Response=None`（看门狗对"从未回帧的轴"自动停用）或只留一轴回复。

**方向**：两轴正方向均 CCW（`yaw CCW=左`，`pitch CCW=上`）；
自检序列 = yaw 左→右、pitch 上→下。
**闭环符号**：`DIR_SIGN_*` 按几何推断、**未经标定**——
上电追踪若越追越偏（误差持续变大、云台一路跑向一侧），把对应项翻号；
`DIVERGE_GUARD` 会兜底停机，不会撞到底。

---

## 3. 调参（现场只改 `config.py` 一个文件）

追踪手感 = "画面偏差 1px，云台修正多少脉冲"。所有参数在 `config.py`，但注意——
**文件加载时会执行 `apply_aim_profile(AIM_PROFILE)`，强制覆盖其中 6 个值**，直接改字面值可能不生效。

### 3.1 追踪手感

换算链：**脉冲 = |误差px| × `PULSE_PER_PX_轴` × `GAIN_轴`**（再受 `MAX_STEP_PULSES` 限幅）。

> ⚠ **profile 覆盖机制**：`config.py` 加载末尾执行 `apply_aim_profile(AIM_PROFILE)`，
> 把 `GAIN_YAW/PITCH`、`GAIN_COARSE`、`RPM_FINE/COARSE`、`MAX_STEP_PULSES` 六项按档位表**覆盖**。
> 改这六项要动 profiles 表或换档位名（数值见 `config.py`）；其余参数以字面值为准。

| 参数 | 作用 |
|---|---|
| `PULSE_PER_PX_YAW/_PITCH` | ★ 主参数：1px 偏差发几个脉冲。越大越快越易超调；当前为未标定占位，上板前必须实机标定 |
| `GAIN_*` / `RPM_*` / `MAX_STEP_PULSES` | 单帧修正比例（必须 ≤1）/ 转速 / 单帧限幅；**被 profile 覆盖，见上** |
| `DEADBAND_PX` | 死区，应 ≥1.5× 实测回差，否则在齿隙里来回抖 |
| `COARSE_PX` | \|e\| 超过它切换粗调增益 `GAIN_COARSE` |
| `ACC_DEFAULT` | 曲线加减速档位；**越小越柔；0 = 瞬时启停（勿用）** |
| `COMMAND_INTERVAL_S` | 发帧间隔；太小会指令堆叠"冲过头" |

> 改手感**一次只动一个数**，跑一轮看效果再动下一个——一次改多个分不清谁起作用。
> 自动标定默认关闭。调试时临时开启 `AUTO_CALIBRATE` 会跳过开机搜索，标完置回。

### 3.2 上电时序

- 默认上电选题待机，U2 连接天猛星 UART1。Q1 仅循迹，Q2、Q3 停车并分别在 2、4 秒内找框，Q4、Q5 最多找框 3 秒，参考点入环后循迹 1、2 圈并持续跟踪。Q6 复用底盘 Q4 单圈协议，对准第三环起点、首次 R 开始画圆，双弯校时，D 停止。STOP 返回待机。
- 跑道用 5 cm 黑横线起停，任意至少 4 路黑连续 2 帧确认，首次出发、驶离后每次再确认计一圈。每圈两个半圆只提供校时时间戳。
- `TASK_MENU=False` 恢复原调试三键和上电自动搜索。首次运行前核对传动比、行程、线缆及 IMU 安装。
  搜索、IMU 辅助与失锁策略见应用 README §5。

### 3.3 光斑读数

`LASER_MODE="fixed"`：全程不检测，Q2～Q5 计算黑框中心与常量的偏差，Q6 计算第三环目标点与常量的偏差（`LASER_U/V_NOMINAL`）。
重装激光笔/换镜头后重标：临时改 `"detect"`，把屏幕左上角读数填回这两个常量，再改回 `"fixed"`。

---

## 4. 改完必须做的事

让"板子跑的"和"仓库里的"能对上号，并让门禁证明没改坏。命令一律在 `maixcam2_rect_center/` 下、用 `"D:/Python311/python.exe"` 执行（为什么见 §4.1）。

1. **提升 `vision/logic.py` 顶部 `BUILD_ID`**（格式 `<语义版本>-YYYY-MM-DD`，如
   `1.9.0-2026-11-12`；首段必须与 `app.yaml` 的 `version` 一致，**两处一起改**）。
   `main.py` 只是桩，不持有版本号。**每轮改源码都要让它与上一版不同**：
   功能或结构变更升 minor，修修补补升 patch，同一天多次改动由 patch 承担。
   板端打印 `[rect-center] <BUILD_ID>`，**与本地逐字一致才算跑的新代码**。
   改了 `main.py` / `config.py` / `vision/*` / `target_api.py` 任一个都要做。
2. **重生成单文件版**：`tools/build_single.py`。
   ⚠ 新增/改名 `vision/*.py` 或根级模块后，必须同步脚本内 `MODULES` 清单。
3. **跑门禁（一条命令全包）**：

   ```bash
   "D:/Python311/python.exe" -B tools/check_pc.py   # build --check/--smoke + check_app --manifest(含包内清单核对) + 全部测试
   ```

   - 依次是：`check_app --manifest`（包内清单）→ `build_single --check/--smoke`（单文件版是否过期）
     → `test_smoke`（合成图回归：中心精度、负样本、长宽比边界、偏差符号）。
   - `test_smoke` 只证明链路没坏，**不证明真机可用**：改阈值或动候选生成后，
     必须用 `run_pc.py --images` 对真机帧逐帧复核。
   - **退出码 1 才是真失败**；`--quick` 为兼容保留，当前没有可跳过的长用例。

### 4.1 PC（Windows）上怎么跑

板端专属的东西（MaixPy SDK / 显示 / 串口）PC 上跑不了，其余全部可在 PC 复现——调参与复现问题先走 PC：

```bash
"D:/Python311/python.exe" -B tools/run_pc.py --images 图/*.png            # 图片跑真实检测器
"D:/Python311/python.exe" -B tools/run_pc.py --video 录像.mp4 --limit 30  # 视频抽帧
"D:/Python311/python.exe" -B tools/run_pc.py --images 图/ --stage binary  # 导出二值图，查环是否闭合
```

没检出先看输出的 `reject` 计数：`area` 多 → 面积门或二值化；`quad` 多 → 近似没凑出四边；
`aspect` 多 → 方向/倾斜。

- ⚠ 本机路径含中文：**不要**用 `cv2.imread/imwrite`（返回 None），用 `run_pc.py` 的
  `imread_unicode/imwrite_unicode`。
- ⚠ 一律 `"D:/Python311/python.exe"`（系统 Python 已带 numpy/cv2）；WorkBuddy 托管 venv
  装不上 numpy/cv2，别在那里浪费时间。
- 现场只改 `config.py`；动阈值前先想是否该调曝光/位置，**别一上来放宽判据**。

---

## 5. ★ 每轮交 git（本项目最痛的坑：入口文件会被并发覆盖）

### 5.1 为什么要每轮交

`main.py` 在本项目被其他会话 / IDE 未保存标签页 / MaixVision 烧录**整份覆写过多次**，
写入者用的都是旧快照。`vision/*`、`config.py` 从未出事，**只有入口文件会丢**，
症状是"代码明明写了，上电却不生效"。git 是唯一可靠的回滚点 → **每完成一轮就提交**。

同理：有并行会话工作时**不要重命名或删除应用目录**——对方的相对路径写入会在旧路径
重新长出半个目录。确认无并发写入后再动目录结构。

### 5.2 一条命令提交（推荐）

```bash
"D:/Python311/python.exe" -B tools/git_round.py --check              # 检查 BUILD_ID / dist / 待提交清单
"D:/Python311/python.exe" -B tools/git_round.py -m "code: <摘要>"     # 精确 add 应用目录并 commit
```

脚本默认只 add `maixcam2_rect_center/`；要连记忆一起提交加 `--with-memory`。

### 5.3 手工提交要点

- 按路径精确 add；**绝不 `git add -A` / `git add .`**（并发写盘，会提交别人写一半的文件）。
- **门禁全绿后立即提交**——拖太久可能被并发覆盖，把坏版本入库。
- 仓库配了 `core.autocrlf=false` + `.gitattributes eol=lf`，**别改**。

### 5.4 回滚

```bash
git log --oneline -15 -- maixcam2_rect_center/main.py   # 看该文件历史
git checkout <sha> -- <文件>                             # 恢复单文件；或 git revert <sha>（更安全）
```

恢复后**必须重跑** `build_single.py --check` + `check_app.py --manifest`，确认没有半新半旧。

### 5.5 进库 / 不进库

- ✅ 应用本体、`tools/*.py` 与测试固件 png（`negative_e*.png` / `real_board_frame.png` /
  `real_scene_corner_gap.png`）、`dist/main_single.py`、应用目录 `*.md`、`.workbuddy/memory/*.md`。
- ❌ `__pycache__/`、可再生调试图（`e2e_report/`、`screenshot*/frame*/mask*/debug_*`）——`.gitignore` 兜底。
- 提交身份 `CloudyRain <cloudyrain@example.com>`（占位邮箱，推远程前先改）；
  远程 `github.com/Chemcrin/MaixCAM2-TargetCenter`。

---

## 6. 常见坑（都真实踩过）

1. MaixVision「运行当前文件」只下发一个文件 → `ModuleNotFoundError`。
   用「运行项目」，或先 `build_single.py` 再跑 `dist/main_single.py`。
2. MaixVision 烧录/并发会话会把 `main.py` 改回旧内容 → 上板前 `build_single.py --check` 当场验过期。
3. `image2cv()` 对灰度图返回 `(H,W,1)` 三维哑轴 → 别按 `ndim==2` 判灰度，按实际 shape 判断。
4. U0(A28/A29) **必须显式 pinmap**，空表静默不通（"yaw 不动"的历史根因之一）；
   ttyS0 还是系统日志口，故开机 `FLUSH_RX_ON_START`。
5. 位置模式 `acc=0` = 瞬时启停 → 卡顿/冲击。闭环给非 0 acc，越小越柔。
6. 自适应二值化对**厚胶带**不保证闭合：真机帧会漏掉靶纸、反把背景小矩形锁上。
   误锁比漏检更危险（漏检只 HOLD，误锁会把云台带偏）→ 上板前用真机帧跑 `run_pc.py` 复核。
7. `app.yaml` 的 `exclude` 漏目录 → 文档混进应用包；改完核 `check_app.py --manifest`。
8. 调试抓屏与报告会迅速堆爆项目目录 → 产物写 `reports/`（应用目录外）；
   `tools/clean_artifacts.py`（扫描）/ `--apply`（删除）只清可再生产物，**保留测试固件**；
   `check_app.py` 的 C11 在目录超 30MB 时直接判 FAIL（MaixVision 打包上限）。
9. 显示在主进程 daemon 线程（`SHOW_ASYNC=True`，`vision/output.py`）；**不要把 `Display()`
   放进子进程**——子进程起不来就一帧不画且无报错。排查先看 `[preview] mode=`。
10. 板端单帧超过 `RESULT_MAX_AGE_S` 即判 stale，且 `[perf]` 的 stage 被替换成 `"stale"`、
    **掩盖检测器真实阶段**。帧率塌到个位数先查这条链，
    详见 `存档/项目自检/板端识别问题整理_2026-10-13.md`。

---

## 7. 完成定义（DoD）

- **改完源码**：`BUILD_ID` 已更新 → `dist/main_single.py` 已重生成 → `check_pc.py` 全绿
  → **按精确路径提交**（前缀见 §0′）。
- **上板**：日志 `[rect-center] <BUILD_ID>` 与本地一致；`[gimbal] pinmap ... readback=` 两轴都 ok；
  `[aim] state=` 随误差在 COARSE/FINE/SETTLE 间切换；追踪起停柔和、停下激光不晃。
- **留痕**：往 `.workbuddy/memory/YYYY-MM-DD.md` **追加**一行本轮做了什么、怎么验证的
  （只记有长期价值的结论与坑）；跨会话必须知道的约定 → `MEMORY.md`。
  ⚠ 都在仓库根，不要写进应用目录。

---


