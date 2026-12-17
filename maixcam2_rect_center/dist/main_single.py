#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
main_single.py · 25E 靶心识别（轨道 B）—— 单文件自包含版
================================================================================
★ 本文件由 tools/build_single.py 自动生成，请勿手改！
    改参数 -> config.py ；改算法 -> vision/*.py ；改流程 -> main.py
    改完在本目录重新执行：  python tools/build_single.py

用途：在 MaixVision 里点「运行当前文件」即可运行（不必用「运行项目」）。
      行为与模块化工程完全一致，输出也就完全一致。

生成时间：2026-12-17 21:08:36
    config.py                    sha1=6a863a57eed5
    main.py                      sha1=c68e3bb2cf72
    target_api.py                sha1=ad5330a26c92
    vision/__init__.py           sha1=01904dd699d3
    vision/algo.py               sha1=715f84982115
    vision/chassis.py            sha1=e178113f6a40
    vision/circle.py             sha1=19b2e43157d2
    vision/heading.py            sha1=87890bd9a624
    vision/logic.py              sha1=03412f67322b
    vision/maixvision_stream.py  sha1=c30d784f26a0
    vision/output.py             sha1=385dff9e85e1
    vision/poll.py               sha1=992056fd530e
    vision/zdt.py                sha1=55cea35d0ef1
"""

import sys as _sys
import types as _types

_SRC_SHA1 = {'config.py': '6a863a57eed5888cc35c2ffab29786677548f8d0', 'vision/poll.py': '992056fd530ecec7480c50b887eb69b6b1716aec', 'vision/heading.py': '87890bd9a624536a71bfeca3c4c10365921e6131', 'vision/algo.py': '715f84982115e6ccd70b1ecfb511d4472b9df2c9', 'vision/maixvision_stream.py': 'c30d784f26a0da91756e9a63f71ba795fdda7a8d', 'vision/circle.py': '19b2e43157d2b2785ec1e2f159c29e784b2c4db0', 'vision/chassis.py': 'e178113f6a40a31e9cd0397e469028035c716590', 'vision/zdt.py': '55cea35d0ef112b49362099d2f14455226bac894', 'vision/output.py': '385dff9e85e1d8735e7e6c27dd22749048e71bfd', 'vision/logic.py': '03412f67322b35b2df3a4fdeaf909153dd476c27', 'vision/__init__.py': '01904dd699d3c76bbd3d776a3b3a967cdbf01103', 'target_api.py': 'ad5330a26c9230ff2597860fb132a1bd1b66117d', 'main.py': 'c68e3bb2cf7254779363683353cbe8e58ee15a96'}

# --------------------------------------------------------------------------
# ① 各模块源码原样嵌入，运行时装进 sys.modules（保持原 import 语义）
# --------------------------------------------------------------------------
_MOD_SRC = {}

# ===== config  (config.py) =====
_MOD_SRC['config'] = r'''
class Config:
    # ---- 相机 / 显示 ----
    CAMERA_W = 640
    CAMERA_H = 480
    CAMERA_FPS = 40          # 25ms 采图周期，给 30+fps 识别/显示留余量
    CAMERA_BUFFERS = 2
    SKIP_FRAMES = 10
    # 取帧与相机请求帧率一致，识别忙时只留最新帧。预览单独限频，避免挤占识别。
    CAPTURE_MAX_FPS = 40
    # 软件畸变校正默认关闭：未按本镜头标定会**引入**畸变（2026-10-10 实测定案）
    LENS_CORR = False
    LENS_STRENGTH = 1.5
    SHOW = True
    # True = 保留 MaixVision 图传（仅在「运行项目」模式下有效）；
    # False = 强制本地屏、不图传。★ 实测：图传通道没建立时 send_image() 每帧空转 500ms
    # 并卡住整个解释器，识别会被拖到 20 秒/帧，所以默认关闭。要看画面再临时打开。
    SHOW_STREAM = True
    # 0 = 用屏幕原始宽度（推荐）：640×480 画布与相机同尺寸，驱动层不再缩放
    SHOW_WIDTH = 0
    SHOW_FPS = 20            # 显示节拍的**上限**；实际节拍会按绘制成本自适应下调
    SHOW_MIN_FPS = 15        # 自适应降频的下限（显示内容不降级，只降刷新率）
    SHOW_JPEG_QUALITY = 70
    # 子进程图传的投递宽度（0 = 原样投 640×480）。240 时编码/网络量约为原样 1/6，
    # 但画面细节（胶带边、同心圆）会被压掉，看判据时容易误判；默认投 480 兼顾清晰与带宽，
    # 现场追帧率再临时降回 240。
    SHOW_STREAM_WIDTH = 480
    VISION_ASYNC = True      # 后台识别，忙时只保留最新帧，不积压旧图
    SHOW_ASYNC = True        # 独立显示线程：标注绘制 + show() 都在里面，慢只掉预览帧
    # 显示线程的失败策略（2026-11-30 显示线程整线程崩死、画面冻结的教训）：
    # 绘制崩了先降级成"只显示原帧"，不再画框但画面继续；隔一阵再试一次标注。
    SHOW_RETRY = 5           # show() 连续失败多少次才停用预览（偶发一次只丢那一帧）
    SHOW_PAINT_RETRY = 150   # 标注绘制崩了以后隔多少帧再试（0 = 本会话不再试）
    RESULT_MAX_AGE_S = 0.40  # 以采图时刻计龄；过期结果不画框、不下发指令（30fps 下收紧窗口）
    OPENCV_THREADS = 1
    LOG_INTERVAL = 2.0

    # ---- 双 ZDT 云台链路（单总线方案，轴映射见 AGENTS.md §2）----
    #   两台驱动器并联在**同一条** UART 上，靠帧头地址区分：
    #     总线 = UART0 / A28,A29 / /dev/ttyS0（两轴共用一条线，省下一路串口）
    #     yaw   ID=2（云台结构固定，地址保持原值，不拆电机改菜单）
    #     pitch ID=1
    #   ★ 同一条线上两个 ID 必须不同；撞地址会被 zdt.bus_plan 判 conflict 并拒绝开总线
    #     （否则一条指令两台电机一起动，云台会自己打自己）。
    #   ⚠ 两轴 TX 并联到 MCU 的 RX：若都设 Response=Receive，回帧可能同时上线互相踩。
    #     推荐两轴 Response=None（不回复，只发令；看门狗对"从未回帧的轴"自动停用），
    #     或只留一轴回复。
    ENABLE_GIMBAL = True
    YAW_DEV, YAW_BAUD = "/dev/ttyS0", 115200
    YAW_PINS = {"A28": "UART0_TX", "A29": "UART0_RX"}
    PITCH_DEV, PITCH_BAUD = "/dev/ttyS0", 115200
    # ⚠ U0 必须显式 pinmap（空表静默不通）；ttyS0 还是系统日志口，故开机清 RX
    PITCH_PINS = {"A28": "UART0_TX", "A29": "UART0_RX"}
    ADDR_YAW, ADDR_PITCH = 2, 1
    PINMAP_STRICT = False    # 失败只告警，避免把真故障藏成"打不开"
    FLUSH_RX_ON_START = True
    MOTOR_PULSES_PER_REV = 3200   # 运动时间模型用；未标定前用出厂值
    # 闭环方向符号：两轴正方向均 CCW（yaw CCW=左 / pitch CCW=上）。
    # 相机与激光同装云台 ⇒ 云台转过去时靶心在画面里反向移动，故取 -1。
    # ⚠ 未经标定：上电若"越追越偏"，把对应项翻成 +1。
    DIR_SIGN_YAW = -1
    DIR_SIGN_PITCH = -1
    # 11-13 的 80 脉冲约 141px，先按同焦距、两轴同传动估算。上板分轴复测。
    PULSE_PER_PX_YAW = 0.568
    PULSE_PER_PX_PITCH = 0.568
    GAIN_YAW = 0.5                # 被 AIM_PROFILE 覆盖，实际值见文件末尾 profiles
    GAIN_PITCH = 0.5              # 同上
    DEADBAND_PX = 2.0             # 每轴死区；1 脉冲约 1.8px，死区小于它会在两点间来回跳
    MAX_STEP_PULSES = 360         # 同上，被 profile 覆盖
    RPM_FINE = 300                # 同上，被 profile 覆盖
    COMMAND_INTERVAL_S = 0.08

    # ---- 闭环口径 ----
    # True = 用 raw_u/raw_v 算 dx/dy：本链路无滤波，两者恒等；保留该开关以兼容闭环代码
    AIM_USE_RAW = True
    JUMP_REJECT_PX = 400.0        # 离群拒收：先当误检丢掉
    JUMP_CONFIRM_FRAMES = 3       # 连续这么多帧才采信跳变
    COARSE_PX = 24.0              # |e| 超过它切粗调
    GAIN_COARSE = 0.9             # 被 profile 覆盖；必须 ≤1，否则增量闭环不收敛
    RPM_COARSE = 1200             # 被 profile 覆盖

    # ---- 链路健康 ----
    ENABLE_ACK_WATCHDOG = True
    E2_REENABLE = True            # 收到 E2（未使能/堵转）自动补发一次 0xF3
    E2_WINDOW_S = 2.0
    E2_FAULT_COUNT = 10
    RX_TIMEOUT_MS = 300           # 只在收到过确认帧后生效；0 = 关闭
    RX_TIMEOUT_LIMIT = 20
    UART_RX_MAX_BYTES = 256
    UART_RX_BUFFER_MAX_BYTES = 1024

    # ---- 识别（降采样 Otsu 提案 → 窄带黑带验证 → 四边梯度精修 → 内框对角线交点）----
    SEARCH_WIDTH = 320            # 提案阶段长边上限：1/2 尺度下胶带仍连续，像素量被钉住
    EDGE_SAMPLES = 24             # 每条边的采样位置数；参与覆盖率统计与拟线点数
    REFINE_RADIUS = 6             # 搜索态精修的法线搜索半径（px）
    TRACK_RADIUS = 12             # 跟踪态精修半径：允许比搜索态更大的帧间位移
    MIN_QUAD_SIDE = 14            # 提案四边形最短边（降采样尺度 px）
    MIN_CONTOUR_AREA = 350        # 提案连通域最小面积（降采样尺度 px2）
    MIN_AREA_RATIO = 0.025        # 同上，按画幅比例兜底（远处小靶纸不能让位给大暗块）
    MAX_AREA_RATIO = 0.92         # 提案面积上限占画幅比例
    MAX_CANDIDATES = 8            # 每种掩膜保留的提案上限；验证代价线性，别调太大
    MAX_CONTOURS = 128            # 亮面补集轮廓的截断数（暗背景下轮廓可能成百上千）
    APPROX_EPSILON = 0.025        # approxPolyDP 的周长比例系数
    ADAPTIVE_BLOCK_SIZE = 31      # Otsu 无目标时的局部阈值块大小
    ADAPTIVE_C = 8.0
    MAX_LINE_RESIDUAL_PX = 2.0    # 单边拟线残差上限：超了说明这条边本来就不是直线
    MIN_EDGE_CONTRAST = 20.0      # 暗带与纸面的灰度差下限
    MIN_EDGE_COVERAGE = 0.55      # 单边"达标采样点"占比下限
    WEAK_EDGE_COVERAGE = 0.25     # 允许一条边偏弱（反光/遮挡），其余边仍须达标
    MAX_DARK_BRIGHT_RATIO = 0.72  # 暗带灰度 / 纸面灰度 上限
    RECT_ASPECT_MIN = 1.05        # 实测四边形长边/短边窗：下限杀正方形（方形显示器/窗框）
    RECT_ASPECT_MAX = 3.40        # 上限给强透视留裕量（物理外框 1.35，纸边 1.41）
    BLACK_FRAME_MM = 18.0         # ★ 胶带实测宽度，直接进判据；换胶带宽度必须改这里
    TARGET_SHORT_MM = 210.0       # A4 纸面物理尺寸，单应估计用
    TARGET_LONG_MM = 297.0
    ROI_PADDING = 0.20            # 跟踪 ROI = 上帧外框 × (1+该比例) + ROI_MIN_PADDING
    ROI_MIN_PADDING = 24.0
    MIN_ROI_SIZE = 32             # ROI 任一边小于它就不要了，直接回全图
    CENTER_ALPHA = 0.70           # 显示用一阶低通；闭环走 raw_u/raw_v，不受此值影响
    FILTER_RESET_PX = 25.0        # 单帧跳变超过它直接对齐，不拖尾
    RECT_MODEL_MM = (TARGET_LONG_MM, TARGET_SHORT_MM)  # 纸面模型尺寸；只影响 width_mm/height_mm 输出
    RECT_KEEP_STAGES = False      # 真：把二值图留在 last_stages，供 --stage 导出
    # ★ 重搜的单帧时间上限（毫秒），0 = 不限制。只截断"这一帧还继续验不验"，
    #   不改任何判据（带宽/亮度/覆盖率/形状门一个都不放松）；**提案阶段不截断**，
    #   所以候选集与不设预算时完全一致（见 logic._candidate_quads 的说明）。
    #   为什么要有它：板上一次带宽体检约 9ms，一个 `_scan` 最多 8 候选 × 2 档阈值，
    #   掉锁一帧曾经冲到 100~400ms（更早版本 500~1400ms）；而超过
    #   RESULT_MAX_AGE_S(0.40s) 的结果算完即丢，那段时间白付还拖慢采集与显示。
    SEARCH_BUDGET_MS = 150.0

    # ---- 激光光斑读数（相机与激光固连，光斑位置近似固定）----
    # "fixed"：不检测，每帧只算"黑框中心 − 标定常量"，零开销（默认）
    # "detect"：每 LASER_INTERVAL_S 实测一次，用于重标 U/V
    ENABLE_LASER = True
    # 标定依据（逐次叠加；v 变小 = 常量上移）：
    #   ① 实机一帧"光斑已落在黑框中心"读数 dx=-0.7、dy=-47.8（dy = 靶心v − 光斑v）
    #      → 光斑比旧常量 (294,202) 高 47.8px，v 202 → 154；
    #   ② 收敛后光斑仍比靶心低约 8px → v 154 → 162；
    #   ③ 2026-12-08 换接电机后复测：靶心已收敛到常量点，实拍光斑却在靶心右下
    #      （屏幕截图量得约右偏 7px、下偏 18px）→ u 293 → 299、v 162 → 180；
    #   ④ 同日上机复核：光斑比标记低 1px → v 180 → 179（u 保持 299）。
    # 连改三次说明"固连"在漂：再次偏移先查激光笔支架是否松动、镜头是否被碰，
    # 不要只靠改常量把当前机械状态追着记。
    LASER_U_NOMINAL = 307
    LASER_V_NOMINAL = 180

    LASER_ROI_RADIUS = 64
    LASER_MODE = "fixed"
    LASER_MIN_PEAK = 140.0
    LASER_MIN_CONTRAST = 20.0
    LASER_MIN_PIXELS = 2
    LASER_MAX_PIXELS = 160        # 面积上限挡白墙高光/灯罩反光
    LASER_INTERVAL_S = 0.30
    LASER_MAX_JUMP_PX = 40.0      # 单次更新跳变上限，0 = 关闭
    LASER_SMOOTH_ALPHA = 0.60

    # ---- 瞄准调度 ----
    AIM_PROFILE = "smooth"        # 见文件末尾 profiles：覆盖比例档/速度/单次脉冲限幅
    AIM_PROGRESSIVE = True
    ACC_TRACK = 80                # 兼容旧命令的兜底斜坡档（新命令自带 acc）
    # ★ 速度曲线：误差大走得快、误差小走得慢，一条指令一次完整的加速—匀速—减速。
    #   单位是**电机轴**度/秒；有减速比时输出端按比例更慢。
    AIM_DEG_S_PER_PX = 0.5        # 每 1px 误差想要多少度/秒（线性段）
    AIM_MIN_DEG_S = 120.0           # 最低速度：再小驱动器只有 1rpm 档，实际约 6°/s
    AIM_MAX_DEG_S = 180.0          # 最高速度：限制"短时间内转一大截"
    AIM_RAMP_S = 0.12             # 起停斜坡时间（驱动器按此反解 acc 档位）
    AIM_WAIT_MOTION = True
    AIM_MOTION_MARGIN_S = 0.03
    # 小偏差微调仍等待动作完成后的新图。大步、转弯和惯性盲跟沿用原节拍。
    FINE_TRACK_ENABLED = True
    FINE_INTERVAL_S = 0.035
    FINE_RAMP_S = 0.025
    FINE_MARGIN_S = 0.008
    FINE_GAIN_FLOOR = 0.65       # 仅同向连续偏差，保留静止死区和反向制动
    # 运动跟随只对新鲜黑框生效。沿用电机方向、实测参考点与总脉冲上限。
    FOLLOW_ENABLED = True
    FOLLOW_MAX_AGE_S = 0.12
    FOLLOW_MAX_ERROR_PX = 100.0
    FOLLOW_RAMP_S = 0.012
    FOLLOW_MARGIN_S = 0.006
    FOLLOW_GAIN = 0.80
    FOLLOW_CARRY = 0.92          # 动作后同向仍落后时，保留上次修正的一部分
    FOLLOW_EXTRA_LIMIT = 22      # 额外脉冲数上限，同时受当前剩余误差限制
    FOLLOW_LEAD_S = 0.060        # 额外考虑下一次出帧和驱动起动的耗时
    FOLLOW_LEAD_PX = 6.0         # 起步提前量上限，单帧跳变不预测
    FOLLOW_REVERSAL_S = 0.45     # 短时连续反向后暂停追加修正的时间
    FOLLOW_SETTLE_S = 0.075      # 反复回摆时多等相机更新，正常移动不增加等待
    AIM_HISTORY_MAX_GAP_S = 0.30
    DIVERGE_GUARD = True          # 发散兜底停机
    DIVERGE_CONFIRM_FRAMES = 6
    DIVERGE_RATIO = 1.15
    DIVERGE_MIN_PX = 4.0
    GIMBAL_CALIBRATED = True      # 改过脉冲/像素后若闭环发散，先置 False 只跑识别
    # ---- 开机自标定：第一段稳定目标上自己走四步探针，测换算系数与方向 ----
    #   测完直接写进运行期 tuning，不改磁盘配置；日志会打印可粘贴的 config 行。
    AUTO_CALIBRATE = False        # 调试标定和上电搜索互斥，手动开启时标定优先
    CAL_PROBE_PULSES = 60         # 探针脉冲数（3200 细分下约 6.8°）
    CAL_PROBE_DEG_S = 120.0        # 探针速度：慢，能看清
    CAL_RAMP_S = 0.15             # 起停斜坡
    CAL_SETTLE_S = 0.45           # 停稳后再量（齿隙回弹要时间）
    CAL_TIMEOUT_S = 2.0           # 单个相位等测量超时
    CAL_START_TIMEOUT_S = 10.0    # 开机等目标超时：超了就保留配置值直接追踪
    CAL_VALID_FRAMES = 4          # 起始锁定需要连续几帧
    CAL_STABLE_PX = 3.0           # 这几帧中心的最大离散度
    AUTO_SEARCH_ON_BOOT = True    # 首张新鲜帧无目标才动，STOP 不会被自动搜索覆盖
    SEARCH_ANGLE_DEG = 90.0       # 上电点→左→原点→右→原点，先核对行程和线缆
    YAW_GEAR_RATIO = 1.0          # 云台 yaw 转一圈对应电机转数，暂按直驱
    IMU_ENABLED = True            # 主板必须随镜头转动
    IMU_YAW_SIGN = 1              # 沿静止加速度方向投影，左转应为正
    IMU_SAMPLE_HZ = 100
    IMU_MAX_GAP_S = 0.06         # 采样中断后丢弃旧航向
    IMU_HOLD_S = 0.25            # 从最后一次看到黑框的采图时刻起计
    IMU_MAX_CORRECTION_DEG = 12.0
    TURN_MIN_DPS = 10.0          # 仅在上次运动已结束、相机仍明显转动时启用
    TURN_LEAD_S = 0.08           # 用最近的剩余转速预估下一段运动期间的偏移
    TURN_MAX_LEAD_DEG = 6.0
    TURN_RAMP_S = 0.025          # 转弯期间沿用现有速度和脉冲上限，缩短启停时间
    RECT_PERSPECTIVE_RATIO = 1.20  # 近正方形时要求对边明显近大远小
    SELF_TEST_ANGLE_DEG = 5.0     # 自检按左、右、上、下往返，结束回到起点
    MANUAL_RPM = 120              # 恢复 1.10 已知可用值（15rpm 实测不动）
    MANUAL_ACC = 80               # 恢复 1.10 已知可用值
    MANUAL_SETTLE_S = 0.25
    ENABLE_TOUCH_BUTTONS = True
    TASK_MENU = True             # 主应用上电只预览，Q2~Q6 从按下时刻开始计时
    TASK_SEARCH_S = 3.0
    TASK_SEARCH_LIMITS = {"Q2": 2.0, "Q3": 4.0}
    CHASSIS_ENABLE = True        # 只接云台调试时关闭，选题模式下使用
    CHASSIS_DEV = "/dev/ttyS2"
    CHASSIS_PINS = {"B0": "UART2_TX", "B1": "UART2_RX"}
    CHASSIS_TIMING_MS = None    # 单圈预跑实测 (首次出弯, 第二次出弯, 停车)，均从起跑累计
    CIRCLE_TIME_S = 16.0        # Q6 无预跑基准时的试跑圈时，亦用于静止调试
    CIRCLE_RADIUS_MM = 60.0     # 靶纸第三环
    CIRCLE_ALIGN_MM = 10.0      # 与起点的平面距离，而非到圆的距离
    CIRCLE_ALIGN_FRAMES = 3     # 连续新鲜帧
    CIRCLE_FINISH_LEAD_S = 0.20  # 联动车上预留首个 R 回报及云台收尾时间，需实测
    CIRCLE_RAMP_S = 0.4         # 校时调速过渡
    CIRCLE_RATE_LIMIT = 0.35    # 角速度相对初始值最大偏离比例
    CHASSIS_Q1_LAPS = 0         # 0 沿用底盘 K2 的 N，或固定为 1..5
    CHASSIS_WAIT_S = 5.0        # Q4/Q5 等待固定参考点进入 20 mm 的总时限
    CHASSIS_LOST_S = 0.50       # 行驶中连续缺少有效测量则停车
    TASK_SCAN_ACC = 135           # 直驱时按驱动器模型，90° 约 0.60s
    TASK_SETTLE_S = 0.08         # 选题扫描换段等待，手动自检仍用 MANUAL_SETTLE_S
    AUTO_TRACK_ON_BOOT = True     # TASK_MENU=False 时才允许上电直接搜索/追踪


def apply_aim_profile(cfg):
    """Only these six values belong to a profile; unknown names fail at startup."""
    profiles = {"smooth": (.35, .35, .70, 60, 150, 80),
                "responsive": (.50, .50, .90, 120, 400, 360)}
    name = cfg.AIM_PROFILE
    if name not in profiles:
        raise ValueError("unknown AIM_PROFILE: %s" % name)
    for key, value in zip(("GAIN_YAW", "GAIN_PITCH", "GAIN_COARSE", "RPM_FINE", "RPM_COARSE", "MAX_STEP_PULSES"), profiles[name]):
        setattr(cfg, key, value)
    return cfg


apply_aim_profile(Config)
'''

# ===== vision.poll  (vision/poll.py) =====
_MOD_SRC['vision.poll'] = r'''
"""① 轮询层：取帧 → 灰度 → 帧率统计 → 识别线程。

四层之一（见 `docs/识别链路四层分层方案.md`），职责只有"把画面安全地搬进识别线程"：

    FrameRate            滑动窗口帧率计（采集/识别/显示三处各自独立实例）
    to_gray              MaixPy 帧 → cv2 灰度 ndarray（零拷贝借用相机缓冲）
    to_gray_frame        校验入参、去掉 (H,W,1) 哑轴
    FramePoller          每帧一次：cam.read() → 可选镜头校正 → 灰度
    LatestFrameWorker    单识别线程 + 两个"最新槽位"，最新优先、丢弃旧帧

三条约束：

1. 不产生识别判据（"找到框没有"属于算法层与逻辑层）；
2. 不持有跨帧状态（`FramePoller` 每帧独立），唯一的跨帧状态是线程槽位与帧率窗口；
3. 不碰串口与屏幕，只碰相机。

依赖方向：**本层不 import 其余三层**，是依赖图的最底层。

`to_gray` 保持**零拷贝**语义：`image2cv(copy=False)` 借用的相机缓冲会在下一次
`cam.read()` 时被覆写，跨线程传递前必须 copy —— 这件事由 `LatestFrameWorker.submit` 负责。
"""
import threading
import time
from collections import deque

import cv2
import numpy as np

__all__ = ["FrameRate", "to_gray", "to_gray_frame", "FramePoller", "LatestFrameWorker"]

# ------------------------------------------------------------------ 帧率
class FrameRate:
    """滑动窗口帧率计。按"成功完成的事件时刻"计时；返回 (平均fps, low1)。

    三处复用（各自独立实例，口径不同、切勿混读）：
        capture_rate —— 主循环 cam.read() 速率   → [perf] capture=
        preview.rate —— 显示 show() 完成速率      → [perf] disp= / 屏幕文字 disp
        worker.rate  —— 识别帧处理完成速率        → [perf] detect_fps=

    low1 = "最慢 1% 帧间隔的倒数"：用于暴露**卡顿**——平均值好看但偶发长停顿
    （如显示阻塞）时，fps 可能仍高，而 low1 会被那几帧长间隔拉低，比平均值更诚实。
    """

    def __init__(self):
        self._times = deque(maxlen=120)   # 只留最近 120 个时刻，足够覆盖 2s 窗口

    def record(self, now):
        self._times.append(float(now))

    def values(self, now):
        ts = list(self._times)
        if len(ts) < 2:
            return 0.0, 0.0
        # 只看最近两秒内的时刻：统计窗口滚动，旧的读数随时间长自然淡出。
        # 关键：把"距上一个事件已过去的时间(stall)"也算作一次间隔 —— 否则一旦卡住，
        # 窗口里只剩早先的高速样本，会把上次的快读数永久挂在屏幕上。
        recent = [t for t in ts if t >= float(now) - 2.0]
        if len(recent) < 2:
            return 0.0, 0.0
        gaps = np.diff(recent)
        stall = float(now) - recent[-1]
        if stall > gaps.max():
            gaps = np.append(gaps, stall)          # 把"当前这段停顿"并入间隔序列
        fps = (len(recent) - 1) / max(1e-6, float(now) - recent[0])   # 平均帧率
        slow = np.sort(gaps)[-max(1, int(np.ceil(len(gaps) * 0.01))):]  # 最慢的 1% 间隔
        return fps, 1.0 / max(1e-6, float(np.mean(slow)))              # low1


# ------------------------------------------------------------------ 灰度
def to_gray(img, image_module):
    """MaixPy 相机帧 → cv2 灰度 ndarray（H×W，uint8）。

    优先走 `image2cv(..., copy=False)` **零拷贝**借用相机缓冲（不额外占内存、最快），
    因此返回的数组在下一次 cam.read() 前必须用完；跨线程传递前务必先 copy（见 LatestFrameWorker.submit）。
    按通道数兜底：单通道直接取、3 通道按 RGB2GRAY、4 通道按 RGBA2GRAY；
    都不能识别时退回 copy=True 的 BGR 再转灰度。
    """
    a = image_module.image2cv(img, ensure_bgr=False, copy=False)
    if a.ndim == 2:
        return a
    if a.ndim == 3 and a.shape[2] == 1:
        return a[:, :, 0]
    if a.ndim == 3 and a.shape[2] == 3:
        return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY)
    if a.ndim == 3 and a.shape[2] == 4:
        return cv2.cvtColor(a, cv2.COLOR_RGBA2GRAY)
    b = image_module.image2cv(img, ensure_bgr=True, copy=True)
    if b.ndim == 2:
        return b
    return cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)


def to_gray_frame(gray):
    """校验输入并去掉 (H,W,1) 哑轴。返回 (H,W) uint8。

    只做格式规整，不做任何增强——真正的灰度转换在 `to_gray`。
    这里抛 `ValueError` 而不是静默返回，是为了让"喂错数据"立刻暴露在调用点。
    """
    g = np.asarray(gray)
    if g.ndim == 3 and g.shape[2] == 1:
        g = g[:, :, 0]
    if g.ndim != 2 or g.dtype != np.uint8:
        raise ValueError("process expects a uint8 grayscale image")
    return g


# ------------------------------------------------------------------ 取帧
class FramePoller:
    """每帧一次：`cam.read()` → 可选 `lens_corr` → 灰度。

    `poll()` 返回 `(gray, captured_at, read_ms)`；`gray is None` 表示本次没取到帧
    （相机尚未就绪/被独占），由调用方决定是 `continue` 还是走 `idle()` 保活。

    `captured_at` 在 `read()` 返回后**立刻**取，不含镜头校正与灰度转换的耗时。
    """

    def __init__(self, camera, image_module, lens_corr=False, lens_strength=1.5, clock=None):
        self._camera = camera
        self._image = image_module
        self._lens_corr = bool(lens_corr)
        self._lens_strength = float(lens_strength)
        self._clock = clock if clock is not None else time

    def poll(self):
        started = self._clock.perf_counter()
        img = self._camera.read()
        if img is None:
            return None, None, (self._clock.perf_counter() - started) * 1000.0
        captured = self._clock.perf_counter()
        if self._lens_corr:
            img.lens_corr(strength=self._lens_strength)
        return to_gray(img, self._image), captured, (captured - started) * 1000.0


# ------------------------------------------------------------------ 识别线程
class LatestFrameWorker:
    """单识别线程 + 两个"最新槽位"：一个待处理帧槽(_pending)、一个结果槽(_latest)。

    线程模型（时间轴 B）：
        · 主线程（生产者）：submit() 往 _pending 放**最新一帧**的副本；
        · 识别线程（消费者）：取走 _pending → callback() 处理 → 结果写 _latest；
        · 主线程（读者）：snapshot() 无锁等待地取回 _latest（可能滞后于当前摄像头帧）。

    "最新优先、丢弃旧帧"是刻意的：识别跟不上时保留最新画面才有意义，积压旧帧只会让
    追踪越追越偏。Camera / Display 这些**必须独占主线程**的资源一概不跨线程。
    """

    def __init__(self, callback, idle=None, asynchronous=True, clock=None):
        self.callback, self.idle = callback, idle
        self._clock = clock if clock is not None else time
        self._condition = threading.Condition()   # 保护 _pending / _latest / _stop
        self._pending = self._latest = None
        self._stop = False
        self.error = None
        self._snapshot_cache = (None, 0., 0.)
        self.dropped = 0                          # 因来不及处理而被覆盖的帧数（丢帧计数）
        self.rate = FrameRate()                   # 识别帧率（detect_fps 口径）
        self.valid_rate = FrameRate()
        self._durations = deque(maxlen=120)
        self.thread = None
        if asynchronous:
            # daemon=True：进程退出时线程自动结束，不必显式 join 也能安全收摊。
            self.thread = threading.Thread(target=self._run, name="rect-vision", daemon=True)
            self.thread.start()

    def submit(self, gray, captured_at):
        # ★ 必须拷贝：image2cv(copy=False) 借用的相机内部缓冲会被**下一次 read 覆写**，
        #   识别线程还没处理完就可能已被改写 → 后台线程必须持有自己的一份灰度图。
        item = (np.array(gray, dtype=np.uint8, order="C", copy=True), float(captured_at))
        if self.thread is None:
            self._process(item)          # 同步模式（VISION_ASYNC=False）：主线程内直接算
            return
        with self._condition:
            if self._stop:
                return
            if self._pending is not None:
                self.dropped += 1        # 上一帧还没被取走就被覆盖 → 记一次丢帧
            self._pending = item
            self._condition.notify()     # 唤醒识别线程

    def _process(self, item):
        started = self._clock.perf_counter()
        snapshot = self.callback(*item)  # callback = VisionControl.process（识别+偏差+闭环）
        # Keep the owned source buffer with its result: old geometry must never
        # be overlaid on a newer moving target image.
        snapshot = dict(snapshot, frame=item[0])
        completed = self._clock.perf_counter()
        with self._condition:
            self._latest = snapshot
            self.rate.record(completed)
            if snapshot.get('detector_result', snapshot.get('result', {})).get('valid'):
                self.valid_rate.record(completed)
            self._durations.append((completed - started) * 1000)

    def _run(self):
        """识别线程主体：循环取最新帧处理；无帧时走 idle() 维持串口保活。"""
        try:
            while True:
                with self._condition:
                    if self._pending is None and not self._stop:
                        # 20ms 超时轮询（而非无限 wait），保证 stop 能被及时看到。
                        self._condition.wait(timeout=0.02)
                    if self._stop:
                        return
                    item, self._pending = self._pending, None
                if item is not None:
                    self._process(item)
                elif self.idle is not None:
                    # 有帧就处理、没帧就保活：空闲时继续收 ACK，但不重发旧误差。
                    self.idle()
        except Exception as exc:
            # 识别线程异常不能静默：记下原因，主循环下一轮会读到 error 并抛出终止。
            with self._condition:
                self.error = repr(exc)
                self._latest = None
            print("[vision] worker failed: %s" % exc)

    def snapshot(self, now):
        """取回最近一次识别结果 + 识别帧率（主线程调用，非阻塞）。"""
        if not self._condition.acquire(False):
            return self._snapshot_cache
        try:
            fps, low1 = self.rate.values(now)
            self._snapshot_cache = self._latest, fps, low1
            return self._snapshot_cache
        finally:
            self._condition.release()

    def close(self):
        """停线程；必须等它真正退出——UART 归识别线程独占，未退干净就动硬件会打架。"""
        with self._condition:
            self._stop = True
            self._pending = None
            self._condition.notify()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                # 线程没停就动 UART/相机是竞态；宁可抛错让上层看见，也不静默降级。
                raise RuntimeError("vision worker did not stop; UART remains owned by worker")

    def metrics(self, now):
        """按需取有效识别吞吐和识别+控制 P95；不在逐帧热路径计算分位数。"""
        with self._condition:
            fps, low1 = self.valid_rate.values(now)
            durations = list(self._durations)
        return dict(valid_fps=fps, valid_low1=low1,
                    worker_p95_ms=float(np.percentile(durations, 95)) if durations else 0.)
'''

# ===== vision.heading  (vision/heading.py) =====
_MOD_SRC['vision.heading'] = r'''
"""随相机转动的 MaixCAM2 六轴 IMU。仅积分两次观测间的航向变化。"""
from collections import deque
import math
import threading
import time


class YawHistory:
    """按单调时钟记录连续采样段，查询时对采图时刻做线性插值。"""

    def __init__(self, cfg):
        self.gap = cfg.IMU_MAX_GAP_S
        self.sign = cfg.IMU_YAW_SIGN
        self.samples = deque(maxlen=int(cfg.IMU_SAMPLE_HZ * (cfg.RESULT_MAX_AGE_S +
                                                             cfg.IMU_HOLD_S + 1)))
        self.lock = threading.Lock()
        self.up = None

    def push(self, stamp, acc, gyro):
        with self.lock:
            if self.samples and not 0 < stamp - self.samples[-1][0] <= self.gap:
                self.samples.clear()
                self.up = None
            norm = math.sqrt(sum(v*v for v in acc))
            if not all(map(math.isfinite, (stamp, norm, *gyro))) or max(map(abs, gyro)) >= 999:
                self.samples.clear()
                self.up = None
                return
            # 比赛中板子可能竖装。低通估计竖直轴，减小车身加速对投影的影响。
            if 0.85 <= norm <= 1.15:
                unit = tuple(v/norm for v in acc)
                if self.up is None:
                    self.up = unit
                else:
                    self.up = tuple(.96*a + .04*b for a, b in zip(self.up, unit))
            if self.up is None:
                return
            rate = self.sign * sum(a*b for a, b in zip(self.up, gyro))
            yaw = 0.
            if self.samples:
                t, previous, last_rate = self.samples[-1]
                yaw = previous + (rate + last_rate) * .5 * (stamp - t)
            self.samples.append((stamp, yaw, rate))

    def delta(self, captured, now):
        """采图到最近样本间的相机转角（左正）。不跨缺口，不外推旧角速度。"""
        with self.lock:
            if len(self.samples) < 2 or captured < self.samples[0][0]:
                return None
            # 处理串口期间采样线程可能又写入了一帧，跳过决策时刻之后的数据。
            history = reversed(self.samples)
            for right, current, _ in history:
                if right <= now + 1e-9:
                    break
            else:
                return None
            if now - right > self.gap or captured > now:
                return None
            if captured >= right:
                return 0.
            end = current
            for t, angle, _ in history:
                if t <= captured:
                    return current - (angle + (end-angle)*(captured-t)/(right-t))
                right, end = t, angle
        return None


class CameraIMU(YawHistory):
    """独立采样，不访问串口。SDK 缺失或读数异常时允许视觉独立工作。"""

    def __init__(self, cfg, clock, sensor):
        super().__init__(cfg)
        self.clock, self.sensor = clock, sensor
        self.period = 1.0 / cfg.IMU_SAMPLE_HZ
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, name='camera-imu', daemon=True)
        self.thread.start()

    @classmethod
    def open(cls, cfg, clock):
        if not cfg.IMU_ENABLED:
            return None
        try:
            from maix.ext_dev import imu
            sensor = imu.IMU('lsm6dsowtr', mode=imu.Mode.DUAL,
                             acc_odr=imu.AccOdr.ACC_ODR_104,
                             gyro_odr=imu.GyroOdr.GYRO_ODR_104,
                             gyro_scale=imu.GyroScale.GYRO_SCALE_1000DPS)
            calibrated = sensor.calib_gyro_exists()
            if calibrated:
                sensor.load_calib_gyro()
            print('[imu] camera yaw, saved_bias=%s sign=%s' % (calibrated, cfg.IMU_YAW_SIGN))
            return cls(cfg, clock, sensor)
        except Exception as exc:
            print('[imu] vision only: %s' % exc)
            return None

    def _run(self):
        try:
            while not self.done.is_set():
                data = self.sensor.read_all(True, False)  # 已加载的零偏，角速度单位 °/s
                a, g = data.acc, data.gyro
                self.push(self.clock.perf_counter(), (a.x, a.y, a.z), (g.x, g.y, g.z))
                self.done.wait(self.period)
        except Exception as exc:
            with self.lock:
                self.samples.clear()
            print('[imu] read failed, vision only: %s' % exc)

    def close(self):
        self.done.set()
        self.thread.join(timeout=.5)


class HeadingReference:
    """每张有效帧重设黑框方向为零。仅保存当时的水平偏差和采图时间。"""

    def __init__(self, cfg, history):
        self.cfg, self.history = cfg, history
        self.reset()

    def reset(self):
        self.anchor = None

    def correct(self, result, now, tune, settled_at=None):
        visible = result.get('valid') and result.get('aim_valid') and not result.get('hold')
        if visible:
            self.anchor = (result['captured_at'], result['dx'])
        elif result.get('valid') or result.get('hold'):
            self.reset()  # 例如光斑无效，不允许绕过视觉的禁止控制信号
        if not self.anchor or self.history is None:
            return result, 'vision'
        stamp, dx = self.anchor
        if not 0 <= now-stamp <= self.cfg.IMU_HOLD_S:
            self.reset()
            return result, 'vision'
        delta = self.history.delta(stamp, now)
        scale = tune['ppp'] * tune['sign']
        if delta is None or not math.isfinite(scale) or not scale:
            self.reset()
            return result, 'vision'
        # 镜头自身的转动已包含车身和云台，不能再叠加一次电机命令。
        ppd = self.cfg.MOTOR_PULSES_PER_REV * self.cfg.YAW_GEAR_RATIO / 360.
        error = dx*scale/ppd - delta
        limit = self.cfg.IMU_MAX_CORRECTION_DEG
        if visible:
            if abs(delta) > limit:
                self.reset()
                return dict(result, aim_valid=False), 'turn_too_fast'
            # 仅在上次 yaw 动作已结束时估计车身转动。动作中 IMU 也会测到
            # 云台自身转速，不能直接拿来预测下一次动作。
            if settled_at is not None and stamp > settled_at and error:
                window = .02
                change = self.history.delta(now-window, now)
                if change is not None and change*error < 0:
                    rate = abs(change)/window
                    if rate >= self.cfg.TURN_MIN_DPS:
                        lead = min(rate*self.cfg.TURN_LEAD_S, self.cfg.TURN_MAX_LEAD_DEG)
                        error += math.copysign(lead, error)
                        return dict(result, dx=error*ppd/scale, turning=True), 'turn'
            return dict(result, dx=error*ppd/scale), 'vision+imu'
        if abs(error) > limit:
            self.reset()
            return result, 'vision'
        # 短暂丢框只更新 yaw，不伪造视觉 valid，也不沿用上次 pitch 偏差。
        return dict(result, aim_valid=True, dx=error*ppd/scale, dy=0.), 'imu_hold'
'''

# ===== vision.algo  (vision/algo.py) =====
_MOD_SRC['vision.algo'] = r'''
"""② 算法层：纯函数 —— 输出只由入参决定，无状态、无 I/O、不读 config、不打日志。

四层之一，只有三类内容：

    几何  line_cross / quad_diagonal_center / order_quad / project_points
          rect_quad / poly_area / edge_lengths / valid_quad
    采样  sample_points / profile_samples / refine_sample_points
    偏差  deviation（靶心 − 光斑，纯算术）

链路核心（为什么这样组织，每一条都对应板上的真实教训）：

1. **板上一次 Python 级 numpy/cv2 调用 ≈ 1ms，单帧耗时 ≈ 调用次数**（不是像素数）。
   热路径只允许整批一次的大图 cv2 调用（缩放/阈值/形态学/轮廓/remap），
   以及 `tolist()` 之后的小数组纯 Python 循环（求交/取中位/判门）。
2. **黑框是"一定物理宽度的暗带围出一块亮面"**。`profile_samples` 把物理矩形边
   按真实带宽（`BLACK_FRAME_MM`）向内外各取两点：暗带两点都须暗、纸面一点须明显更亮。
   带宽因此进入判据，细边框（显示器窄边、印刷细环）过不了；洞洞板、门框这类
   "没有闭合暗带"的结构也在覆盖率门上出局。
3. **中心取纸边（内框）对角线交点**。胶带上下不等宽时外框中心会偏出半个带宽，
   纸边不会；透视下每条边仍是直线，四线交角是几何精确解，不需要逐帧 warp。
4. 参数全部由调用方传入，所以本层可以在 PC 上脱离 `Config` 单独断言。

依赖方向：**本层不 import 其余三层**，只依赖 cv2 / numpy / math。
"""
import math

import cv2
import numpy as np

__all__ = [
    "line_cross", "quad_diagonal_center", "poly_area", "edge_lengths", "order_quad",
    "project_points", "rect_quad", "valid_quad",
    "sample_points", "profile_samples", "refine_sample_points",
    "deviation",
]


# ================================================================== 几何
def line_cross(a, b, c, d):
    """线段 ab 与 cd 所在直线的交点；平行或退化返回 None。"""
    ax, ay = float(a[0]), float(a[1])
    bx, by = float(b[0]), float(b[1])
    cx, cy = float(c[0]), float(c[1])
    dx, dy = float(d[0]), float(d[1])
    den = (ax - bx) * (cy - dy) - (ay - by) * (cx - dx)
    if abs(den) < 1e-9:
        return None
    t = ((ax - cx) * (cy - dy) - (ay - cy) * (cx - dx)) / den
    return ax + t * (bx - ax), ay + t * (by - ay)


def quad_diagonal_center(quad):
    """对角线交点 = 透视下的矩形中心。退化时返回 None，由调用方判失败。

    纯 Python（板上每次 numpy 调用 ~1ms，四点算术不值得付这个钱）。
    """
    q = [(float(p[0]), float(p[1])) for p in quad]
    if len(q) != 4:
        return None
    p = line_cross(q[0], q[2], q[1], q[3])
    if p is None or not (math.isfinite(p[0]) and math.isfinite(p[1])):
        return None
    return p


def poly_area(quad):
    """有向面积（图像坐标 y 向下时，顺时针为负）。用于判四边形绕向。"""
    return float(cv2.contourArea(np.asarray(quad, np.float32).reshape(-1, 1, 2), oriented=True))


def edge_lengths(quad):
    """四条边的长度，按顶点循环顺序返回。"""
    q = np.asarray(quad, np.float32).reshape(4, 2)
    return np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1)


def order_quad(points):
    """把四点整理成循环顺序，并把 x+y 最小的点转到首位。

    不强制图像的 TL/TR/BR/BL —— 框转过 45° 后"左上"不再是物理角点；
    只保证四点在环上相邻，后续 edges[i] 与 edges[i+1] 一定是物理相邻边。
    """
    p = np.asarray(points, np.float32).reshape(4, 2)
    center = p.mean(axis=0)
    p = p[np.argsort(np.arctan2(p[:, 1] - center[1], p[:, 0] - center[0]))]
    if poly_area(p) < 0:
        p = p[::-1]
    return np.roll(p, -int(np.argmin(p[:, 0] + p[:, 1])), axis=0).copy()


def project_points(matrix, points):
    """单应映射一批点；输入输出都是 (N,2)。"""
    p = np.asarray(points, np.float32).reshape(1, -1, 2)
    return cv2.perspectiveTransform(p, np.asarray(matrix, np.float64)).reshape(-1, 2)


def rect_quad(width, height, inset=0.0):
    """物理矩形的四角（mm），inset 为向内收缩量；顺序 TL/TR/BR/BL。"""
    return np.array([[inset, inset], [width - inset, inset],
                     [width - inset, height - inset], [inset, height - inset]], np.float32)


def valid_quad(quad, shape, min_side, min_area, allow_border=False, min_sine=0.16):
    """四边形合法性门：不出画、凸、最短边够长、相邻边不共线、面积够大。

    min_sine 是相邻边夹角的正弦下限（0.16 ≈ 9°），挡"几乎退化成一条线"的提案。
    阈值由调用方传入，本层不读 config。
    """
    q = np.asarray(quad, np.float32).reshape(4, 2)
    h, w = shape[0], shape[1]
    margin = 1 if allow_border else 2
    # 只有四个顶点，避免每次验证做多次小数组 roll / norm / min。
    points = q.tolist()
    edges = []
    for i, (x, y) in enumerate(points):
        if not (margin <= x < w-margin and margin <= y < h-margin):
            return False
        dx, dy = x-points[i-1][0], y-points[i-1][1]
        length = math.hypot(dx, dy)
        if length < min_side:
            return False
        edges.append((dx, dy, length))
    if not cv2.isContourConvex(q.reshape(-1, 1, 2)):
        return False
    for i, (x, y, length) in enumerate(edges):
        u, v, other = edges[i-1]
        if abs(x*v-y*u) < min_sine*(length*other+1e-6):
            return False
    return abs(poly_area(q)) >= float(min_area)


# ================================================================== 采样
def sample_points(gray, points):
    """按亚像素坐标批量采样灰度（一次 remap 取全部点，避免 Python 级逐点索引）。"""
    p = np.asarray(points, np.float32).reshape(-1, 2)
    return cv2.remap(gray, p[:, 0].reshape(1, -1), p[:, 1].reshape(1, -1),
                     cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(points.shape[:-1])


def profile_samples(kind, width, height, tape, t, paper_inset=4.0):
    """构造"暗带两点 + 纸面一点"的物理采样坐标，返回 (4边, len(t), 3, 2)。

    kind="inner"：入参是纸边（内框）四角，暗带在纸面外侧，故暗带采样沿外法线；
    kind="outer"：入参是胶带外沿四角，暗带在内侧，纸面见证点再往内让一个带宽。
    两种情形下"纸面见证点"永远比暗带点更深地落在靶纸内部，判据方向因此一致。

    纯几何、可缓存：同一 (kind, 物理尺寸, 带宽) 的采样模板整段会话只算一次。
    """
    boundary = rect_quad(width, height, tape if kind == "inner" else 0.0)
    edges = np.roll(boundary, -1, axis=0) - boundary
    if np.linalg.norm(edges, axis=1).min() < 1:
        return None
    center = np.array([width * 0.5, height * 0.5], np.float32)
    mid = (boundary + np.roll(boundary, -1, axis=0)) * 0.5
    inward = center[None, :] - mid
    inward /= np.maximum(np.linalg.norm(inward, axis=1, keepdims=True), 1e-6)
    base = (boundary[:, None, :] * (1 - t[None, :, None]) +
            np.roll(boundary, -1, axis=0)[:, None, :] * t[None, :, None])
    if kind == "inner":
        dark_offsets = (-0.35 * tape, -0.72 * tape)   # 负号 = 沿外法线离开纸面
        paper_offsets = float(paper_inset)
    else:
        dark_offsets = (0.35 * tape, 0.72 * tape)
        paper_offsets = float(tape) + float(paper_inset)
    out = np.empty((4, len(t), 3, 2), np.float32)
    out[:, :, 0, :] = base + inward[:, None, :] * dark_offsets[0]
    out[:, :, 1, :] = base + inward[:, None, :] * dark_offsets[1]
    out[:, :, 2, :] = base + inward[:, None, :] * paper_offsets
    return out


def refine_sample_points(quad, t, radius):
    """构造沿边法线的窄带采样点，返回 (points, base, normals, offsets)。

    points 形如 (4边, len(t), 2*radius+1, 2)：每条边每个采样位置取一排灰度，
    梯度极值即亚像素边位置；base/normals 供调用方把位移还原成图像坐标。
    """
    q = np.asarray(quad, np.float32).reshape(4, 2)
    nxt = np.roll(q, -1, axis=0)
    # 旋转边向量得到真法线。透视下边中点到顶点均值的方向会偏离垂线。
    edges = nxt - q
    normals = np.empty_like(edges)
    normals[:, 0], normals[:, 1] = -edges[:, 1], edges[:, 0]
    if edges[0, 0]*edges[1, 1] < edges[0, 1]*edges[1, 0]:
        normals *= -1
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-6)
    base = q[:, None, :] * (1 - t[None, :, None]) + nxt[:, None, :] * t[None, :, None]
    offsets = np.arange(-radius, radius + 1, dtype=np.float32)
    points = base[:, :, None, :] + normals[:, None, None, :] * offsets[None, None, :, None]
    return points, base, normals, offsets


# ================================================================== 偏差
def deviation(laser, result, use_raw=False):
    """靶心相对光斑的偏差：dx>0 靶心在光斑右侧，dy>0 靶心在光斑下方。

    约定：dx = u靶心 − u光斑，与后续串口直控云台同一套符号：
    电机方向由各轴 DIR_SIGN 映射；像素误差为正不代表固定的电机方向。

    use_raw：闭环取这一档（True）—— 取 result["raw_u"]/["raw_v"]。
    result["u"]/["v"] 是显示用的平滑中心；闭环用 raw 是为了不引入相位滞后。
    激光丢失或黑框无效时返回 None。
    """
    if not laser or not laser.get("found"):
        return None                        # ★ 必须先看 found：found=False 时 u/v 只是标称占位
    if not result or not result.get("valid"):
        return None
    if use_raw and result.get("raw_u") is not None and result.get("raw_v") is not None:
        tx, ty = float(result["raw_u"]), float(result["raw_v"])   # 闭环档：未平滑中心
    else:
        tx, ty = float(result["u"]), float(result["v"])           # 显示档：识别输出中心
    lu, lv = float(laser['u']), float(laser['v'])
    if not all(map(math.isfinite, (tx, ty, lu, lv))):
        return None
    size = result.get('image_size')
    if size is not None and not (0 <= lu < size[0] and 0 <= lv < size[1]):
        return None
    return (tx - lu, ty - lv)       # dx=靶心−光斑, dy 同理
'''

# ===== vision.maixvision_stream  (vision/maixvision_stream.py) =====
_MOD_SRC['vision.maixvision_stream'] = r'''
"""MaixVision protocol-0 CLIENT; JPEG/WebSocket run in a fresh process, no maix.

Protocol source: Sipeed/MaixCDK components/vision/src/maix_image_trans.cpp.
The parent only copies into one mmap slot under a nonblocking flock. The child
reopens the inherited fd: flock on a shared open-file-description cannot exclude
its parent, even though it is in another process.
"""
import base64
import hashlib
import mmap
import os
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time
try:
    import fcntl
except ImportError:  # Windows PC tools can import the application without POSIX I/O.
    fcntl = None

HEADER = 128
MAGIC = b'\xac\xbe\xcb\xca'
MAX_MESSAGE = 4*1024*1024
# C-level translation avoids a Python XOR loop for every JPEG byte (40fps).
_XOR_TABLES = tuple(bytes(v ^ key for v in range(256)) for key in range(256))


def packet(message, payload=b''):
    frame = MAGIC+struct.pack('<I', len(payload)+3)+bytes((0, message))+payload
    return frame+bytes((sum(frame)&255,))


def unpack_packet(frame):
    if len(frame) < 11 or frame[:4] != MAGIC or struct.unpack_from('<I', frame, 4)[0] != len(frame)-8 or frame[8] != 0 or sum(frame[:-1])&255 != frame[-1]:
        raise ValueError('invalid protocol-0 packet')
    return frame[9], frame[10:-1]


class WebSocketClient:
    def __init__(self, host, port):
        self.socket = socket.create_connection((host, port), timeout=.5)
        self.buffer = bytearray()
        self.fragments = bytearray()
        self.fragment_opcode = None
        try:
            key = base64.b64encode(os.urandom(16)).decode('ascii')
            request = ('GET / HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n' % (host, port, key))
            self.socket.sendall(request.encode('ascii'))
            while b'\r\n\r\n' not in self.buffer:
                data = self.socket.recv(4096)
                if not data or len(self.buffer) > 16384:
                    raise OSError('invalid WebSocket handshake')
                self.buffer.extend(data)
            headers, rest = bytes(self.buffer).split(b'\r\n\r\n', 1)
            self.buffer = bytearray(rest)
            lines = headers.decode('ascii').split('\r\n')
            fields = {line.split(':',1)[0].lower(): line.split(':',1)[1] for line in lines[1:] if ':' in line}
            expected = base64.b64encode(hashlib.sha1((key+'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
            if ' 101 ' not in lines[0] or fields.get('sec-websocket-accept', '').strip() != expected:
                raise OSError('WebSocket upgrade rejected')
        except BaseException:
            self.close()
            raise

    def send(self, payload, opcode=2):
        mask = os.urandom(4)
        size = len(payload)
        head = bytes((0x80|opcode, 0x80|size)) if size < 126 else (bytes((0x80|opcode, 0x80|126))+struct.pack('>H', size) if size < 65536 else bytes((0x80|opcode, 0x80|127))+struct.pack('>Q', size))
        encoded = bytearray(payload)
        for i in range(4):
            encoded[i::4] = encoded[i::4].translate(_XOR_TABLES[mask[i]])
        self.socket.sendall(head+mask+encoded)

    def receive(self, timeout=.01):
        if select.select([self.socket], [], [], timeout)[0]:
            data = self.socket.recv(65536)
            if not data:
                raise OSError('WebSocket closed')
            self.buffer.extend(data)
        messages = []
        while len(self.buffer) >= 2:
            b0, b1 = self.buffer[:2]
            opcode, size, offset = b0&15, b1&127, 2
            if b0 & 0x70 or b1 & 0x80:
                raise ValueError('unsupported WebSocket frame')
            if size in (126, 127):
                count = 2 if size == 126 else 8
                if len(self.buffer) < offset+count:
                    break
                size = int.from_bytes(self.buffer[offset:offset+count], 'big')
                offset += count
            if size > MAX_MESSAGE:
                raise ValueError('WebSocket message too large')
            if len(self.buffer) < offset+size:
                break
            payload = bytes(self.buffer[offset:offset+size])
            del self.buffer[:offset+size]
            if opcode == 8:
                raise OSError('WebSocket close')
            if opcode == 9:
                self.send(payload, 10)
                continue
            if opcode == 10:
                continue
            if opcode in (1, 2):
                if self.fragment_opcode is not None:
                    raise ValueError('interleaved WebSocket message')
                self.fragment_opcode = opcode
            elif opcode != 0 or self.fragment_opcode is None:
                raise ValueError('invalid continuation')
            self.fragments.extend(payload)
            if len(self.fragments) > MAX_MESSAGE:
                raise ValueError('WebSocket fragments too large')
            if b0 & 0x80:
                if self.fragment_opcode == 2:
                    messages.append(bytes(self.fragments))
                self.fragments.clear()
                self.fragment_opcode = None
        return messages

    def close(self):
        self.socket.close()


class MaixVisionStream:
    def __init__(self, cfg, width, height, clock=None):
        self.cfg, self.width, self.height = cfg, int(width), int(height)
        self.clock = clock if clock is not None else time
        self.process = self.mapping = self.file = None
        self.sequence = self.dropped = 0
        self._metrics_at = self.clock.perf_counter()
        self._sent_last = 0
        self._metrics_cache = dict(sent=0,fps=0.,encode_ms=0.,dropped=0)
        self.enabled = False
        if fcntl is None:
            print('[stream] POSIX flock unavailable; local display only')
            return
        try:
            self.file = tempfile.TemporaryFile()
            size = HEADER+self.width*self.height*3
            self.file.truncate(size)
            self.mapping = mmap.mmap(self.file.fileno(), size)
            # __source__ is supplied by build_single for virtual modules.
            source = getattr(sys.modules.get(__name__), '__source__', None)
            if source is None:
                with open(__file__, encoding='utf-8') as handle:
                    source = handle.read()
            command = source+'\n_child(int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), sys.argv[4], int(sys.argv[5]), int(sys.argv[6]), int(sys.argv[7]), float(sys.argv[8]), float(sys.argv[9]))\n'
            self.process = subprocess.Popen([sys.executable, '-c', command, str(self.file.fileno()), str(self.width), str(self.height),
                getattr(cfg, 'SHOW_STREAM_HOST', '127.0.0.1'), str(getattr(cfg, 'SHOW_STREAM_PORT', 7899)),
                str(getattr(cfg, 'SHOW_STREAM_WIDTH', 480)), str(getattr(cfg, 'SHOW_JPEG_QUALITY', 70)),
                str(getattr(cfg, 'SHOW_STREAM_RETRY_S', 2.)), str(getattr(cfg, 'SHOW_STREAM_RETRY_MAX_S', 15.))],
                pass_fds=(self.file.fileno(),))
            self.enabled = True
        except Exception as exc:
            print('[stream] disabled: %s' % exc)
            self.close()

    def submit(self, canvas):
        if not self.enabled or self.process.poll() is not None:
            return False
        if canvas.shape != (self.height, self.width, 3) or str(canvas.dtype) != 'uint8':
            raise ValueError('stream frame shape/dtype mismatch')
        try:
            fcntl.flock(self.file.fileno(), fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            self.dropped += 1
            return False
        try:
            self.sequence += 1
            self.mapping[HEADER:] = canvas.tobytes()
            struct.pack_into('<QII', self.mapping, 0, self.sequence, self.width, self.height)
        finally:
            fcntl.flock(self.file.fileno(), fcntl.LOCK_UN)
        return True

    def close(self):
        self.enabled = False
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1.)
            self.process = None
        if self.mapping is not None:
            self.mapping.close()
            self.mapping = None
        if self.file is not None:
            self.file.close()
            self.file = None

    def metrics(self):
        """实际发送成功计数（不把投递到mmap的帧当作已图传）。"""
        if not self.enabled:
            return dict(self._metrics_cache)
        now = self.clock.perf_counter()
        try:
            fcntl.flock(self.file.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            return dict(self._metrics_cache)
        try:
            sent, sent_at, encode_ms = struct.unpack_from('<Qdd',self.mapping,32)
        finally:
            fcntl.flock(self.file.fileno(),fcntl.LOCK_UN)
        elapsed = now-self._metrics_at
        if elapsed >= .1:
            self._metrics_cache = dict(sent=sent,fps=(sent-self._sent_last)/elapsed,
                                       encode_ms=encode_ms,dropped=self.dropped)
            self._metrics_at,self._sent_last = now,sent
        return dict(self._metrics_cache)


def _child(inherited_fd, width, height, host, port, stream_width, quality, retry, retry_max):
    import cv2
    import numpy as np
    cv2.setNumThreads(1)
    try:
        os.nice(5)  # CPU饱和时优先让识别和采图运行。
    except OSError:
        pass
    fd = os.open('/proc/self/fd/%d' % inherited_fd, os.O_RDWR)
    os.close(inherited_fd)
    memory = mmap.mmap(fd, HEADER+width*height*3)
    last = sent = 0
    delay = retry
    while True:
        client = None
        try:
            client = WebSocketClient(host, port)
            client.send(packet(1, b'code'))
            accepted, fmt, deadline = False, 1, time.monotonic()+10
            while True:
                for message in client.receive(.01):
                    ident, payload = unpack_packet(message)
                    if ident == 2:
                        if payload != b'\x01':
                            raise OSError('MaixVision registration rejected')
                        accepted, delay = True, retry
                    elif ident == 14 and len(payload) == 1:
                        value = payload[0]
                        if value <= 2:
                            fmt = value
                        client.send(packet(15, bytes((int(value <= 2), value))))
                    elif ident == 21 and len(payload) == 1:
                        quality = max(1, min(100, payload[0]))
                        client.send(packet(22, bytes((1, quality))))
                if not accepted:
                    if time.monotonic() > deadline:
                        raise OSError('MaixVision registration timeout')
                    continue
                if fmt == 0:
                    continue
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                try:
                    sequence, w, h = struct.unpack_from('<QII', memory, 0)
                    raw = bytes(memory[HEADER:]) if sequence != last and sequence and (w,h)==(width,height) else None
                finally:
                    fcntl.flock(fd, fcntl.LOCK_UN)
                if raw is None:
                    continue
                last = sequence
                encoding_started = time.monotonic()
                frame = np.frombuffer(raw, np.uint8).reshape(height, width, 3)
                if 0 < stream_width < width:
                    frame = cv2.resize(frame, (stream_width, max(1, round(height*stream_width/width))), interpolation=cv2.INTER_AREA)
                ok, encoded = cv2.imencode('.jpg' if fmt == 1 else '.png', frame,
                                          [cv2.IMWRITE_JPEG_QUALITY, quality] if fmt == 1 else [])
                if ok:
                    encode_ms = (time.monotonic()-encoding_started)*1000
                    client.send(packet(6, bytes((fmt,))+encoded.tobytes()))
                    sent += 1
                    try:
                        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    except BlockingIOError:
                        continue
                    try:
                        struct.pack_into('<Qdd',memory,32,sent,time.monotonic(),encode_ms)
                    finally:
                        fcntl.flock(fd,fcntl.LOCK_UN)
        except (OSError, ValueError) as exc:
            print('[stream] reconnect: %s' % exc, flush=True)
        finally:
            if client is not None:
                client.close()
        time.sleep(delay)
        delay = min(retry_max, max(.05, delay*2))
'''

# ===== vision.circle  (vision/circle.py) =====
_MOD_SRC['vision.circle'] = r'''
"""Q6 纸面坐标、单圈轨迹和双弯校时。无串口、无显示依赖。"""
import math


def paper_offset(frame):
    """逆投影参考点，返回相对靶心的有符号毫米坐标。"""
    matrix = frame.get('rect_to_image')
    dims = frame.get('plane_size_mm')
    if matrix is None or dims is None or 'laser_u' not in frame or 'laser_v' not in frame:
        return None
    u, v = frame['laser_u'], frame['laser_v']
    (a, b, c), (d, e, f), (g, h, i) = matrix.tolist()
    a, b, c = a-u*g, b-u*h, u*i-c
    d, e, f = d-v*g, e-v*h, v*i-f
    det = a*e - b*d
    if abs(det) < 1e-9:
        return None
    x, y = (c*e-b*f)/det-dims[0]/2, (a*f-c*d)/det-dims[1]/2
    if math.isfinite(x) and math.isfinite(y):
        return x, y


class Circle:
    """顺时针单圈，首次 RUN 前固定在起点，结束后不回绕。"""

    def __init__(self, cfg, baseline_ms=None, lead=0.):
        self.cfg = cfg
        self.radius = cfg.CIRCLE_RADIUS_MM
        self.period = baseline_ms/1000. if baseline_ms else cfg.CIRCLE_TIME_S
        if not (0 <= lead < self.period and math.isfinite(self.period)
                and 0 < cfg.CIRCLE_ALIGN_MM < self.radius < cfg.TARGET_SHORT_MM/2
                and 0 < cfg.CIRCLE_RATE_LIMIT < 1 and cfg.CIRCLE_RAMP_S > 0
                and cfg.CIRCLE_ALIGN_FRAMES >= 1):
            raise ValueError('invalid Q6 timing or geometry')
        self.lead = lead
        self.nominal = 360. / (self.period-lead)
        self.start = None
        self.anchor = self.phase = self.ramp = 0.
        self.rate = self.goal = self.nominal
        self.index = self.aligned = 0
        self.axis = (1., 0.)
        self.width = None
        self.last_valid = self.previous = self.measured = None

    def begin(self, now):
        if self.start is None:
            self.start = self.anchor = self.last_valid = now
            print('[circle] start period=%.3fs' % self.period)

    def sample(self, now):
        if self.start is None:
            return 0., 0.
        elapsed = max(0., now-self.anchor)
        # 对线性变速段积分。漏帧不拖慢画圆，切换预测不改变当前相位。
        t = min(elapsed, self.ramp)
        speed = self.rate + (self.goal-self.rate)*t/self.ramp if self.ramp else self.goal
        angle = self.phase + (self.rate+speed)*t*.5 + (elapsed-t)*self.goal
        return min(360., angle), speed

    def correct(self, now, timing):
        if self.start is None or timing.finish_ms is not None:
            return
        index = max(timing.exits, default=0)
        if not self.index < index <= 2:
            return
        self.index = index
        prediction = timing.predict_finish_ms(1)
        if not prediction:
            return
        left = prediction/1000. - (now-self.start) - self.lead
        phase, rate = self.sample(now)
        limit = self.cfg.CIRCLE_RATE_LIMIT
        if left <= 0 or phase >= 360 or abs(prediction/1000./self.period-1) > limit:
            return
        ramp = min(self.cfg.CIRCLE_RAMP_S, left*.5)
        goal = (360.-phase-rate*ramp*.5)/(left-ramp*.5)
        self.goal = max(self.nominal*(1-limit), min(self.nominal*(1+limit), goal))
        self.phase, self.rate, self.anchor, self.ramp = phase, rate, now, ramp
        print('[circle] C%d phase=%.1f rate=%.2f predicted_ms=%d' %
              (index, phase, self.goal, prediction))

    def _orientation(self, rows, w, h):
        # 取中心处两条投影轴的方向。角点循环换序时选择最接近上帧正轴的方向。
        (a, b, c), (d, e, f), (g, k, i) = rows
        u, v, z = a*w+b*h+2*c, d*w+e*h+2*f, g*w+k*h+2*i
        ex, ey = a*z-g*u, d*z-g*v
        fx, fy = b*z-k*u, e*z-k*v
        det = ex*fy-ey*fx
        if not math.isfinite(det) or det <= 1e-10:
            return None
        best = -1.
        for j, (x, y) in enumerate(((ex, ey), (fx, fy), (-ex, -ey), (-fx, -fy))):
            length = math.hypot(x, y)
            score = (self.axis[0]*x+self.axis[1]*y)/length
            if score > best:
                best, direction, quarter = score, (x/length, y/length), j
        width = h if quarter % 2 else w
        if best < .65 or (self.width is not None and width != self.width):
            return None
        self.axis, self.width = direction, width
        return quarter * math.pi / 2

    def target(self, frame, now):
        """只改控制偏差，保留检测器的中心和四角。无可信投影时禁止退回追中心。"""
        angle, _ = self.sample(now)
        frame.update(circle_deg=angle, circle_radius=self.radius, circle_ready=False)
        valid = frame.get('valid') and frame.get('aim_valid') and not frame.get('hold')
        frame['aim_valid'] = False
        point = frame.get('paper_xy') if valid else None
        if valid and point is None:
            point = paper_offset(frame)
        if point is None:
            self.aligned = 0
            return
        w, h = frame['plane_size_mm']
        rows = frame['rect_to_image'].tolist()
        offset = self._orientation(rows, w, h)
        if offset is None:
            self.aligned = 0
            return
        theta = math.radians(angle) + offset
        tx, ty = self.radius*math.cos(theta), self.radius*math.sin(theta)
        x, y = tx+w/2, ty+h/2
        (a, b, c), (d, e, f), (g, k, i) = rows
        z = g*x+k*y+i
        if abs(z) < 1e-9:
            self.aligned = 0
            return
        u, v = (a*x+b*y+c)/z, (d*x+e*y+f)/z
        if not math.isfinite(u) or not math.isfinite(v):
            self.aligned = 0
            return
        px, py = point
        radius = math.hypot(px, py)
        error = math.hypot(tx-px, ty-py)
        stamp = frame['captured_at']
        if self.last_valid is not None and stamp-self.last_valid > self.cfg.RESULT_MAX_AGE_S:
            self.aligned = 0
        self.last_valid = stamp
        self.aligned = self.aligned+1 if error <= self.cfg.CIRCLE_ALIGN_MM else 0
        frame.update(aim_valid=True, circle_uv=(u, v), dx=u-frame['laser_u'], dy=v-frame['laser_v'],
                     ref_mm=radius, circle_error=abs(radius-self.radius), point_error=error,
                     circle_ready=self.aligned >= self.cfg.CIRCLE_ALIGN_FRAMES)
        if self.start is not None and stamp >= self.start and radius > self.radius/2:
            # 参考点方位展开，保留少画和多画；fixed 模式只能估算。
            bearing = math.degrees(math.atan2(py, px)-offset)
            delta = (bearing-(self.previous or 0.)+180.) % 360.-180.
            self.measured = (self.measured or 0.) + delta
            self.previous = bearing
            frame['circle_est'] = self.measured
'''

# ===== vision.chassis  (vision/chassis.py) =====
_MOD_SRC['vision.chassis'] = r'''
"""MaixCAM2 U2 ↔ MSPM0 UART1. Only the vision worker owns this port."""
import os

BENDS_PER_LAP = 2


class RunTiming:
    """MSP timestamps since the first start-line detection. Only single-lap runs use the optional baseline."""
    def __init__(self, baseline=None):
        self.exits = {}
        self.finish_ms = None
        self.baseline = baseline

    def record(self, index, exit_ms, finish_ms):
        # A finish remains valid even when no bend was observed.
        if finish_ms and self.finish_ms is None:
            self.finish_ms = finish_ms
        fresh = (1 <= index <= 5 * BENDS_PER_LAP and
                 index > max(self.exits, default=0) and
                 exit_ms > max(self.exits.values(), default=0))
        if fresh:
            self.exits[index] = exit_ms
            print('[car] C%d exit_ms=%d' % (index, exit_ms))
        if finish_ms:
            print('[car] exits_ms=%s finish_ms=%d' % (self.exits, finish_ms))
        return fresh

    def predict_finish_ms(self, laps):
        """Scale the untravelled portion by the observed/reference elapsed ratio."""
        if self.finish_ms is not None:
            return self.finish_ms
        ref = self.baseline
        if laps != 1 or not isinstance(ref, (tuple, list)) or len(ref) != 3:
            return None
        if not all(isinstance(x, int) for x in ref) or not 0 < ref[0] < ref[1] <= ref[2]:
            return None
        index = max(self.exits, default=0)
        if index > BENDS_PER_LAP:
            return None
        if not index:
            return ref[2]
        elapsed = self.exits[index]
        return round(elapsed * ref[2] / ref[index-1])


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


def frame(session, op, arg=0):
    body = bytes((0xA5, session & 255, session >> 8, ord(op), arg))
    return body + bytes((crc8(body),))


class Chassis:
    def __init__(self, cfg, port):
        self.cfg, self.port = cfg, port
        self.session = int.from_bytes(os.urandom(2), 'little')
        self.rx = bytearray()
        self.task = self.phase = self.message = ''
        self.laps = self.completed = 0
        if port is None:
            self.message = 'CAR UART ERR'

    @classmethod
    def open(cls, cfg):
        from maix import pinmap, uart
        if cfg.CHASSIS_DEV in (cfg.YAW_DEV, cfg.PITCH_DEV):
            raise ValueError('chassis UART overlaps gimbal')
        for pin, func in cfg.CHASSIS_PINS.items():
            result = pinmap.set_pin_function(pin, func)
            if getattr(result, 'value', result) not in (0, None):
                raise IOError('pinmap %s %s: %s' % (pin, func, result))
        port = uart.UART(cfg.CHASSIS_DEV, 115200)
        print('[car] %s 115200 8N1' % cfg.CHASSIS_DEV)
        return cls(cfg, port)

    def _send(self, op, arg=0):
        if self.port is None:
            raise IOError('U2 unavailable')
        data = frame(self.session, op, arg)
        n = self.port.write(data)
        if n is not None and n != len(data):
            raise IOError('short write: %s' % n)

    def stop(self, reason=''):
        name = self.task
        self.task = self.phase = ''
        try:
            self._send('S')
        except Exception as exc:
            print('[car] stop failed: %s' % exc)
            reason = 'UART ERR'
        self.message = ('%s %s' % (name, reason)).strip() if reason else ''
        if self.message:
            print('[car] ' + self.message)

    def close(self):
        self.stop()
        if self.port is not None:
            self.port.close()

    def select(self, task, now, pressed_at=None):
        self.session = self.session % 65535 + 1
        self.rx.clear()
        self.task, self.phase, self.message = task, 'PREP', ''
        self.laps = self.completed = 0
        self.started = now if pressed_at is None else pressed_at
        self.sent = self.received = now
        self.last_valid = None
        self.timing = RunTiming(getattr(self.cfg, 'CHASSIS_TIMING_MS', None))
        try:
            # MSPM0 仅接受 1..5，Q6 和 Q4 共用同一条单圈路线。
            self._send('P', 4 if task == 'Q6' else int(task[1]))
        except Exception as exc:
            print('[car] prepare failed: %s' % exc)
            self.stop('UART ERR')

    def _responses(self):
        n = self.port.available(0)
        if n < 0:
            raise IOError('UART read failed')
        if n > 0:
            self.rx.extend(self.port.read(min(128, n), timeout=0) or b'')
        while self.rx:
            if self.rx[0] not in (0xA5, 0x5A):
                del self.rx[0]
                continue
            size = 11 if self.rx[0] == 0x5A else 6
            if len(self.rx) < size:
                break
            if crc8(self.rx[:size-1]) != self.rx[size-1]:
                del self.rx[0]
                continue
            packet = self.rx[:size]
            del self.rx[:size]
            if (packet[1] | (packet[2] << 8)) != self.session:
                continue
            if size == 11:
                if self.phase in ('START', 'MARK', 'RUN'):
                    fresh = self.timing.record(packet[3], int.from_bytes(packet[4:7], 'little'),
                                               int.from_bytes(packet[7:10], 'little'))
                    if fresh and not self.timing.finish_ms:
                        prediction = self.timing.predict_finish_ms(self.laps)
                        if prediction:
                            print('[car] C%d predicted_finish_ms=%d' % (packet[3], prediction))
                continue  # Timing data alone cannot renew the status watchdog.
            yield chr(packet[3]), packet[4]

    def poll(self, now, result, found):
        """Return a terminal reason. A heartbeat can never initiate motion."""
        try:
            return self._poll(now, result, found)
        except Exception as exc:
            print('[car] UART error: %s' % exc)
            return 'UART ERR'

    def _poll(self, now, result, found):
        if now - self.received >= .5:
            return 'NO ACK'
        for op, value in self._responses():
            if op == 'F':
                return 'NO MARK' if value == 8 else 'FAULT %d' % value
            if op == 'B':
                return 'NOT READY'
            if op == 'A' and self.phase in ('PREP', 'WAIT'):
                self.phase, self.laps = 'WAIT', value
            elif op in ('W', 'R', 'D') and self.phase in ('START', 'MARK', 'RUN'):
                laps = value >> 5 if op == 'R' else value
                if not 1 <= laps <= 5 or laps != self.laps:
                    return 'BAD LAPS'
                if op == 'W':
                    if self.phase == 'RUN':
                        return 'STOPPED'
                    self.phase = 'MARK'
                elif op == 'R':
                    completed = value & 31
                    if not self.completed <= completed < laps:
                        return 'BAD COURSE'
                    self.phase, self.completed = 'RUN', completed
                else:
                    self.completed = laps
                    if self.timing.finish_ms is not None:
                        return 'DONE N%d %.2fs' % (laps, self.timing.finish_ms / 1000.)
                    return 'DONE N%d' % laps
            else:
                return 'STOPPED'
            self.received = now

        moving = self.task in ('Q4', 'Q5', 'Q6')
        valid = (moving and found and result and result.get('aim_valid')
                 and result.get('valid') and not result.get('hold')
                 and result['captured_at'] >= self.started)
        if valid:
            self.last_valid = result['captured_at']
        if moving and self.phase in ('START', 'MARK', 'RUN'):
            if now - self.last_valid >= self.cfg.CHASSIS_LOST_S:
                return 'LOST'
        if moving and self.phase in ('PREP', 'WAIT') and now - self.started >= self.cfg.CHASSIS_WAIT_S:
            return 'ALIGN TIMEOUT'
        aligned = valid and (result.get('circle_ready', False) if self.task == 'Q6' else
                             result.get('ref_mm') is not None and result['ref_mm'] <= 20)
        if self.phase == 'WAIT' and (self.task == 'Q1' or aligned):
            self._send('G', self.cfg.CHASSIS_Q1_LAPS if self.task == 'Q1' else 0)
            if self.task == 'Q1':
                self.laps = self.cfg.CHASSIS_Q1_LAPS or self.laps
            else:
                self.laps = 2 if self.task == 'Q5' else 1
            self.phase, self.sent = 'START', now
        elif now - self.sent >= .10:
            self._send('H')
            self.sent = now
        return None

    def status(self):
        if self.phase == 'RUN':
            return '%s RUN LAP %d/%d' % (self.task, self.completed, self.laps)
        if self.phase == 'MARK':
            return self.task + ' WAIT LINE'
        if self.phase == 'WAIT' and self.task in ('Q4', 'Q5', 'Q6'):
            return self.task + ' ALIGN'
        return self.task + ' ' + self.phase
'''

# ===== vision.zdt  (vision/zdt.py) =====
_MOD_SRC['vision.zdt'] = r'''
"""张大头（ZDT）Emm_V5.0 闭环步进驱动器 —— 设备驱动层。

本文件是**唯一**知道"电机怎么说话"的地方：协议帧怎么拼、总线怎么开、
返回帧怎么切、ACK/E2 怎么统计、运动时间怎么估。上层（云台决策、识别追踪）
只调用 ``StepperLink.enable()`` / ``move()`` / ``speed()`` / ``stop()`` / ``poll()``，
不关心字节序、校验字节和串口设备名。

**总线是"多机共线"的一条**：两台驱动器并联在同一路 UART（同一条 TX/RX），
靠**帧头的 1 字节地址**区分归属——发令时按轴填地址，收帧时按地址把帧分回各轴。
所以"哪台电机"由 ``ADDR_*`` 决定，与"哪条线"无关；两条 ``*_DEV`` 写成同一个
设备路径就是共用总线（见 :func:`bus_plan`）。

**为什么单独成文件**：驱动是"设备方言"，和画图、显示、日志没有关系。原先两者
合在 ``output.py`` 里，改一个显示配色要翻电机协议，改协议又怕碰坏显示。分开之后
驱动可以单独回归（``tools/test_gimbal_actions.py`` 用假链路跑动作时序）。

层次位置：在 ``algo`` 之上、``output`` 之下。

    依赖方向：poll ← algo ← zdt ← output ← logic

本文件**不 import** 任何其它 vision 模块，也不在顶层 import maix
（``StepperLink`` 构造时才按需 import uart/pinmap），所以 PC 上能直接导入。

帧格式（Emm_V5.0，手册 p.36-38）::

    | addr | func | data ... | 0x6B |

    F3 使能    AB + 使能位 + 同步位
    FD 位置    方向 + 转速(2B) + 加减速档 + 脉冲数(4B) + 绝对/相对 + 同步位
    FE 立即停  98 + 同步位
    F6 速度    方向 + 转速(2B) + 加减速档 + 同步位

⚠ 驱动器菜单三项必须先改：``P_Serial → UART_FUN``（出厂 ``RxTx_OFF``，不改则串口
完全不响应）、``Checksum = 0x6B``、两轴 ``ID_Addr`` **必须不同**（本项目 yaw=2、
pitch=1）。写串口不校验对端是否存在，这几项没配好时代码这边**看不出任何异常**，
只是电机不动；而两条不同轴的地址撞在一起时，一条指令会同时驱动两台电机——
:func:`bus_plan` 会把这种总线标成 ``conflict`` 并拒绝打开。
"""
import math
import time

__all__ = ["CR", "STATUS_OK", "STATUS_E2",
           "cmd_enable", "cmd_speed", "cmd_position", "cmd_stop_now",
           "frame_status", "estimate_move_seconds", "speed_profile",
           "bus_plan", "StepperLink"]

# ZDT Emm_V5.0 帧头校验字节与状态码（手册 p.36-38）
CR = 0x6B
STATUS_OK = 0x02
STATUS_E2 = 0xE2        # 未使能 / 堵转类故障


def _frame(addr, func, data=()):
    return bytes([int(addr) & 0xFF, int(func) & 0xFF] +
                 [int(x) & 0xFF for x in data] + [CR])


def cmd_enable(addr, enable=True, sync=False):
    return _frame(addr, 0xF3, (0xAB, 1 if enable else 0, 1 if sync else 0))


def cmd_speed(addr, ccw, rpm, acc=0, sync=False):
    rpm = max(0, min(5000, int(rpm)))
    return _frame(addr, 0xF6, (1 if ccw else 0, rpm >> 8, rpm,
                               int(acc), 1 if sync else 0))


def cmd_position(addr, ccw, rpm, pulses, acc=0, absolute=False, sync=False):
    rpm = max(0, min(5000, int(rpm)))
    pulses = max(0, min(0xFFFFFFFF, int(abs(pulses))))
    return _frame(addr, 0xFD, (
        1 if ccw else 0, rpm >> 8, rpm, int(acc),
        pulses >> 24, pulses >> 16, pulses >> 8, pulses,
        1 if absolute else 0, 1 if sync else 0))


def cmd_stop_now(addr, sync=False):
    return _frame(addr, 0xFE, (0x98, 1 if sync else 0))


def frame_status(frame):
    """返回帧第 3 字节 = 命令状态；帧太短返回 None。"""
    return int(frame[2]) if frame is not None and len(frame) >= 3 else None


def estimate_move_seconds(pulses, rpm, acc=0, pulses_per_rev=3200):
    """ZDT 的梯形/三角速度模型：估算走完指定脉冲需要多久（秒）。"""
    values = tuple(map(float, (pulses, rpm, acc, pulses_per_rev)))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("non-finite motion parameters")
    pulses, rpm, acc, ppr = values
    if ppr <= 0 or rpm <= 0 or not 0 <= acc <= 255:
        raise ValueError("invalid motion parameters")
    pulses, rpm = abs(pulses), min(5000., rpm)
    speed = rpm*ppr/60
    if acc == 0:
        return pulses/speed
    ramp = (256-acc)*50e-6
    acceleration = ppr/(60*ramp)
    ramp_seconds = rpm*ramp
    ramp_distance = speed*ramp_seconds
    if pulses <= ramp_distance:
        return 2*math.sqrt(pulses/acceleration)
    return 2*ramp_seconds+(pulses-ramp_distance)/speed


# 驱动器低速不启动的实测下限（假设值，待本轮验证）：20rpm ≈ 120°/s。
# 低于它时驱动器可能接收指令但不出力，表现为"指令发了、轴不动"。
MIN_RPM = 20


def speed_profile(deg_s, ramp_s):
    """把"电机轴角速度 + 起停斜坡时间"换算成驱动器要的 (rpm, acc)。

    ZDT 的 acc 不是物理加速度，而是 0~255 的档位：0 = 瞬时启停，255 = 最缓。
    手册的斜坡模型是 ``t_ramp = rpm × (256 - acc) × 50µs``，这里反解 acc。

    ⚠ 低转速时斜坡时间有上限（rpm 越小，能拉出的斜坡越短）：算出来 acc < 1
    就取 1（最缓档），此时实际斜坡是 ``rpm × 255 × 50µs``，比要求短。
    这不是 bug，是驱动器本身的量化；想要更长的软启动只能提高目标转速。
    """
    deg_s = max(0.0, float(deg_s))
    rpm = int(round(deg_s * 60.0 / 360.0))
    rpm = max(MIN_RPM, min(5000, rpm))
    ramp_s = max(0.0, float(ramp_s))
    if ramp_s <= 0:
        return rpm, 0                     # 0 = 不加速（瞬时启停），仅调试用
    acc = int(round(256.0 - ramp_s / (rpm * 50e-6)))
    return rpm, max(1, min(255, acc))


def _readback_pin(pinmap, pin):
    """回读引脚当前实际功能（"某轴不通"的第一手证据）。失败返回 '?'。"""
    try:
        return pinmap.get_pin_function(pin)
    except Exception:
        return "?"


def _axis_devices(cfg):
    return {"yaw": (getattr(cfg, "YAW_DEV", "/dev/ttyS0"),
                    getattr(cfg, "YAW_BAUD", 115200)),
            "pitch": (getattr(cfg, "PITCH_DEV", "/dev/ttyS0"),
                      getattr(cfg, "PITCH_BAUD", 115200))}


def _axis_addrs(cfg):
    return {"yaw": int(getattr(cfg, "ADDR_YAW", 2)),
            "pitch": int(getattr(cfg, "ADDR_PITCH", 1))}


def bus_plan(cfg):
    """把两轴的 (设备 / 引脚 / 地址) 归并成**物理总线清单**。

    ``*_DEV`` 相同 = 同一条总线：只开一个 UART 实例、共用一份 RX 缓冲，
    收到的帧按帧头地址分回各轴。返回每项::

        {"dev", "baud", "pins", "axes", "addrs", "by_addr", "conflict"}

    ``conflict`` 为真表示**同一条总线上两轴地址相同**——此时一条指令会同时驱动
    两台电机（云台会自己打自己），所以这类总线必须拒绝打开。
    纯函数、不碰硬件，可在 PC 上直接单测。
    """
    plan, index = [], {}
    for axis in ("yaw", "pitch"):
        dev, baud = _axis_devices(cfg)[axis]
        key = str(dev)
        entry = index.get(key)
        if entry is None:
            entry = index[key] = {"dev": dev, "baud": baud, "pins": {},
                                  "axes": [], "addrs": {}, "by_addr": {},
                                  "conflict": False}
            plan.append(entry)
        pins = getattr(cfg, "YAW_PINS" if axis == "yaw" else "PITCH_PINS", None) or {}
        entry["pins"].update(pins)          # 同总线两轴引脚一致，重复设置无害
        entry["axes"].append(axis)
        entry["addrs"][axis] = _axis_addrs(cfg)[axis]
    for entry in plan:
        addrs = list(entry["addrs"].values())
        entry["conflict"] = len(set(addrs)) != len(addrs)
        entry["by_addr"] = {addr: axis for axis, addr in entry["addrs"].items()}
    return plan


class StepperLink:
    """多机共线的一条（或按需两条）UART 总线；任一总线打开失败不会阻塞另一条。

    对外只暴露五个动作：``enable(axis=None)`` / ``move(axis, ccw, pulses, rpm, acc)`` /
    ``speed(...)`` / ``stop(axis=None)`` / ``poll(now)``，外加 ``stats()`` / ``close()``。
    上层不需要知道帧长什么样、更不需要知道两台电机是同一条线还是两条线。

    内部两层视图：``_buses`` 是**物理**总线（一个 UART 实例一项，可挂多台），
    ``_ports`` 是**按轴**的 UART 视图（同总线时两轴指向同一个实例）。
    所以"两轴并到 U0"只需把两个 ``*_DEV`` 写成同一个值，上层代码零改动。
    """

    def __init__(self, cfg, clock=None):
        self._clock = clock if clock is not None else time
        self.cfg = cfg
        self._buses = []
        self._ports = {}
        self._stats = {"tx": 0, "rx": 0, "ok": 0, "e2": 0, "err": 0,
                       "timeout": 0, "yaw": True, "pitch": True}
        self._last_status = {"yaw": None, "pitch": None}
        self._last_cmd = {"yaw": 0.0, "pitch": 0.0}
        self._last_ack = {"yaw": 0.0, "pitch": 0.0}
        self._pending_ack_since = {"yaw": None, "pitch": None}
        # ★ ACK 看门狗必须**按轴独立武装**（板端实锤）：
        #   原先用全局 `_stats["ok"] > 0` 武装，只要 yaw 会回帧，pitch 就被一并
        #   要求回帧；而 pitch 的驱动器 Response=None（或未接线/ID 不符）时永远
        #   不回帧 → 累计 20 次超时 → `FAULT: link:ack_timeout:pitch`，整机锁死，
        #   连一条运动指令都发不出去。从未回过帧的轴不应据此判障。
        self._ack_seen = {"yaw": False, "pitch": False}
        self._no_ack_warned = {"yaw": False, "pitch": False}
        self._timeout_count = {"yaw": 0, "pitch": 0}
        self._e2_times = []
        self.fault_reason = None
        try:
            from maix import uart, pinmap
        except Exception as exc:
            self._stats["err"] += 1
            self._stats["yaw"] = self._stats["pitch"] = False
            print("[gimbal] maix uart/pinmap 不可用，双轴链路关闭: %s" % exc)
            return
        # ★ 轴映射定案（AGENTS.md §2）：两轴并联在 UART0/A28A29/ttyS0，
        #   靠帧头地址区分（yaw=1、pitch=2）。总线必须显式 pinmap（U0 走空表会静默不通），
        #   ID 跟着"电机"走，不跟着端口。
        strict = bool(getattr(cfg, "PINMAP_STRICT", False))
        flush_rx = bool(getattr(cfg, "FLUSH_RX_ON_START", False))
        for entry in bus_plan(cfg):
            axes = entry["axes"]
            if entry["conflict"]:
                # 同一条线上两台电机同地址：每条指令会被两台同时执行（云台自打自）。
                # 宁可整条总线不打开、上电即 FAULT，也不下发会伤机械的模糊指令。
                self._stats["err"] += 1
                for axis in axes:
                    self._stats[axis] = False
                self.fault_reason = self.fault_reason or "addr_conflict"
                print("[gimbal] ERROR %s 上 %s 的 ID_Addr 相同（%s）：一条指令会同时驱动"
                      "两台电机，已拒绝打开这条总线。请先在驱动器菜单把两轴地址改成不同值"
                      "（本项目 yaw=2 / pitch=1）。" %
                      (entry["dev"], "/".join(axes),
                       ", ".join("%s=%d" % kv for kv in sorted(entry["addrs"].items()))))
                continue
            try:
                for pin, func in entry["pins"].items():
                    try:
                        result = pinmap.set_pin_function(pin, func)
                        failed = (result is not None and hasattr(result, "value")
                                  and result.value != 0)
                    except Exception as exc:              # 无该引脚 / 固件不支持
                        result, failed = exc, True
                    if failed:
                        message = "pinmap %s=%s failed: %s" % (pin, func, result)
                        if strict:
                            raise RuntimeError(message)
                        # 非严格模式：只告警，仍尝试打开 UART —— 否则真故障会被藏成"打不开"。
                        print("[gimbal] WARN " + message)
                    else:
                        print("[gimbal] pinmap %s=%s ok (readback=%s)" %
                              (pin, func, _readback_pin(pinmap, pin)))
                bus = {"port": uart.UART(entry["dev"], entry["baud"]),
                       "axes": list(axes), "by_addr": dict(entry["by_addr"]),
                       "rx": bytearray()}
                self._buses.append(bus)
                for axis in axes:
                    self._ports[axis] = bus["port"]
                if flush_rx:
                    # U0 是系统日志口：开机先丢掉内核启动日志/终端回显等 RX 残留。
                    self._flush_bus(bus)
            except Exception as exc:
                for axis in axes:
                    self._stats[axis] = False
                self._stats["err"] += 1
                print("[gimbal] %s UART open failed: %s" % (entry["dev"], exc))

    # ------------------------------------------------------------- 发送
    def _flush_bus(self, bus):
        """清空该总线开机前的 RX 残留（U0=系统日志口，会混内核启动日志/终端回显）。"""
        try:
            available = int(bus["port"].available(0))
            if available > 0:
                bus["port"].read(min(available, int(getattr(self.cfg, "UART_RX_MAX_BYTES", 256))),
                                 timeout=0)
        except Exception:
            pass
        bus["rx"] = bytearray()

    def _flush_rx(self, axis):
        for bus in self._buses:
            if axis in bus["axes"]:
                self._flush_bus(bus)

    def _write(self, axis, payload, now=None):
        port = self._ports.get(axis)
        if port is None:
            return False
        try:
            n = port.write(payload)
            if n is not None and int(n) != len(payload):
                raise IOError("write returned %s" % n)
            self._stats["tx"] += 1
            self._last_cmd[axis] = self._clock.perf_counter() if now is None else float(now)
            pending = getattr(self, "_pending_ack_since", None)
            if pending is None:
                pending = self._pending_ack_since = {"yaw": None, "pitch": None}
            if pending[axis] is None:
                pending[axis] = self._last_cmd[axis]
            return True
        except Exception as exc:
            self._stats["err"] += 1
            print("[gimbal] %s TX failed: %s" % (axis, exc))
            return False

    def enable(self, axis=None, now=None):
        axes = ("yaw", "pitch") if axis is None else (axis,)
        ok = True
        for name in axes:
            ok = self._write(name, cmd_enable(self._addr(name)), now=now) and ok
        return ok

    def move(self, axis, ccw, pulses, rpm, acc=0, now=None):
        if axis not in ("yaw", "pitch"):
            raise ValueError("axis must be yaw or pitch")
        if int(pulses) <= 0:
            return False
        return self._write(axis, cmd_position(self._addr(axis), ccw, rpm, pulses, acc=acc),
                           now=now)

    def move_smooth(self, axis, ccw, pulses, deg_s, ramp_s=0.12, now=None):
        """按"角速度 + 起停斜坡"走一段相对位置，返回 ``(ok, rpm, acc)``。

        ``deg_s`` 是**电机轴**角速度（度/秒），不是输出轴；有减速比时传
        ``输出角速度 × 减速比``。驱动器自己按梯形曲线加速—匀速—减速，
        所以一条指令就是一次完整的平滑动作，不需要上层补小步。
        """
        rpm, acc = speed_profile(deg_s, ramp_s)
        ok = self.move(axis, ccw, pulses, rpm, acc, now=now)
        return ok, rpm, acc

    def speed(self, axis, ccw, rpm, acc=0, now=None):
        return self._write(axis, cmd_speed(self._addr(axis), ccw, rpm, acc=acc), now=now)

    def stop(self, axis=None, now=None):
        axes = ("yaw", "pitch") if axis is None else (axis,)
        ok = True
        for name in axes:
            ok = self._write(name, cmd_stop_now(self._addr(name)), now=now) and ok
        return ok

    def _addr(self, axis):
        return int(getattr(self.cfg, "ADDR_YAW" if axis == "yaw" else "ADDR_PITCH",
                           2 if axis == "yaw" else 1))

    # ------------------------------------------------------------- 接收
    def _drain(self):
        """非阻塞读走各总线现有字节，按**帧头地址**切出完整返回帧并归回所属轴。

        共线时两台驱动器都会回帧，字节流是交错的；归属只能靠每帧第 1 字节的
        地址。不属于本总线任何一轴的字节一律丢一字节重对齐（与单轴时的做法一致）。
        """
        frames = []
        limit = max(4, int(getattr(self.cfg, "UART_RX_BUFFER_MAX_BYTES", 1024)))
        for bus in self._buses:
            try:
                port = bus["port"]
                available = int(port.available(0))
                if available > 0:
                    data = port.read(min(available, int(getattr(self.cfg, "UART_RX_MAX_BYTES", 256))), timeout=0)
                    if data:
                        bus["rx"].extend(bytes(data))
                buf, by_addr = bus["rx"], bus["by_addr"]
                if len(buf) > limit:
                    del buf[:-limit]
                while len(buf) >= 4:
                    axis = by_addr.get(buf[0])
                    if axis is None:
                        del buf[0]
                        continue
                    end = buf.find(bytes([CR]), 1)
                    if end < 0:
                        break
                    if end < 3:
                        del buf[0]
                        continue
                    frames.append((axis, bytes(buf[:end + 1])))
                    del buf[:end + 1]
                    self._stats["rx"] += 1
            except Exception:
                self._stats["err"] += 1
        return frames

    def _ingest(self, frames, now):
        """解析返回帧：统计成功/E2、E2 自动补使能、E2 洪水与 ACK 超时判障。

        返回 dict(ok, e2, reenabled, fault, reason)。本方法不碰 MaixPy，可直接单测。
        """
        now = float(now)
        if not hasattr(self, "_pending_ack_since"):
            self._pending_ack_since = {"yaw": None, "pitch": None}
        if not hasattr(self, "_ack_seen"):
            # 兼容用 __new__ 构造的轻量实例（离线解析），与上面的 _pending 同口径。
            self._ack_seen = {"yaw": False, "pitch": False}
            self._no_ack_warned = {"yaw": False, "pitch": False}
        out = {"frames": list(frames), "ok": 0, "e2": 0,
               "reenabled": [], "fault": False, "reason": None}
        e2_axes = []
        for axis, frame in frames:
            status = frame_status(frame)
            self._last_status[axis] = status
            if status is None:
                continue
            # 凡是能解析出状态的帧都证明链路活着 -> 刷新该轴 ACK 时刻。
            self._last_ack[axis] = now
            self._ack_seen[axis] = True
            self._pending_ack_since[axis] = None
            self._timeout_count[axis] = 0
            if status == STATUS_OK:
                out["ok"] += 1
                self._stats["ok"] += 1
            elif status == STATUS_E2:
                out["e2"] += 1
                self._stats["e2"] += 1
                e2_axes.append(axis)
                self._e2_times.append(now)
        if not bool(getattr(self.cfg, "ENABLE_ACK_WATCHDOG", True)):
            return out
        if e2_axes and bool(getattr(self.cfg, "E2_REENABLE", True)):
            for axis in sorted(set(e2_axes)):
                if self.enable(axis, now=now):
                    out["reenabled"].append(axis)
        window = float(getattr(self.cfg, "E2_WINDOW_S", 2.0))
        self._e2_times = [t for t in self._e2_times if now - t <= window]
        limit = int(getattr(self.cfg, "E2_FAULT_COUNT", 10))
        if limit > 0 and len(self._e2_times) > limit:
            out["fault"] = True
            out["reason"] = "e2_flood(%d in %.1fs)" % (len(self._e2_times), window)
            self.fault_reason = out["reason"]
            return out
        # ACK 硬超时：**按轴独立**启用 —— 只有该轴自己回过确认帧
        # （Response=Receive/Reached/Both）才要求它继续回帧；从未回过帧的轴
        # （Response=None / 未接线 / ID 不符）只告警一次、不再据此判障，
        # 否则另一轴正常也会把整机拖进 FAULT。
        timeout_ms = float(getattr(self.cfg, "RX_TIMEOUT_MS", 0) or 0)
        if timeout_ms > 0:
            for axis in self._ports:
                if not self._ack_seen[axis]:
                    if (self._last_cmd[axis] > self._last_ack[axis]
                            and not self._no_ack_warned[axis]):
                        self._no_ack_warned[axis] = True
                        out["no_ack"] = axis
                        print("[gimbal] WARN %s 从未返回确认帧：驱动器 Response 可能不是 "
                              "Receive/Reached/Both；该轴 ACK 看门狗已停用（不影响发令，"
                              "但无法确认到位）" % axis)
                    self._timeout_count[axis] = 0
                    continue
                pending = self._pending_ack_since.get(axis)
                if pending is None and self._last_cmd[axis] > self._last_ack[axis]:
                    pending = self._last_cmd[axis]
                if pending is None or now - pending <= timeout_ms / 1000.0:
                    self._timeout_count[axis] = 0
                    continue
                if self._last_ack[axis] >= self._last_cmd[axis]:
                    self._timeout_count[axis] = 0
                    continue
                self._timeout_count[axis] += 1
                self._stats["timeout"] += 1
                if self._timeout_count[axis] > int(getattr(self.cfg, "RX_TIMEOUT_LIMIT", 20)):
                    out["fault"] = True
                    out["reason"] = "ack_timeout:%s" % axis
                    self.fault_reason = out["reason"]
                    return out
        return out

    def poll(self, now=None):
        """非阻塞读各总线并处理反馈；返回 `_ingest` 的 dict（含 frames）。"""
        now = self._clock.perf_counter() if now is None else float(now)
        return self._ingest(self._drain(), now)

    def stats(self):
        return dict(self._stats)

    def close(self):
        closed = []
        for bus in self._buses:
            port = bus["port"]
            if any(port is done for done in closed):   # 共线时两轴同一个实例，只关一次
                continue
            closed.append(port)
            try:
                port.close()
            except Exception:
                pass
        self._buses = []
        self._ports.clear()
'''

# ===== vision.output  (vision/output.py) =====
_MOD_SRC['vision.output'] = r'''
"""④ 执行层：**唯一允许产生副作用的地方** —— 画布、屏幕、串口、脉冲、停机、日志。

四层之一，两类内容合成一文件：看得见的 + 会动的。

    画面  draw_result / draw_laser_overlay / display_result / aligned_frame
          Preview（独立显示线程：标注绘制 + letterbox + show() 都在线程里，
                  采集线程只做一次投递；画得慢、show 慢都只掉预览帧）
          draw_preview（采集线程入口：只投递"该画什么"，不做像素工作）
    云台  stop_motion / apply_commands（把逻辑层的决策真正下发）
          协议帧与双串口链路在 `vision/zdt.py`，本层再导出以兼容旧调用点
    日志  perf_line（[perf] 行拼装）

三条约束：

1. **只接收值，不回查状态**：本层不 import 逻辑层，也不读 `aim.state`；
   故障判定由逻辑层做，本层只执行并如实返回成功/失败。
2. **显示失败绝不升级**：任何绘制/转换异常只打日志并降级（先退"只显示原帧"，
   再退"停用预览"），不影响识别、串口与闭环；显示线程**永不因绘制异常退出**。
3. **停机失败必须回报**：`stop_motion` 返回 False 表示停机没成功，调用方必须终止决策链。

两条时序约束（都是板上实测换来的）：

- **标注绘制不能记在采集线程里**：30fps 下 `draw_result` + 激光面板在板上要 20~30ms，
  记在采集线程会把 40fps 的相机循环压到 30fps 出头，等于让**每一帧出生就老 8~10ms**。
  这些像素只给人看，所以在显示线程里画。
- **跨线程只传"自有缓冲"**：`image2cv(copy=False)` 借的相机缓冲会被下一次 `read()` 覆写，
  所以投递时要么由调用方保证所有权（`owned=True`，识别结果槽里的帧），要么本层拷一份。

依赖方向：本层 import 轮询层（FrameRate）与算法层（deviation）；顶层不 import maix，
`StepperLink.__init__` 里才 import —— 所以能在 PC 上用假链路跑回归。
"""
import math
import os
import threading
import time

import cv2
import numpy as np

from .algo import deviation
from .poll import FrameRate
from .zdt import (CR, STATUS_E2, STATUS_OK, StepperLink, cmd_enable,
                  cmd_position, cmd_speed, cmd_stop_now, estimate_move_seconds,
                  frame_status)

__all__ = ["draw_result", "draw_laser_overlay", "PANEL_H", "display_result",
           "aligned_frame", "draw_preview", "Preview", "perf_line",
           "cmd_enable", "cmd_position", "cmd_stop_now", "frame_status",
           "estimate_move_seconds", "StepperLink", "stop_motion", "apply_commands"]

# 显示线程的 CPU 预算：显示节拍周期不短于 SHOW_DUTY x 单帧绘制耗时（≈ 占用不超过半个核）。
# 画得贵就自动刷稀（下限 config.SHOW_MIN_FPS），画得便宜就提速回 config.SHOW_FPS。
SHOW_DUTY = 2.0

# ------------------------------------------------------------------ 激光面板样式
_PANEL_BG = (32, 32, 32)
PANEL_LINE = 18
PANEL_H = 2 * PANEL_LINE + 10   # 面板高度（画布坐标）；draw_result 用它把文字整体下移
_TEXT_C1 = (255, 255, 0)     # BGR 青：光斑状态行
_TEXT_C2 = (120, 255, 120)   # BGR 浅绿：偏差行（有效）
_TEXT_C3 = (120, 120, 255)   # BGR 浅红：偏差行（无靶纸）
_MARK = (0, 0, 255)          # BGR 红：光斑标记（跟激光同色）
_LINK = (0, 160, 255)        # BGR 橙：光斑->靶心连线


# ------------------------------------------------------------------ 画框
_TEXT_W = {}          # 文字宽度缓存：BUILD_ID 整场会话不变，没必要每帧量一次（板上一次 ~1ms）


def _text_width(text, scale, thickness=1):
    width = _TEXT_W.get((text, scale, thickness))
    if width is None:
        width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0]
        _TEXT_W[(text, scale, thickness)] = width
    return width


def _draw_build(canvas, result, top_offset=0):
    """右上角打 BUILD_ID 短标识：不接串口也能确认板子上跑的是哪一版。

    BUILD_ID 形如 `1.9.0-2026-11-12`，屏上只显示首段版本号（`v1.9.0`），
    完整串看串口日志。若仍遇到旧的 `YYYY-MM-DD-<slug>-vN` 格式，退回显示末段。
    """
    tag = str(result.get("build") or "")
    if not tag:
        return
    head = tag.split("-", 1)[0]
    if "." in head:
        short = head
    else:
        short = tag.split("-", 3)[-1] if tag.count("-") >= 3 else tag
    text = "v" + short
    cv2.putText(canvas, text, (max(4, canvas.shape[1] - _text_width(text, .38) - 8), 18 + top_offset),
                cv2.FONT_HERSHEY_SIMPLEX, .38, (0, 220, 255), 1)


_UNIT_CIRCLE = np.array([(math.cos(j*math.pi/32), math.sin(j*math.pi/32))
                         for j in range(64)], np.float32)


def draw_result(gray, result, show_width=480, top_offset=0, canvas=None):
    """把一帧结果画成 BGR 画布。坐标一律按 scale 换算，文字仍报原图坐标。

    `canvas` 给定时**就地画进它**（尺寸必须与缩放后的帧一致，否则退回自己分配）：
    显示路径里画布本来就是每帧复用的一张，先 cvtColor 一张再拷过去等于每帧多付一次
    900KB 的分配+拷贝（板上几毫秒）。

    配色语义（三条线各管一件事，别再混着画）：
        绿 2px   `detected_quad` —— 本帧**实际锁定**的轮廓，永远贴合画面里的边；
        青 1px   `inner_quad`    —— 纸边，靶心就是它的对角线交点；
        洋红 1px `quad`          —— 按物理带宽**外推**的胶带外沿，只作参考。
    把"实测边"和"外推边"画成同一条绿线，会在胶带宽度与 `BLACK_FRAME_MM` 不符时
    让画面看起来像"框飘了"，而中心其实是对的 —— 所以两者必须分开显示。
    """
    g = np.asarray(gray).squeeze()
    scale = min(1.0, float(show_width) / max(1, g.shape[1]))
    if scale < 1:
        g = cv2.resize(g, (int(round(g.shape[1] * scale)), int(round(g.shape[0] * scale))))
    if (canvas is not None and getattr(canvas, "ndim", 0) == 3 and canvas.shape[2] == 3
            and canvas.shape[0] == g.shape[0] and canvas.shape[1] == g.shape[1]):
        cv2.cvtColor(g, cv2.COLOR_GRAY2BGR, dst=canvas)
    else:
        canvas = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)

    if not result.get("valid"):
        reason = result.get("fail_reason") or result.get("stage") or "-"
        cv2.putText(canvas, "NO TARGET  " + str(reason), (8, 24 + top_offset),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 255), 1)
        _draw_build(canvas, result, top_offset)
        return canvas

    detected = result.get("detected_quad")
    if detected is None:
        detected = result["quad"]
    q = np.rint(np.asarray(detected, np.float32) * scale).astype(np.int32)
    cv2.polylines(canvas, [q], True, (0, 255, 0), 2, cv2.LINE_AA)
    for x, y in q:
        cv2.circle(canvas, (int(x), int(y)), 3, (255, 0, 255), -1)

    # 外推外框：与实测边不同才画，避免两条线叠在一起看着像粗边。
    outer = result.get("quad")
    if outer is not None and not np.allclose(np.asarray(outer, np.float32),
                                             np.asarray(detected, np.float32), atol=0.5):
        oq = np.rint(np.asarray(outer, np.float32) * scale).astype(np.int32)
        cv2.polylines(canvas, [oq], True, (255, 0, 255), 1, cv2.LINE_AA)

    # 内框（纸边）：定心用的就是它，画出来便于核对是否贴合。
    inner = result.get("inner_quad")
    if inner is not None:
        iq = np.rint(np.asarray(inner, np.float32) * scale).astype(np.int32)
        cv2.polylines(canvas, [iq], True, (255, 200, 0), 1, cv2.LINE_AA)

    if result.get('circle_uv') is not None:
        center = np.asarray(result['plane_size_mm'], np.float32)*.5
        points = center + _UNIT_CIRCLE*result['circle_radius']
        projected = cv2.perspectiveTransform(points[None], result['rect_to_image'])[0]
        ring = np.rint(projected*scale).astype(np.int32)
        cv2.polylines(canvas, [ring], True, (60, 230, 60), 1, cv2.LINE_AA)
        cv2.circle(canvas, tuple(round(p*scale) for p in result['circle_uv']), 4, (0, 240, 255), -1)
    c = (int(round(result["u"] * scale)), int(round(result["v"] * scale)))
    cv2.drawMarker(canvas, c, (255, 0, 0), cv2.MARKER_CROSS, 14, 2)
    cv2.putText(canvas, "(%d,%d) area=%d aspect=%.2f %.1fms" %
                (round(result["u"]), round(result["v"]), int(result.get("area", 0)),
                 float(result.get("aspect", 0.)), result.get("detector_ms", 0.)),
                (8, 22 + top_offset), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 220, 0), 1)
    _draw_build(canvas, result, top_offset)
    return canvas


# ------------------------------------------------------------------ 激光面板
def _deviation_for_draw(laser, result, use_raw):
    """面板用的偏差 —— 与闭环同一口径（同一 use_raw），避免屏幕与控制看到的不是同一个数。"""
    return deviation(laser, result, use_raw=use_raw)


def draw_laser_overlay(canvas, laser, result=None, scale=1.0, use_raw=False):
    """在显示画布左上角画激光读数面板 + 光斑标记 + 到靶心的连线。

    use_raw 与闭环保持一致：True 时连线终点与 dx/dy 都用未平滑的 raw 中心，
    屏幕上看到的就是控制律真正在用的那个点。

    scale：**原图坐标 → 画布坐标** 的比例（main.py 传 render_width/原图宽）。
    面板本身用画布固定像素坐标，不随 scale 缩放。

    返回面板占用的高度（画布坐标），调用方据此把 draw_result 的文字整体下移。
    """
    if not laser:
        return 0
    found = bool(laser.get("found"))
    # 第 1 行：光斑位置与来源（fixed=标定常量 / 实测 peak,area / 丢失原因）。
    if laser.get("reason") == "fixed":
        line1 = "REF (%d,%d) [fixed]" % (round(laser["u"]), round(laser["v"]))
    elif found:
        line1 = "LASER (%d,%d) peak=%d area=%d" % (
            round(laser["u"]), round(laser["v"]), round(laser["peak"]), laser.get("area", 0))
    else:
        line1 = "LASER -- [%s] peak=%d bg=%d" % (
            laser.get("reason", "?"), round(laser.get("peak", 0.0)), round(laser.get("bg", 0.0)))
    # 第 2 行：光斑→靶心偏差（用同一 use_raw 口径，与闭环一致）。
    dv = _deviation_for_draw(laser, result, use_raw)
    if dv is not None:
        line2 = "D-CENTER dx=%+.1f dy=%+.1f px" % (dv[0], dv[1])
        line2_color = _TEXT_C2                       # 浅绿：有效
        radius = result.get('ref_mm')
        if radius is not None:
            line1 += '   EST %.1f mm' % radius
            if radius > 20.:
                line2_color = _TEXT_C3
    elif result is not None and result.get("valid"):
        line2 = "D-CENTER -- (laser lost)"
        line2_color = _TEXT_C3                       # 浅红：有靶心无光斑
    else:
        line2 = "D-CENTER -- (no black rect)"
        line2_color = _TEXT_C3                       # 浅红：无靶心
    if result and 'circle_deg' in result:
        line2_color = _TEXT_C3
        line2 = 'CIRCLE --'
        if result.get('circle_uv') is not None:
            line2 = 'PLAN %.0f' % result['circle_deg']
            if 'circle_est' in result:
                line2 += ' EST %.0f' % result['circle_est']
            line2 += ' D2 %.1f PT %.1f mm' % (result['circle_error'], result['point_error'])
            if result['circle_error'] <= 20:
                line2_color = _TEXT_C2
    if result and result.get('ref_peak_mm') is not None:
        line1 += '  MAX %.1f' % result['ref_peak_mm']
        line1 += '  Y%+d' % result['yaw_sent']
        line2 += '  OUT %d/%d  MISS %d' % (result['outside'], result['measured'], result['missing'])
    # 面板宽度按两行文字较宽者自适应（固定画布像素，不随 scale 缩放）。
    w = max(cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, .45, 1)[0][0] for t in (line1, line2))
    cv2.rectangle(canvas, (2, 2), (min(canvas.shape[1] - 1, w + 14), PANEL_H - 2), _PANEL_BG, -1)
    cv2.putText(canvas, line1, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, .45, _TEXT_C1, 1, cv2.LINE_AA)
    cv2.putText(canvas, line2, (8, 18 + PANEL_LINE), cv2.FONT_HERSHEY_SIMPLEX, .45, line2_color, 1, cv2.LINE_AA)
    if not found:
        return PANEL_H                              # 无光斑：只留面板，不画标记/连线
    # 光斑标记：原图坐标 × scale → 画布坐标。
    p = (int(round(laser["u"] * scale)), int(round(laser["v"] * scale)))
    if result is not None and result.get("valid"):
        # 连线终点 = 靶心，同样按 use_raw 选 raw 或平滑中心，再 × scale。
        if result.get('circle_uv') is not None:
            c = tuple(round(coord*scale) for coord in result['circle_uv'])
        elif use_raw and result.get("raw_u") is not None and result.get("raw_v") is not None:
            c = (int(round(float(result["raw_u"]) * scale)), int(round(float(result["raw_v"]) * scale)))
        else:
            c = (int(round(float(result["u"]) * scale)), int(round(float(result["v"]) * scale)))
        cv2.line(canvas, p, c, _LINK, 1, cv2.LINE_AA)   # 橙色连线：光斑 → 靶心
    cv2.circle(canvas, p, 7, _MARK, 1, cv2.LINE_AA)     # 红色圆圈
    cv2.drawMarker(canvas, p, _MARK, cv2.MARKER_CROSS, 5, 1, cv2.LINE_AA)   # 红十字
    return PANEL_H


# ------------------------------------------------------------------ 快照翻译
def display_result(snapshot, now, max_age):
    """把"识别线程的最新快照"翻译成"这一帧显示该画什么"。

    过期定位不能被画成当前帧的有效定位（否则屏幕上框会"粘"在旧位置，误以为还锁着）；
    但视频原帧继续刷新，画面不因此冻住。返回 (result, laser, age)：
        age > max_age → 用 {valid:False, stage:"stale"} 占位，只保留 laser（面板照常显示）
    """
    if snapshot is None:
        return {"valid": False, "stage": "waiting"}, None, 0.0
    age = now - snapshot["captured_at"]
    if not math.isfinite(age) or not 0 <= age <= max_age:
        return {"valid": False, "stage": "stale"}, snapshot["laser"], age
    return snapshot["result"], snapshot["laser"], age


def aligned_frame(snapshot, live_gray, result):
    """有效标注使用对应采集帧；失效/过期时继续显示实时原图。"""
    if snapshot is not None and result.get('valid'):
        return snapshot.get('frame', live_gray)
    return live_gray


def _open_display(display_module, stream):
    """建 Display。`stream=True` 保留 MaixCDK 内置图传；False 在本进程内关掉它。

    内置图传在「连着 MaixVision 但连接未就绪」时会在 C++ 里忙等 500ms 并占住解释器锁，
    能把识别拖到 20 秒/帧。所以主程序在**导入 maix 之前**就把 `MAIXVISION` 置 0
    （见 `main.py`），图传改走独立子进程。这里的 set/restore 只是兜底：万一有别的入口
    没设，也保证构造 Display 这一刻是关的。
    """
    if stream:
        return display_module.Display()
    previous = os.environ.get("MAIXVISION")
    try:
        os.environ["MAIXVISION"] = "0"
        return display_module.Display()
    finally:
        if previous is None:
            os.environ.pop("MAIXVISION", None)
        else:
            os.environ["MAIXVISION"] = previous


# ------------------------------------------------------------------ 显示
class TouchButtons:
    """按下沿派发。主界面用于选题，调试模式保留原有三键。"""

    LABELS = (('self_test', 'TEST'), ('search', 'SEARCH'), ('stop', 'STOP'))
    TASKS = (('Q1', 'Q1'), ('Q2', 'Q2'), ('Q3', 'Q3'), ('Q4', 'Q4'), ('Q5', 'Q5'),
             ('Q6', 'Q6'), ('stop', 'STOP'))

    def __init__(self, width, height, touch=None, task_menu=False):
        if touch is None:
            from maix import touchscreen
            touch = touchscreen.TouchScreen()
        self.touch = touch
        self.width, self.height = int(width), int(height)
        self._down = False
        self.task_menu = task_menu
        self.labels = self.TASKS if task_menu else self.LABELS
        self._flash = None
        self._flash_until = 0.0
        self._label_size = {}          # 标签文字尺寸缓存：字体字号固定，量一次就够

    def _rects(self):
        if self.task_menu:
            gap, margin, height = 6, 6, 52
            count = len(self.labels)
            width = (self.width-2*margin-(count-1)*gap)//count
            return [(margin+i*(width+gap), self.height-height-margin, width, height)
                    for i in range(count)]
        gap, margin, height = 8, 8, 38
        width = min(104, max(65, (self.width-2*margin-2*gap)//3))
        return [(margin+i*(width+gap), self.height-height-margin, width, height)
                for i in range(3)]

    def poll(self, now):
        try:
            x, y, pressed = self.touch.read()
        except Exception as exc:
            self._down = False
            print('[touch] read failed: %s' % exc)
            return None
        if not pressed:
            self._down = False
            return None
        if self._down:
            return None
        self._down = True
        for (name, _), (rx, ry, rw, rh) in zip(self.labels, self._rects()):
            if rx <= x < rx+rw and ry <= y < ry+rh:
                self._flash, self._flash_until = name, now+0.25
                print('[touch] %s' % name)
                return name
        print('[touch] no button at %d,%d' % (x, y))
        return None

    def draw(self, canvas, now, status=''):
        scale_x = canvas.shape[1]/float(self.width)
        scale_y = canvas.shape[0]/float(self.height)
        for (name, label), (x, y, w, h) in zip(self.labels, self._rects()):
            x, y = round(x*scale_x), round(y*scale_y)
            w, h = round(w*scale_x), round(h*scale_y)
            active = name == self._flash and now < self._flash_until
            color = (45, 140, 45) if active else ((45, 45, 155) if name == 'stop' else (55, 55, 55))
            ink = (255, 255, 255)
            if self.task_menu:
                selected = (status or '').startswith(name+' ')
                if name != 'stop':
                    color = (90, 123, 26) if selected or active else (90, 61, 34)
            font = .68 if self.task_menu else .48
            cv2.rectangle(canvas, (x, y), (x+w, y+h), color, -1)
            cv2.rectangle(canvas, (x, y), (x+w, y+h), (220, 220, 220), 1)
            size = self._label_size.get(label)
            if size is None:
                size = self._label_size[label] = cv2.getTextSize(
                    label, cv2.FONT_HERSHEY_SIMPLEX, font, 1)[0]
            tw, th = size
            cv2.putText(canvas, label, (x+(w-tw)//2, y+(h+th)//2),
                        cv2.FONT_HERSHEY_SIMPLEX, font, ink, 1, cv2.LINE_AA)


class Preview:
    """标注画面 →（letterbox）画布 → `display.show()`，**绘制与上屏都在独立线程**。

    ★ 线程模型（时间轴 C）
        主循环（生产者）  `submit(...)` —— 只把"该画什么"塞进待画槽就返回（最多一次 memcpy）；
        显示线程（消费者） `_show_loop()` —— 取最新作业 → 标注 + letterbox → `show()` → 缓冲还池。
        帧缓冲池固定 2 张：显示线程占 1 张、主循环占 1 张；两张都被占用时 `due()` 直接返回
        False（丢帧，不排队、不等待）。因此 **画得慢、show 慢都只表现为预览掉帧**，绝不拖慢
        采集、识别线程与云台闭环。`SHOW_ASYNC=False` 时退回主循环内同步绘制 + show。

    为什么标注也搬进显示线程：`draw_result` + 激光面板在板上约 20~30ms，原先算在采集线程里，
    把 40fps 的相机循环压到 30fps 出头，等于让**每一帧都变老 8~10ms**；这些像素只给人看。
    搬走以后采集线程只剩 `read()` + 投递，循环周期回到相机周期 25ms。

    失败策略（2026-11-30 那次整线程崩死的教训）：
        · 标注绘制抛异常 → 记一次、降级为"只显示原帧 + 状态条"，**线程继续跑**；
          画面不再有框，但绝不冻结，也不会把故障伪装成"识别慢"；
        · `show()` 偶发失败 → 记一次并继续下一帧；连续失败超过 `SHOW_RETRY` 次才停用预览。

    尺寸口径（`_paint` 里同时出现，最易混淆）：
        · display.width/height  —— 物理屏幕尺寸
        · render_width/height   —— 实际送去 show() 的**画布**尺寸（SHOW_WIDTH 限制）
    默认 `SHOW_WIDTH=0` ⇒ 画布 == 屏幕：`show()` 不再缩放。相机 640×480 与
    MaixCAM2 屏幕 640×480 宽高比一致时，letterbox 退化成零开销。

    `SHOW=False` 时不建 Display；无显示 / 建失败 / show 失败只打日志并停用，
    绝不影响识别与闭环。
    """

    def __init__(self, cfg, clock=None):
        self.cfg = cfg
        self._clock = clock if clock is not None else time
        self.display = None
        self.stream_obj = None                  # MaixVision 图传（独立进程，可为 None）
        self.width = self.height = 0            # 物理屏幕尺寸
        self.render_width = self.render_height = 0
        self.enabled = False                    # 显示是否可用；任何一步失败都置 False 并停用
        self.shown = 0                          # 已成功 show() 的帧数（disp 口径）
        self.dropped = 0                        # 因显示线程忙而未投递的帧数（丢帧，不排队）
        self.fps = 0.0
        self.low1 = 0.0
        self.rate = FrameRate()                 # 显示帧率（disp 口径，与识别帧率分开）
        self._period = 1.0 / max(1, int(getattr(cfg, "SHOW_FPS", 15)))   # 显示节拍周期（上限）
        # 自适应降频：下限周期（不会比 SHOW_MIN_FPS 更慢，也不会比 SHOW_FPS 更快）
        self._min_period = max(self._period, 1.0 / max(1, int(getattr(cfg, "SHOW_MIN_FPS", 15))))
        self._paint_ewma = 0.0                  # 单帧标注绘制的滑动平均（ms），显示线程写、采集线程读
        self._t_show = -1e9                     # 下一次该画的时刻（固定时间轴）
        self._show_times = []                   # 本日志窗口内的 show() 耗时样本（ms）
        self._show_max = 0.0
        self._paint_times = []                  # 本日志窗口内的**标注绘制**耗时（显示线程内测）
        self._paint_max = 0.0
        self._slow_warned = False               # "显示侧慢"告警只打一次，避免每 2s 刷屏
        # ---- 显示线程状态 ----
        self.async_show = bool(getattr(cfg, "SHOW_ASYNC", True))
        self._cond = threading.Condition()      # 保护下面的槽位/池/计数
        self._free = []                         # 空闲灰度帧缓冲池（跨线程唯一共享的大缓冲）
        self._pool = 0                          # 已分配帧缓冲数（上限 2，由 due() 保证）
        self._pending = None                    # 待绘制作业（只留最新一个）
        self._canvas = None                     # 画布：**只在绘制线程内使用**，不需加锁
        self._annotate = True                   # 标注绘制失败后置 False，降级为只显示原帧
        self._paint_errors = 0
        self._paint_count = 0
        self._degraded_at = -1                  # 降级发生在第几帧（用于隔一会儿再试一次标注）
        self._show_errors = 0
        self._stop = False
        self.thread = None
        self.buttons = None
        if not bool(getattr(cfg, "SHOW", False)):
            print("[preview] SHOW=False -> 不建显示（纯串口模式，画面不流转）")
            return
        try:
            from maix import display
            self.stream_on = bool(getattr(cfg, "SHOW_STREAM", True))
            # 本地屏一律用 MAIXVISION=0 建 Display：内置图传在"连接未就绪"时会在 C++ 里
            # 忙等 500ms 并占住解释器锁，把识别拖到 20 秒/帧。要 MaixVision 画面就走
            # 下面的独立进程（vision/maixvision_stream.py），它不碰主线程。
            self.display = _open_display(display, False)
            self.width = int(self.display.width())
            self.height = int(self.display.height())
            # 画布宽度：SHOW_WIDTH<=0 ⇒ 用屏幕原始宽度（画布＝屏幕 ⇒ show() 零缩放）。
            cap = int(getattr(cfg, "SHOW_WIDTH", 0) or 0)
            self.render_width = self.width if cap <= 0 else min(self.width, cap)
            self.render_height = max(1, int(round(self.height * self.render_width / self.width)))
            if hasattr(display, "set_trans_image_quality"):
                display.set_trans_image_quality(int(getattr(cfg, "SHOW_JPEG_QUALITY", 70)))
            self.enabled = True
            print("[preview] mode=%s screen=%dx%d canvas=%dx%d show_fps=%d~%d stream=%s"
                  % ("display-thread" if self.async_show else "sync-inprocess",
                     self.width, self.height, self.render_width, self.render_height,
                     int(getattr(cfg, "SHOW_MIN_FPS", 15)), int(getattr(cfg, "SHOW_FPS", 30)),
                     "on" if self.stream_on else "off"))
            # ★ 开机探针：立刻量一次 show() 真实耗时。本地屏典型 1~5ms；若命中 MaixCDK 的
            #   "MaixVision 图传未就绪"分支，send_image() 会在 C++ 里**忙等 500ms 并空转 CPU**
            #   （见 MaixCDK components/vision/src/maix_image_trans.cpp），表现为 show 恒定
            #   ~505ms、并连带把相机/识别/闭环一起拖慢。这条必须当场说清。
            self._probe_show()
            if self.stream_on:
                try:
                    from .maixvision_stream import MaixVisionStream
                    self.stream_obj = MaixVisionStream(cfg, self.render_width,
                                                       self.render_height, clock=self._clock)
                    print("[stream] MaixVision 图传已启动（独立进程，%dx%d）%s"
                          % (self.render_width, self.render_height,
                             "" if getattr(self.stream_obj, "enabled", False) else " —— 未启用"))
                except Exception as exc:
                    self.stream_obj = None
                    print("[stream] 图传启动失败（只影响 MaixVision 画面）: %s" % exc)
            if self.async_show:
                self.thread = threading.Thread(target=self._show_loop, name="display", daemon=True)
                self.thread.start()
        except Exception as exc:
            self.enabled = False
            # 建不了显示不算错误：板子仍照常识别 + 跑闭环，只是没有画面。
            print("[preview] 显示初始化失败（不影响识别/闭环，仅无预览）: %s" % exc)

    # ------------------------------------------------------------------ 渲染
    def due(self, now):
        """到显示节拍**且**有空帧缓冲 → True；节拍在这里推进，调用方随后必须 `submit()`。

        显示线程忙（两张缓冲都占用）时返回 False：丢帧而不排队，绝不等待。
        """
        now = float(now)
        if not self.enabled or now < self._t_show:
            return False
        if self.async_show:
            with self._cond:
                free = bool(self._free) or self._pool < 2
            if not free:
                self.dropped += 1
                return False
        # ★ 固定时间轴：节拍由"上次预期时刻 + 周期"推进，不随某次绘制/上屏变慢而后拖。
        period = self._period_now()
        if self._t_show < 0:
            self._t_show = now + period
        else:
            skipped = max(1, int((now - self._t_show) / period) + 1)
            self._t_show += skipped * period
        return True

    def _period_now(self):
        """当前显示节拍周期：画得越贵越稀，但夹在 [SHOW_FPS 上限, SHOW_MIN_FPS 下限] 之间。

        为什么要它：显示线程与识别线程抢的是同一个解释器。绘制一旦变贵（板上实测
        paint 从 26.7ms 涨到 73.5ms），仍按 30fps 排节拍就等于让它吃满一个核，
        识别被挤到 3fps——而画面 15fps 与 30fps 对操作者几乎没有区别。
        """
        if self._paint_ewma <= 0:
            return self._period
        target = SHOW_DUTY * self._paint_ewma / 1000.0
        return min(max(self._period, target), self._min_period)

    def _take_frame(self, shape):
        """取一张灰度帧缓冲（池上限 2）；池空且已分配满返回 None（调用方按丢帧处理）。

        只有采集线程会取、也只有它还池；显示线程只做还池（append）。仍然与 `_release`
        共用同一把条件锁，把"池子计数"这件事收在一个临界区里——这类竞态一旦漏掉，
        表现是"画面莫名少一块"或"预览越跑越慢"，比崩溃更难查。
        """
        need = (int(shape[0]), int(shape[1]))
        with self._cond:
            for i in range(len(self._free) - 1, -1, -1):
                if self._free[i].shape[:2] == need:
                    return self._free.pop(i)
            if self._pool >= 2:
                return None
            self._pool += 1
        return np.empty(need, np.uint8)

    def _canvas_for(self):
        """画布只在绘制线程里用（同步模式就是主线程），所以单张复用即可，无需池。"""
        need = (self.render_height, self.render_width)
        if self._canvas is None or self._canvas.shape[:2] != need:
            self._canvas = np.empty((need[0], need[1], 3), np.uint8)
        return self._canvas

    def submit(self, frame, result, laser, age, fps, status, now, owned=False, use_raw=False):
        """采集线程入口：只投递"该画什么"，标注/缩放/上屏全在显示线程完成。

        `frame` 是这一帧要画在底下的灰度图：`owned=True` 表示它归调用方所有
        （识别结果槽里那份，本帧不会再被改写），可以直接借用；否则本层当场拷一份
        ——`image2cv(copy=False)` 借的相机缓冲下一次 `read()` 就会被覆写。
        作业里记的是"这块缓冲要不要还池"（pooled），与"谁拥有它"是两件事。
        """
        if not self.enabled:
            return
        pooled = False
        if self.async_show and not owned:
            buf = self._take_frame(frame.shape)
            if buf is None:
                self.dropped += 1
                return
            np.copyto(buf, frame)                # 采集线程只付这一次 memcpy
            frame, pooled = buf, True
        job = (frame, pooled, result, laser, age, fps, status, float(now), use_raw)
        if self.async_show:
            self._publish(job)
            return
        keep = True                              # 同步模式：就在主循环里画 + 上屏
        try:
            canvas = self._paint(job)
            keep = canvas is None or self._do_show(canvas)
        finally:
            self._release(job)
        if not keep:
            self.enabled = False

    def _publish(self, job):
        """投递一个"待绘制 + 上屏"作业；只留最新一个，旧的退回池（丢帧）。"""
        with self._cond:
            stopping = self._stop
            if stopping:
                stale = job
            else:
                stale, self._pending = self._pending, job
                self._cond.notify()
        if stale is not None:
            if not stopping:
                self.dropped += 1
            self._release(stale)

    def _release(self, job):
        """把作业里的帧缓冲还池（`pooled=False` 的帧归调用方，不还）。"""
        if not job[1]:
            return
        with self._cond:
            self._free.append(job[0])

    def _blit(self, view, canvas, status, now, fps=0., age=0.):
        """等比缩放 + 居中（不拉伸），叠状态条与触摸按钮。

        `view is canvas` 表示标注已经就地画进画布（尺寸必然一致），这时整幅拷贝可以整段跳过。
        """
        if view is not canvas:
            vh, vw = view.shape[:2]
            rw, rh = self.render_width, self.render_height
            scale = min(rw / float(vw), rh / float(vh))     # 取两轴较小比例 → 完整装入
            nw, nh = max(1, int(round(vw * scale))), max(1, int(round(vh * scale)))
            ox, oy = (rw - nw) // 2, (rh - nh) // 2         # 居中偏移
            if (nw, nh) != (rw, rh):
                canvas[:] = 0                               # 只有真存在黑边时才需要刷黑背景
            canvas[oy:oy + nh, ox:ox + nw] = (
                view if (nw, nh) == (vw, vh) else cv2.resize(view, (nw, nh)))
        if self.buttons is not None and self.buttons.task_menu:
            y = int(self.render_height*(1-88/self.buttons.height))
            cv2.rectangle(canvas, (0, y), (self.render_width, self.render_height), (26, 22, 18), -1)
            cv2.putText(canvas, status or 'WAIT', (8, y+20), cv2.FONT_HERSHEY_SIMPLEX,
                        .53, (180, 238, 255), 1, cv2.LINE_AA)
            cv2.putText(canvas, 'DET %.0f FPS  %.0f ms' % (fps, age*1000), (self.render_width-172, y+20),
                        cv2.FONT_HERSHEY_SIMPLEX, .43, (193, 183, 168), 1, cv2.LINE_AA)
        elif status:
            # 左下角状态串（aim 状态机名 / HOLD / FAULT）。
            status_y = self.render_height - (58 if self.buttons is not None else 8)
            cv2.putText(canvas, status, (8, status_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        if self.buttons is not None:
            self.buttons.draw(canvas, now, status)

    def _paint(self, job):
        """显示线程里真正的绘制：标注 → letterbox → 画布。返回画布；异常交调用方降级。"""
        frame, _pooled, result, laser, age, fps, status, now, use_raw = job
        started = self._clock.perf_counter()
        self._paint_count += 1
        if not self._annotate:
            # 每隔 SHOW_PAINT_RETRY 帧给标注一次机会：当初若是"某一帧数据怪"导致的崩溃，
            # 这里能自己恢复；若是稳定的 bug，就再降级一次，只丢这一帧的标注。
            retry = int(getattr(self.cfg, "SHOW_PAINT_RETRY", 0))
            if retry > 0 and self._paint_count - self._degraded_at >= retry:
                self._annotate = True
        canvas = self._canvas_for()
        if self._annotate:
            # 画布与相机帧同尺寸（SHOW_WIDTH=0 的默认情形）时就地画，省一次整幅分配+拷贝。
            target = (canvas if (frame.shape[0] == canvas.shape[0]
                                 and frame.shape[1] == canvas.shape[1]) else None)
            view = draw_result(frame, result, self.render_width,
                               top_offset=PANEL_H if laser else 0, canvas=target)
            if laser is not None:
                draw_laser_overlay(view, laser, result,
                                   min(1., self.render_width / float(frame.shape[1])),
                                   use_raw=use_raw)
            # Keep the performance line above Preview's bottom status line.
            if self.buttons is None or not self.buttons.task_menu:
                cv2.putText(view, 'disp %.1f low1 %.1f det %.1f age %.0fms' %
                            (self.fps, self.low1, fps, age * 1000),
                            (8, view.shape[0]-30), cv2.FONT_HERSHEY_SIMPLEX, .40, (0, 255, 255), 1)
        else:
            # 降级：只贴原帧。灰度帧先转 BGR（画布是 3 通道）。
            view = frame if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        self._blit(view, canvas, status, now, fps, age)
        ms = (self._clock.perf_counter() - started) * 1000.0
        with self._cond:
            self._paint_times.append(ms)
            if ms > self._paint_max:
                self._paint_max = ms
        # 一阶滑动平均：单帧抖动不该让节拍跳来跳去
        self._paint_ewma = ms if self._paint_ewma <= 0 else (0.8 * self._paint_ewma + 0.2 * ms)
        return canvas

    def _degrade(self, exc):
        """标注绘制出错：降级为"只显示原帧"，线程继续。——画不出框也比画面冻结强。"""
        self._paint_errors += 1
        self._degraded_at = self._paint_count
        if self._annotate:
            self._annotate = False
            print('[preview] 标注绘制失败，降级为只显示原帧（画面不冻结）: %s' % exc)
        else:
            print('[preview] 原帧上屏失败，丢掉本帧: %s' % exc)

    def _show_loop(self):
        """显示线程主体：取最新作业 → 绘制 → show() → 缓冲还池。**慢也只慢自己**。"""
        try:
            from maix import image as maix_image
        except Exception as exc:
            self.enabled = False
            print("[preview] 显示线程无法导入 maix.image，退化为无预览: %s" % exc)
            return
        while True:
            with self._cond:
                if self._pending is None and not self._stop:
                    self._cond.wait(timeout=0.02)            # 20ms 轮询，保证 stop 能被及时看到
                if self._stop:
                    return
                job, self._pending = self._pending, None
            if job is None:
                continue
            try:
                canvas = self._paint(job)
            except Exception as exc:
                self._degrade(exc)
                try:
                    canvas = self._paint(job)                # 降级后重画（此时只贴原帧）
                except Exception as exc2:
                    print("[preview] 降级绘制也失败，丢掉本帧: %s" % exc2)
                    canvas = None
            finally:
                self._release(job)
            if canvas is None:
                continue
            if not self._do_show(canvas, maix_image):
                return                                       # 连续 show 失败 → 停用显示并退出

    def _probe_show(self):
        """开机量一次 show() 耗时，判定显示链路是否健康；返回毫秒（探针失败返回 -1）。

        判据为何取 300ms：本地屏幕刷新官方数据是 **1~5ms**；而 MaixCDK 的
        `ImageTrans::send_image()` 在「处于 MaixVision 模式、但图传连接未就绪」时，
        会忙等 500ms 且空转 CPU —— 这正是本项目实测 show 恒定 ~505ms、
        disp≈1.9fps 且相机与识别一起变慢的根因。
        """
        try:
            from maix import image as maix_image
            frame = np.zeros((self.render_height, self.render_width, 3), np.uint8)
            t0 = self._clock.perf_counter()
            self.display.show(maix_image.cv2image(frame, bgr=True, copy=True))
            ms = (self._clock.perf_counter() - t0) * 1000.0
        except Exception as exc:
            print("[preview] show 探针失败（显示可能不可用）: %s" % exc)
            self.enabled = False
            return -1.0
        if ms >= 300.:
            print("[preview] show 探针 %.0fms：本地显示偏慢；检查 SDK 是否复用了旧图传对象。" % ms)
            print("[preview] 对策：确认 SHOW_STREAM 没被关掉；或从设备本地启动对照本地屏耗时。")
        else:
            print("[preview] show 探针 %.1fms —— 显示链路健康（本地屏典型 1~5ms）" % ms)
        return ms

    def warn_slow_once(self, p95):
        """显示侧变慢只提示一次（每 2s 窗口重复报会刷屏）；点明最可能的根因。"""
        if self._slow_warned:
            return
        self._slow_warned = True
        print("[preview] show slow: p95=%.0fms；检查本地屏驱动和 SDK 的图传对象缓存。" % p95)

    def _do_show(self, canvas, maix_image=None):
        """真正调用 display.show()，记耗时/帧率。返回 True = 继续跑，False = 放弃显示。

        偶发一次 show 失败**不停用显示**（一帧丢掉而已，画面下一帧就回来）；
        连续失败超过 `SHOW_RETRY` 次才认定显示链路坏了并退出线程——这样"显示偶发故障"
        不会伪装成"识别停摆"。失败只影响预览，不影响识别、串口与闭环。
        """
        t0 = self._clock.perf_counter()
        try:
            if maix_image is None:
                from maix import image as maix_image
            # bgr=True：cv2 是 BGR 序；copy=True：交给显示的必须是独立缓冲。
            self.display.show(maix_image.cv2image(canvas, bgr=True, copy=True))
        except Exception as exc:
            self._show_errors += 1
            limit = int(getattr(self.cfg, "SHOW_RETRY", 5))
            if self._show_errors <= limit:
                print("[preview] show 失败第 %d/%d 次，继续重试: %s"
                      % (self._show_errors, limit, exc))
                return True
            self.enabled = False
            print("[preview] show 连续失败 %d 次，停用显示（识别/闭环继续）: %s"
                  % (self._show_errors, exc))
            return False
        self._show_errors = 0
        ms = (self._clock.perf_counter() - t0) * 1000.0
        if self.stream_obj is not None:
            try:
                self.stream_obj.submit(canvas)
            except Exception as exc:
                print("[stream] 投递失败，停用图传: %s" % exc)
                self.stream_obj.close()
                self.stream_obj = None
        self.shown += 1
        completed = self._clock.perf_counter()
        self.rate.record(completed)
        self.fps, self.low1 = self.rate.values(completed)
        with self._cond:
            self._show_times.append(ms)
            if ms > self._show_max:
                self._show_max = ms
        return True

    def take_show_stats(self):
        """取走并清空本日志窗口的 show() 耗时样本 → (avg, p95, max, n)，单位 ms。"""
        with self._cond:
            times, worst = self._show_times, self._show_max
            self._show_times, self._show_max = [], 0.0
        if not times:
            return 0.0, 0.0, worst, 0
        arr = np.asarray(times, dtype=np.float64)
        return float(arr.mean()), float(np.percentile(arr, 95)), worst, len(times)

    def take_paint_stats(self):
        """取走并清空本窗口的**标注绘制**耗时 → (avg, max, n)，单位 ms。

        绘制已经不在采集线程里，所以这个数只能在这里读：它说明"采集线程的 draw 变小"
        到底是搬走了、还是根本没人画。
        """
        with self._cond:
            times, worst = self._paint_times, self._paint_max
            self._paint_times, self._paint_max = [], 0.0
        if not times:
            return 0.0, worst, 0
        return float(np.mean(times)), worst, len(times)

    def close(self):
        """先停显示线程（等它把当前一次 show 做完）再关 Display —— 顺序反了会并发操作显示。"""
        if self.async_show:
            with self._cond:
                self._stop = True
                self._pending = None
                self._cond.notify()
            if self.thread is not None:
                self.thread.join(timeout=2.0)
                if self.thread.is_alive():
                    raise RuntimeError("display thread did not stop")
        if self.stream_obj is not None:
            try:
                self.stream_obj.close()
            except Exception:
                pass
            self.stream_obj = None
        if self.display is not None:
            try:
                self.display.close()
            except Exception:
                pass


# ================================================================== 电机驱动
# 协议帧、双串口收发、ACK/E2 看门狗全部在 `vision/zdt.py`（设备驱动层）。
# 本层只保留"把决策真正下发"的 stop_motion / apply_commands，并把驱动符号
# 再导出，旧调用点（logic.py / target_api.py / tools）无需改动。

# ================================================================== 下发
def stop_motion(link, aim, now, axis=None):
    """停机。`axis=None` 停两轴。返回 False 表示停机失败（已置 FAULT）。"""
    if link is None:
        return True
    try:
        ok = link.stop(now=now) if axis is None else link.stop(axis, now=now)
    except Exception:
        ok = False
    if ok is False:
        if axis is not None:
            # 单轴停机失败 -> 兜底再停另一轴，避免云台卡在一侧持续出力。
            try:
                link.stop('pitch' if axis == 'yaw' else 'yaw', now=now)
            except Exception:
                pass
        if aim is not None:
            aim.fault('stop:'+(axis or 'all'))
        return False
    if aim is not None and hasattr(aim, 'mark_stopped'):
        aim.mark_stopped(now, axis)
    return True


def apply_commands(link, aim, commands, now, acc_track):
    """把 `{'yaw': (ccw, pulses, rpm, acc)|None, 'pitch': ...}` 真正下发。

    返回 `(ok, failed_axis, applied)`：

        ok          全部下发成功为 True；任一失败即 False（此时已停机并置 FAULT）
        failed_axis 失败的轴名，成功为 None
        applied     实际发出去的 `{axis: command}`，供逻辑层回填 `self.commands`

    每条指令自带 acc（起停斜坡），不再全局写死：远距离和近距离可以用不同的
    斜坡时间，速度曲线才不会一顿一顿。命令缺第 4 位时退回 `acc_track`。

    顺序：按 dict 迭代顺序逐个 `link.move`，首个失败立即停机返回。
    """
    applied = {}
    if link is None:
        return True, None, applied
    for axis, command in commands.items():
        if command is None:
            continue
        ccw, pulses, rpm = command[:3]
        acc = command[3] if len(command) > 3 else acc_track
        try:
            ok = link.move(axis, ccw, pulses, rpm, acc, now=now)
        except Exception:
            ok = False
        if ok is False:
            stop_motion(link, aim, now)
            if aim is not None:
                aim.fault('tx:'+axis)
            return False, axis, applied
        applied[axis] = command
    return True, None, applied

# ================================================================== 日志与预览
def perf_line(build_id, capture_fps, display_fps, display_low1, vision_fps,
               result, read_avg, draw_avg, loop_avg,
               show_avg, show_p95, show_max, show_n,
               age_s, shown, drop_show, drop_vision, detector_result=None,
               paint_avg=0.0):
    """拼装 [perf] 行。三路 fps 是**不同**口径：眼睛看到的看 disp，识别吞吐看 detect_fps。

    `draw` = 采集线程为显示付的时间（现在只剩一次投递）；`paint` = 显示线程里的标注绘制。
    两者相加才是"画这一帧的总成本"——分开记才能证明它搬走了、而不是少画了。
    """
    det = result if detector_result is None else detector_result
    fail_stage = det.get("fail_stage")
    fail_tag = "-" if not fail_stage else "%s/%s" % (fail_stage, det.get("fail_reason", "-"))
    split = det.get("t_ms") or {}
    split_tag = ""
    if split:
        split_tag = " det_split=%.1f/%.1f/%.1f" % (
            split.get("prep", 0.0), split.get("comp", 0.0), split.get("quad", 0.0))
    return ("[perf] %s capture=%.1f disp=%.1f low1=%.1f detect_fps=%.1f "
            "valid=%s stage=%s | read=%.1f draw=%.1f loop=%.1f ms | "
            "show avg=%.1f p95=%.1f max=%.1fms n=%d paint=%.1f | "
            "age=%.0fms shown=%d drop(show)=%d drop(vision)=%d" %
            (build_id, capture_fps, display_fps, display_low1, vision_fps,
             result.get("valid", False), result.get("stage"),
             read_avg, draw_avg, loop_avg,
             show_avg, show_p95, show_max, show_n, paint_avg,
             age_s * 1000, shown, drop_show, drop_vision)) + (
            " det_valid=%s det_stage=%s det_ms=%.1f det_masks=%d det_fail=%s det_props=%d det_band=%d"
            " det_vfy=%d det_trunc=%d" %
            (det.get("valid", False), det.get("stage"), det.get("detector_ms", 0.),
             det.get("masks", 0), fail_tag, det.get("proposals", 0),
             int((det.get("band") or {}).get("contrast") or 0), det.get("verifies", 0),
             int(bool(det.get("truncated"))))) + split_tag

def draw_preview(cfg, preview, gray, result, laser, age, fps, status, now, owned=False):
    """采集线程入口：**只投递**，标注/letterbox/show 全在显示线程（时间轴 C）。

    这里不再碰一个像素，所以 `[perf] draw=` 从 20~30ms 掉到一次投递（≤1ms）。
    真正的绘制代价在 `[perf] paint=`（显示线程内测）。
    """
    preview.submit(gray, result, laser, age, fps, status, now,
                   owned=owned, use_raw=cfg.AIM_USE_RAW)
'''

# ===== vision.logic  (vision/logic.py) =====
_MOD_SRC['vision.logic'] = r'''
"""③ 逻辑层：流程编排、状态机、对外接口 —— `main.py` 的业务本体就在这里。

四层之一，装"决定该做什么"的全部代码，**一行副作用都不做**：

    结果契约   fail_result / finish_result
    检测器     RectangleCenterDetector（环-洞结构 + ROI 跟踪）
               LaserSpotDetector（光斑读数）
    闭环决策   GimbalAim（BOOT/COARSE/FINE/SETTLE/HOLD/FAULT）
               VisionControl（识别 → 偏差 → 决策；命令只填进 `self.commands`）
    主循环     `_capture_loop`（三条时间轴调度）/ `run`（装配）/ `_release`（按序释放）
    命令行入口 见根目录 `main.py`；对外脚本接口见根目录 `target_api.py`

依赖方向：**本层 import 轮询层、算法层、执行层**，反向一律禁止。
本层不直接产生副作用：

    绘制 → `output.draw_result` / `output.draw_preview` / `output.Preview`
    串口 → `output.stop_motion` / `output.apply_commands`

`link.move` / `link.stop` 在整份代码里只允许出现在执行层，逻辑层只产出
`{'yaw': (ccw, pulses, rpm) | None, 'pitch': ...}` 这样的决策值。

时序约定（不可改）：`stop_motion()` 返回 False 时**必须立刻终止**本轮决策链，
不能继续下发。"先停后走"与 ACK/E2 看门狗都依赖这一点。
"""
import math
import os
import threading
import time

import cv2
import numpy as np

from .algo import (deviation, edge_lengths, order_quad, profile_samples,
                   project_points, quad_diagonal_center, rect_quad,
                   refine_sample_points, sample_points, valid_quad)
from .chassis import Chassis
from .circle import Circle, paper_offset
from .heading import CameraIMU, HeadingReference
from .output import (Preview, TouchButtons, aligned_frame, apply_commands, display_result,
                    draw_preview, perf_line, stop_motion)
from .poll import FramePoller, FrameRate, LatestFrameWorker, to_gray_frame
from .zdt import StepperLink, estimate_move_seconds, speed_profile

BUILD_ID = "3.0.0-2026-12-17"

# 主循环单轮超过该毫秒数（不含 show）即判为"慢"，打一次归因提示。
MAIN_LOOP_SLOW_MS = 66.0

# 结果阶段词汇（检测器写入 result["stage"]）
STAGE_PLANE = "plane_frame"
STAGE_NONE = "no_black_frame"


def _implied_fov(pulses_per_px, cfg):
    """用标定值反推水平视场，做常识校验（先假设无减速比）。"""
    px_per_pulse = 1.0/max(1e-6, float(pulses_per_px))
    deg_per_pulse = 360.0/float(cfg.MOTOR_PULSES_PER_REV)
    px_per_deg = px_per_pulse/deg_per_pulse
    f_px = px_per_deg*180.0/math.pi
    return 2.0*math.degrees(math.atan((cfg.CAMERA_W/2.0)/max(1.0, f_px)))


# ================================================================== 结果契约
def fail_result(stage, fail_stage, reason):
    """统一的失败结果。`fail_stage` 是走过的层，`reason` 是首次失败原因。"""
    return dict(valid=False, stage=stage, fail_stage=fail_stage, fail_reason=reason)


def finish_result(result, timestamp, image_size, started):
    """补齐时间戳、图像尺寸、耗时。"""
    result.update(captured_at=timestamp, image_size=image_size,
                  detector_ms=(time.perf_counter() - started) * 1000.0)
    return result


def _poly_area_py(quad):
    """四点多边形面积（纯 Python：板上每次 numpy 调用约 1ms，四点不值得付）。"""
    total = 0.0
    n = len(quad)
    for i in range(n):
        x1, y1 = float(quad[i][0]), float(quad[i][1])
        x2, y2 = float(quad[(i + 1) % n][0]), float(quad[(i + 1) % n][1])
        total += x1 * y2 - x2 * y1
    return abs(total) * 0.5


def _median(values):
    """用于每边约 24 个元素的非空样本，避开板上小数组的通用归约开销。"""
    ordered = sorted(values)
    n = len(ordered)
    return (ordered[n//2] + ordered[(n-1)//2]) * .5


def _aspect_py(quad):
    """四边形长边/短边（>=1），纯 Python。仅作日志与显示的标量指标。"""
    n = len(quad)
    lengths = [math.hypot(float(quad[(i + 1) % n][0]) - float(quad[i][0]),
                          float(quad[(i + 1) % n][1]) - float(quad[i][1])) for i in range(n)]
    a = (lengths[0] + lengths[2]) * 0.5
    b = (lengths[1] + lengths[3]) * 0.5
    lo, hi = min(a, b), max(a, b)
    return float(hi / lo) if lo > 1e-6 else 0.0


# ================================================================== 编排
class RectangleCenterDetector:
    """黑框检测 + ROI 跟踪：低分辨率四边形提案 → 窄带黑带验证 → 当前帧四边精修。

    三段各自的理由（每一条都对应板上实测）：

    - **提案**：在 1/2 尺度上整幅一次 Otsu（无确认目标才退化到自适应阈值），
      连通域 + 多边形逼近出四边形。不用全图 Canny/Hough：板端一次 cv2 调用约 1ms，
      Hough 的参数扫描是几十次调用，帧率直接被吃掉。
    - **验证**：把物理矩形（纸面 + 胶带）按真实带宽向内、向外各取两点，
      要求"两点都暗、纸面一点明显更亮"，且四条边里至少三条覆盖达标。
      带宽因此进入判据 —— 细边框、印刷细环、洞洞板、门框在结构上就过不来。
    - **精修**：沿四边法线采样拟线。弱边候选必须精修复核通过，才可报告有效。
    - **中心取内框对角线交点**：优先实测纸边。仅有外框时按等宽模型推算并标记。

    锁定后只在上帧框附近的 ROI 里重复同一套判据，失败才回全图重搜。
    """

    def __init__(self, config):
        self.cfg = config
        self.search_width = float(getattr(config, "SEARCH_WIDTH", 320))
        self.edge_samples = int(getattr(config, "EDGE_SAMPLES", 24))
        self.refine_radius = int(getattr(config, "REFINE_RADIUS", 6))
        self.track_radius = int(getattr(config, "TRACK_RADIUS", 12))
        self.min_contour_area = float(getattr(config, "MIN_CONTOUR_AREA", 350.0))
        self.min_quad_side = float(getattr(config, "MIN_QUAD_SIDE", 14.0))
        self.min_area_ratio = float(getattr(config, "MIN_AREA_RATIO", 0.025))
        self.max_area_ratio = float(getattr(config, "MAX_AREA_RATIO", 0.92))
        self.max_candidates = int(getattr(config, "MAX_CANDIDATES", 8))
        self.max_contours = int(getattr(config, "MAX_CONTOURS", 128))
        self.approx_epsilon = float(getattr(config, "APPROX_EPSILON", 0.025))
        self.max_line_residual = float(getattr(config, "MAX_LINE_RESIDUAL_PX", 2.0))
        self.adaptive_block = int(getattr(config, "ADAPTIVE_BLOCK_SIZE", 31))
        self.adaptive_c = float(getattr(config, "ADAPTIVE_C", 8.0))
        self.min_edge_coverage = float(getattr(config, "MIN_EDGE_COVERAGE", 0.55))
        self.weak_edge_coverage = float(getattr(config, "WEAK_EDGE_COVERAGE", 0.25))
        self.max_dark_ratio = float(getattr(config, "MAX_DARK_BRIGHT_RATIO", 0.72))
        self.min_edge_contrast = float(getattr(config, "MIN_EDGE_CONTRAST", 20.0))
        self.tape_mm = float(getattr(config, "BLACK_FRAME_MM", 18.0))
        self.aspect_min = float(getattr(config, "RECT_ASPECT_MIN", 1.05))
        self.perspective_ratio = float(config.RECT_PERSPECTIVE_RATIO)
        self.aspect_max = float(getattr(config, "RECT_ASPECT_MAX", 3.40))
        self.short_mm = float(getattr(config, "TARGET_SHORT_MM", 210.0))
        self.long_mm = float(getattr(config, "TARGET_LONG_MM", 297.0))
        self.model_mm = tuple(getattr(config, "RECT_MODEL_MM", (297.0, 210.0)))
        self.roi_padding = float(getattr(config, "ROI_PADDING", 0.20))
        self.roi_min_padding = float(getattr(config, "ROI_MIN_PADDING", 24.0))
        self.min_roi_size = int(getattr(config, "MIN_ROI_SIZE", 32))
        self.center_alpha = float(getattr(config, "CENTER_ALPHA", 0.70))
        self.filter_reset = float(getattr(config, "FILTER_RESET_PX", 25.0))
        self.keep_stages = bool(getattr(config, "RECT_KEEP_STAGES", False))
        if self.tape_mm <= 0 or self.tape_mm * 2 >= self.short_mm:
            raise ValueError("BLACK_FRAME_MM must be less than half the short side")
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        self._sample_t = np.linspace(0.12, 0.88, max(6, self.edge_samples), dtype=np.float32)
        self._profile_cache = {}
        self._offset_cache = {}
        # 上一帧胜出的"纸面横放/竖放"物理解释：跟踪态先试它，通过就不再试另一种。
        self._layout = None
        self._layout_kept = 0     # 命中上帧解释（少做一次体检）的次数，排障用
        self._profiles = 0        # 本帧真正做过的带宽体检次数（= 单应 + 采样次数）
        # 丢锁后重搜的调度状态：一帧最多一条重搜路径 + 单帧时间预算。
        self._budget_ms = float(getattr(config, "SEARCH_BUDGET_MS", 150.0))
        self._truncated = False   # 本帧是否因为预算提前收手（下一帧换另一种阈值优先试）
        self._adaptive_first = False
        self._mode_first = None   # 本帧先试的阈值档（otsu / adaptive），排障用
        self.last_stages = {}
        self.last = None
        self.reset()

    def reset(self):
        """清空跟踪与平滑状态。换靶/重开一题/独立图片之间必须调用。"""
        self._track = None
        self._smooth = None
        self._layout = None
        self._frame = 0
        self._search_count = 0
        self._threshold_count = 0
        self._proposals = 0
        self._timing = dict(prep=0.0, comp=0.0, quad=0.0)

    # ------------------------------------------------------------- 内部工具
    def _valid_quad(self, q, shape, allow_border=False):
        return valid_quad(q, shape, self.min_quad_side, self.min_contour_area,
                          allow_border=allow_border)

    def _physical_layouts(self, q):
        """纸面横放还是竖放：两种对应关系都试，强透视会让图像边长次序反转。"""
        lengths = edge_lengths(q)
        pair_a = (lengths[0] + lengths[2]) * 0.5
        pair_b = (lengths[1] + lengths[3]) * 0.5
        short, long = self.short_mm, self.long_mm
        if pair_a >= pair_b:
            return ((long, short), (short, long))
        return ((short, long), (long, short))

    def _profile(self, gray, q, kind, width, height):
        """映射四边上的少量点：暗带两个采样点都须暗，框内的纸面须明显更亮。"""
        tape = self.tape_mm
        physical_boundary = rect_quad(width, height, tape if kind == "inner" else 0.0)
        try:
            phys_to_img = cv2.getPerspectiveTransform(physical_boundary, np.asarray(q, np.float32))
        except cv2.error:
            return None
        if not np.all(np.isfinite(phys_to_img)):
            return None
        key = (kind, width, height, tape)
        samples_phys = self._profile_cache.get(key)
        if samples_phys is None:
            samples_phys = profile_samples(kind, width, height, tape, self._sample_t)
            if samples_phys is None:
                return None
            self._profile_cache[key] = samples_phys
        mapped = project_points(phys_to_img, samples_phys.reshape(-1, 2)).reshape(samples_phys.shape)
        gh, gw = gray.shape
        if (mapped[..., 0].min() < 0 or mapped[..., 1].min() < 0 or
                mapped[..., 0].max() >= gw - 1 or mapped[..., 1].max() >= gh - 1):
            return None
        self._profiles += 1
        values = sample_points(gray, mapped).astype(np.float32)
        # 暗带两点取最大值：显示器窄边框的第二点可能已经跨进亮屏，取大值即判它不达标。
        dark = np.maximum(values[:, :, 0], values[:, :, 1])
        bright = values[:, :, 2]
        contrast = bright - dark
        coverage = ((contrast >= self.min_edge_contrast) &
                    (dark <= bright * self.max_dark_ratio)).mean(axis=1)
        if np.count_nonzero(coverage >= self.min_edge_coverage) < 3:
            return None
        median = _median(contrast.ravel().tolist())
        # 对比度足够后，优先保留四边均有支持的候选，避免高亮背景压过纸边。
        score = float(coverage.mean() + coverage.min() +
                      0.25 * min(1., median / max(1., self.min_edge_contrast * 3)))
        return dict(matrix=phys_to_img, coverage=coverage, score=score,
                    contrast=median,
                    min_contrast=float(contrast.min()))

    def _verify(self, gray, q, kind, refined=False, retry=None, layout=None):
        """把提案四边形当作物理解释一遍：带宽、亮度、覆盖率、内外框都自洽才算通过。

        纸面横放/竖放两种解释都要试——强透视会让图像边长次序反转。但**上帧胜出的那种
        先试，通过就不再试另一种**：跟踪态绝大多数帧的物理解释不变，省掉一次单应 +
        带宽采样（板上约 9ms，占跟踪帧成本的 1/4）。判据本体一个都没动：仍是同一套
        带宽/亮度/覆盖率门，只是不再对同一条边做第二遍体检。
        """
        if refined:
            # 精修已验证凸性与边界，交点按上帧边序排列。保留最小 x+y 起点约定。
            start = int((q[:, 0] + q[:, 1]).argmin())
            if start:
                q = np.roll(q, -start, axis=0)
                if layout and start % 2:
                    layout = layout[::-1]
        else:
            q = order_quad(q)
            if not self._valid_quad(q, gray.shape):
                return None
        aspect = _aspect_py(q)
        if aspect > self.aspect_max:
            return None
        if aspect < self.aspect_min:
            # 横版 A4 在赛道拐角可能投影成近正方形。仅明显近大远小的梯形
            # 可以继续接受后续带宽、覆盖率验证，正视方框仍然拒绝。
            a, b, c, d = edge_lengths(q)
            if max(a/c, c/a, b/d, d/b) < self.perspective_ratio:
                return None
        best = None
        cached = layout
        layouts = (cached, cached[::-1]) if cached is not None else self._physical_layouts(q)
        for width, height in layouts:
            evidence = self._profile(gray, q, kind, width, height)
            if evidence is None:
                continue
            if evidence["coverage"].min() < self.weak_edge_coverage:
                # 只记下可补拟的三边候选。第四边不过线时绝不产生有效结果。
                if retry is not None:
                    retry.append((evidence["score"], q, kind))
                continue
            matrix = evidence["matrix"]
            outer = project_points(matrix, rect_quad(width, height)).astype(np.float32)
            inner = project_points(matrix, rect_quad(width, height, self.tape_mm)).astype(np.float32)
            if not self._valid_quad(outer, gray.shape):
                continue
            item = dict(quad=q, outer_quad=outer, inner_quad=inner, kind=kind,
                        rect_to_image=matrix, width_mm=width, height_mm=height,
                        score=evidence["score"], contrast=evidence["contrast"],
                        min_contrast=evidence["min_contrast"], coverage=evidence["coverage"])
            if best is None or item["score"] > best["score"]:
                best = item
            if (width, height) == cached:
                self._layout_kept += 1
                break                    # 与上帧同一解释且已通过 -> 另一种不必再试
        return best

    def _refine(self, gray, q, kind, radius):
        """当前帧窄带梯度采样 → 每边鲁棒拟线 → 相邻求交，得到亚像素四角。"""
        q = np.asarray(q, np.float32)
        if edge_lengths(q).min() < 10:
            return None
        points, base, normals, offsets = refine_sample_points(q, self._sample_t, radius)
        h, w = gray.shape
        valid = ((points[..., 0] >= 1) & (points[..., 0] < w - 1) &
                 (points[..., 1] >= 1) & (points[..., 1] < h - 1)).all(axis=2)
        values = sample_points(gray, points).astype(np.float32)
        gradient = values[:, :, 2:] - values[:, :, :-2]
        # 内框：向内是亮纸面（梯度为正）；外框：向内先跨过暗带（梯度为负）。
        if kind == "outer":
            gradient *= -1
        penalty = self._offset_cache.get(radius)
        if penalty is None:
            penalty = np.abs(offsets[1:-1])[None, None, :] * 0.35
            self._offset_cache[radius] = penalty
        idx = np.argmax(gradient - penalty, axis=2)
        strength = np.take_along_axis(gradient, idx[..., None], axis=2)[..., 0]
        shift = offsets[idx + 1]
        min_points = max(5, int(len(self._sample_t) * self.weak_edge_coverage))
        lines = []
        good = valid & (strength >= self.min_edge_contrast * 0.65)
        for i in range(4):
            values = shift[i, good[i]].tolist()
            if len(values) < min_points:
                return None
            median = _median(values)
            spread = _median(abs(x-median) for x in values)
            keep = good[i] & (np.abs(shift[i] - median) <= max(2.5, spread * 3.0))
            pts = base[i, keep] + shift[i, keep, None] * normals[i]
            if len(pts) < 5:
                return None
            vx, vy, x, y = cv2.fitLine(pts, cv2.DIST_HUBER, 0, 0.01, 0.01).reshape(4)
            residual = np.abs((pts[:, 0] - x) * vy - (pts[:, 1] - y) * vx)
            if _median(residual.tolist()) > self.max_line_residual:
                return None
            # 与原实现保持相同精度，直线系数用 float32，随后以双精度求交。
            lines.append((float(-vy), float(vx), float(vy*x-vx*y)))
        corners = []
        for i, (a, b, c) in enumerate(lines):
            u, v, w = lines[i-1]
            den = u*b-v*a
            if abs(den) < 1e-8:
                return None
            x, y = (v*c-w*b)/den, (w*a-u*c)/den
            if math.hypot(x-float(q[i, 0]), y-float(q[i, 1])) > radius * 2.8:
                return None
            corners.append((x, y))
        refined = np.asarray(corners, np.float32)
        return refined if self._valid_quad(refined, gray.shape) else None

    def _candidate_quads(self, mask, paper=None):
        """暗块外轮廓（outer）+ 亮面补集轮廓（inner）都做提案，去重后按面积取前 N。

        ★ 这一层**不按时间截断**：`findContours` 的检索顺序是空间顺序，砍尾巴等于每帧
        都从左上角开始砍掉后半幅，下一帧还是同一刀——目标可能永远轮不到，那是识别退化。
        单帧预算只作用在它后面（候选验证、第二档阈值）。这一层真正的贵点是每条轮廓两次
        图像库调用（boundingRect + contourArea），要提速应改这里，但要单独一轮、单独验。
        """
        # MIN_AREA_RATIO 以外框计。内框天生小一圈，按纸面与胶带的面积比折算。
        inner_ratio = ((1 - 2*self.tape_mm/self.long_mm) *
                       (1 - 2*self.tape_mm/self.short_mm))
        max_area = mask.size * self.max_area_ratio
        candidates = []
        if paper is None:
            paper = cv2.bitwise_not(mask)
        for source, kind, limit in ((mask, "outer", None), (paper, "inner", self.max_contours)):
            factor = inner_ratio if kind == 'inner' else 1.
            min_area = max(self.min_contour_area, mask.size * self.min_area_ratio * factor)
            # 亮背景包围闭合黑框时，RETR_EXTERNAL 会把真实纸面当作嵌套区域漏掉。
            mode = cv2.RETR_EXTERNAL if kind == "outer" else cv2.RETR_CCOMP
            contours, hierarchy = cv2.findContours(source, mode, cv2.CHAIN_APPROX_SIMPLE)[-2:]
            if limit is not None and hierarchy is not None:
                contours = [contours[i] for i in np.flatnonzero(hierarchy[0, :, 3] < 0)[:limit]]
            eligible = []
            for contour in contours:
                _x, _y, bw, bh = cv2.boundingRect(contour)
                if min(bw, bh) < self.min_quad_side or bw * bh < min_area:
                    continue
                area = abs(float(cv2.contourArea(contour)))
                if min_area <= area <= max_area:
                    eligible.append((area, contour))
            # 取面积最大的若干个再做多边形逼近：检索顺序是空间顺序，不是面积顺序。
            for area, contour in sorted(eligible, key=lambda item: item[0], reverse=True)[:self.max_candidates]:
                perimeter = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, self.approx_epsilon * perimeter, True)
                if len(approx) != 4:
                    hull = cv2.convexHull(contour)
                    approx = cv2.approxPolyDP(hull, self.approx_epsilon * 1.4 * cv2.arcLength(hull, True), True)
                if len(approx) != 4 or not cv2.isContourConvex(approx):
                    continue
                q = order_quad(approx.reshape(4, 2))
                if not self._valid_quad(q, mask.shape, allow_border=True):
                    continue
                candidates.append((q, kind, area))
        # 同类候选去重。内外轮廓是两次独立观测，保留到验证阶段再比较。
        unique = []
        for candidate in sorted(candidates, key=lambda item: item[2], reverse=True):
            q, kind, _area = candidate
            duplicate = any(np.mean(np.linalg.norm(q - old[0], axis=1)) < 5.0 and kind == old[1]
                            for old in unique)
            if not duplicate:
                unique.append(candidate)
        return self._filter_nested(unique, inner_ratio)[:self.max_candidates]

    @staticmethod
    def _filter_nested(candidates, inner_ratio):
        """亮面嵌在完整暗框里时，排除明显过宽的同心暗带。背景融合时不猜外沿。"""
        result, outers = [], []
        for q, kind, area in candidates:
            center = quad_diagonal_center(q)
            if center is None:
                continue
            if kind == "outer":
                outers.append((center, area, q))
            elif any(area < outer_area * inner_ratio ** 2 and
                     math.hypot(center[0]-p[0], center[1]-p[1]) < .05 * math.sqrt(area) and
                     all(cv2.pointPolygonTest(outer, pt, False) >= 0 for pt in q.tolist())
                     for p, outer_area, outer in outers):
                # 两次等比例内缩后的面积比，给透视与低分辨率锯齿留余量。
                continue
            result.append((q, kind, area))
        return result

    def _scan(self, gray, roi=None):
        """在 roi（或整幅）里做一次"降采样 → 阈值 → 提案 → 验证 → 精修"。

        单帧时间预算（`SEARCH_BUDGET_MS`）只约束"这一帧还继续验不验"：到点就收手并记
        `truncated`，绝不放宽带宽/亮度/覆盖率/形状门。**提案阶段（轮廓遍历）不截断**，
        所以候选集与不加预算时完全一致；被截掉的只是尾部候选的"体检"。
        真目标通常按面积排在最前面，早就验完了。
        """
        deadline = None
        if self._budget_ms > 0:
            deadline = time.perf_counter() + self._budget_ms / 1000.0
        x, y, w, h = roi if roi is not None else (0, 0, gray.shape[1], gray.shape[0])
        crop = gray[y:y + h, x:x + w]
        if crop.size == 0:
            return None
        started = time.perf_counter()
        scale = min(1.0, self.search_width / w)
        sw, sh = max(32, round(w * scale)), max(24, round(h * scale))
        small = cv2.resize(crop, (sw, sh), interpolation=cv2.INTER_AREA) if scale < 1 else crop
        xy_scale = np.array([w / float(sw), h / float(sh)], np.float32)
        # INTER_AREA 缩小后像素中心对应原图覆盖区域的中心。
        origin = np.array([x, y], np.float32) + (xy_scale - 1.) * .5
        # 先全局 Otsu；本次扫描没有确认目标才退化到局部阈值。不做阈值扫描、不做全图 Hough。
        otsu, otsu_mask = cv2.threshold(small, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        self._timing["prep"] += (time.perf_counter() - started) * 1000.0
        # 上一帧没机会跑自适应阈值的话，这一帧先试它：预算不能把退路永久饿死。
        modes = ("adaptive", "otsu") if self._adaptive_first else ("otsu", "adaptive")
        self._adaptive_first = False
        self._mode_first = modes[0]
        ran_adaptive = False
        has_adaptive = "adaptive" in modes
        for mode in modes:
            if deadline is not None and time.perf_counter() > deadline:
                self._truncated = True
                self._adaptive_first = has_adaptive and not ran_adaptive
                break
            started = time.perf_counter()
            if mode == "adaptive":
                ran_adaptive = True
            if mode == "otsu":
                mask = otsu_mask
                threshold = int(otsu)
            else:
                block = self.adaptive_block + (1 - self.adaptive_block % 2)
                mask = cv2.adaptiveThreshold(small, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                             cv2.THRESH_BINARY_INV, block, self.adaptive_c)
                threshold = "adaptive"
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)
            self._threshold_count += 1
            self._search_count += 1
            if self.keep_stages:
                self.last_stages = dict(binary=mask)
            paper = None
            if mode == "otsu" and cv2.countNonZero(mask) > mask.size // 2:
                # 大面积暗背景使 Otsu 阈值偏低，反光会把纸面与支架连成一块。
                # 仅收紧亮面提案，暗带及原灰度图的验证标准保持不变。
                light = cv2.bitwise_not(otsu_mask)
                split = (otsu + cv2.mean(small, mask=light)[0]) * .5
                paper = cv2.threshold(small, split, 255, cv2.THRESH_BINARY)[1]
                paper = cv2.morphologyEx(paper, cv2.MORPH_OPEN, self._kernel)
            proposals = self._candidate_quads(mask, paper)
            self._proposals += len(proposals)
            self._timing["prep"] += (time.perf_counter() - started) * 1000.0
            best, retries = None, []
            for q, kind, _area in proposals:
                if deadline is not None and time.perf_counter() > deadline:
                    self._truncated = True
                    self._adaptive_first = has_adaptive and not ran_adaptive
                    break
                q = q * xy_scale + origin
                started = time.perf_counter()
                verified = self._verify(gray, q, kind, retry=retries)
                self._timing["comp"] += (time.perf_counter() - started) * 1000.0
                if verified is not None and (best is None or self._rank(verified) > self._rank(best)):
                    best = verified
            if best is not None:
                q, kind = best["quad"], best["kind"]
            elif retries and not self._truncated:
                _, q, kind = max(retries, key=lambda item: item[0])
            else:
                continue
            if deadline is None or time.perf_counter() <= deadline:
                started = time.perf_counter()
                # 斜视时纸面角点可能沿长边偏移，窄窗口只看见局部梯度。
                # 仅弱内边借用跟踪半径。外框周围的背景干扰仍用窄窗口隔离。
                radius = self.refine_radius
                if kind == "inner" and (best is None or best["coverage"].min() < self.min_edge_coverage):
                    radius = max(radius, self.track_radius)
                refined = self._refine(gray, q, kind, radius)
                if refined is not None:
                    layout = (best["width_mm"], best["height_mm"]) if best else None
                    precise = self._verify(gray, refined, kind, refined=True, layout=layout)
                    if precise is not None:
                        precise["refined"] = True
                        best = precise
                self._timing["quad"] += (time.perf_counter() - started) * 1000.0
            else:
                self._truncated = True
            if best is not None and (best.get("refined") or
                                     best["coverage"].min() >= self.min_edge_coverage):
                best["threshold"] = threshold
                return best
        return None

    @staticmethod
    def _rank(item):
        """在同一阈值档内比较证据，接近时优先直接观测的纸边。"""
        return item["score"] + (0.1 if item["kind"] == "inner" else 0.)

    def _search_roi(self, gray):
        """上帧外框外扩一圈的搜索窗；窗太小说明框已贴边，直接回全图。"""
        if self._track is None:
            return None
        q = np.asarray(self._track["outer_quad"], np.float32)
        lo, hi = q.min(axis=0), q.max(axis=0)
        pad = np.maximum((hi - lo) * self.roi_padding, self.roi_min_padding)
        lo = np.maximum(0, np.floor(lo - pad)).astype(int)
        hi = np.minimum([gray.shape[1], gray.shape[0]], np.ceil(hi + pad)).astype(int)
        if np.any(hi - lo < self.min_roi_size):
            return None
        return int(lo[0]), int(lo[1]), int(hi[0] - lo[0]), int(hi[1] - lo[1])

    def _fail_reason(self):
        """no_proposal = 画面里连候选块都没有；all_filtered = 有候选但带宽/亮度/覆盖率不过。"""
        return "all_filtered" if self._proposals else "no_proposal"

    # ------------------------------------------------------------- 对外入口
    def process(self, gray, timestamp=None):
        started = time.perf_counter()
        ts = started if timestamp is None else float(timestamp)
        if not np.isfinite(ts):
            raise ValueError("non-finite timestamp")
        g = to_gray_frame(gray)
        self._frame += 1
        self._search_count = self._threshold_count = self._proposals = 0
        self._profiles = 0
        self._truncated = False
        scanned = False          # 本帧已经跑过一条重搜路径（ROI 或全图），不再跑第二条
        self._timing = dict(prep=0.0, comp=0.0, quad=0.0)
        candidate, search_mode = None, None
        if self._track is not None and g.size:
            old_q, kind = self._track["detected_quad"], self._track["kind"]
            # 跟踪态也要有分项计时：否则 [perf] 里 det_split 恒为 0，等于盲调。
            t_stage = time.perf_counter()
            q = self._refine(g, old_q, kind, self.track_radius)
            self._timing["quad"] += (time.perf_counter() - t_stage) * 1000.0
            if q is not None:
                t_stage = time.perf_counter()
                candidate = self._verify(g, q, kind, refined=True, layout=self._layout)
                self._timing["comp"] += (time.perf_counter() - t_stage) * 1000.0
            if candidate is not None:
                candidate["refined"] = True
                search_mode = "track"
            else:
                # 预测 ROI 内重搜一次；同一帧内完成，不拿上一帧的角点冒充本帧测量。
                # 掉锁那一帧最容易出尖峰：refine/verify/ROI/全图四份班排在同一帧里。
                # 这里定死"一帧最多一条重搜路径"——ROI 扫过就不再全图。
                roi = self._search_roi(g)
                if roi is not None:
                    scanned = True
                    candidate = self._scan(g, roi)
                    if candidate is not None:
                        search_mode = "roi_search"
        if candidate is None and g.size and not scanned:
            candidate = self._scan(g)
            if candidate is not None:
                search_mode = "full_search"
        if candidate is None:
            self._track = self._smooth = None
            self._layout = None
            result = dict(valid=False, stage=STAGE_NONE, fail_stage="detect",
                          fail_reason=self._fail_reason(), center=None)
        else:
            self._layout = (candidate["width_mm"], candidate["height_mm"])
            candidate["detected_quad"] = candidate["quad"]
            self._track = candidate
            raw = quad_diagonal_center(candidate["inner_quad"])
            if raw is None:
                self._smooth = None
                result = dict(valid=False, stage=STAGE_NONE, fail_stage="detect",
                              fail_reason="degenerate", center=None)
            else:
                alpha = self.center_alpha
                if (self._smooth is None or alpha <= 0 or
                        math.hypot(raw[0] - self._smooth[0], raw[1] - self._smooth[1]) > self.filter_reset):
                    smooth = raw
                else:
                    smooth = (self._smooth[0] + alpha * (raw[0] - self._smooth[0]),
                              self._smooth[1] + alpha * (raw[1] - self._smooth[1]))
                self._smooth = smooth
                result = self._make_result(candidate, raw, smooth, search_mode)
        result.update(masks=1, proposals=self._proposals, verifies=self._profiles,
                      truncated=self._truncated, search_count=self._search_count,
                      threshold=self._threshold_count, reject=dict(proposals=self._proposals),
                      t_ms=dict(self._timing), build=BUILD_ID)
        self.last = finish_result(result, ts,
                                  (int(g.shape[1]), int(g.shape[0])) if g.size else (0, 0),
                                  started)
        return self.last

    def _make_result(self, cand, raw, smooth, search_mode):
        """把验证通过的候选翻译成主轨结果契约（下游只认这里的字段）。

        逐帧不做单应反变换、不投影响应圆点：中心已经是内框对角线交点的几何解，
        每帧多付两次 numpy 调用（板端各约 1ms）换不到精度。
        """
        outer, inner = cand["outer_quad"], cand["inner_quad"]
        bx = outer[:, 0]
        by = outer[:, 1]
        return dict(valid=True, stage=STAGE_PLANE, search_mode=search_mode,
                    u=float(smooth[0]), v=float(smooth[1]),
                    raw_u=float(raw[0]), raw_v=float(raw[1]),
                    quad=outer, inner_quad=inner, detected_quad=cand["quad"],
                    outer_inferred=cand["kind"] == "inner", center_ref="inner",
                    inner_inferred=cand["kind"] == "outer", refined=cand.get("refined", False),
                    bbox=(int(bx.min()), int(by.min()),
                          int(bx.max() - bx.min()), int(by.max() - by.min())),
                    area=_poly_area_py(outer), aspect=_aspect_py(inner),
                    band=dict(paper=cand["contrast"], contrast=cand["contrast"]),
                    confidence=float(np.mean(cand["coverage"])),
                    width_mm=float(self.model_mm[0]), height_mm=float(self.model_mm[1]),
                    rect_to_image=cand["rect_to_image"],
                    plane_size_mm=(cand["width_mm"], cand["height_mm"]),
                    partial=False, hold=False, lost=0)


# ================================================================== 光斑
class LaserSpotDetector:
    """标称位置附近找最亮点，亚像素质心 + 限频 + 跳变门限。

    为什么只搜一个小 ROI：相机与激光笔刚性固连（同装在俯仰平台上），光斑在图像里的
    位置近似固定 —— 2026-10-07 现场一帧实测约 (294, 202)（640x480），背景灰度 145、
    峰值 177。因此不必全图找"最亮的东西"（那会把白墙高光、灯光、反光都算进去）。

    两种取位方式（`LASER_MODE`），云台侧拿到的 (u,v) 语义完全相同：
        "fixed"（默认） 光斑位置写死 = (LASER_U_NOMINAL, LASER_V_NOMINAL)，
            全程不做任何图像检测；每帧唯一的运算是"黑框中心 − 该常量"的两次减法。
            之所以可行：相机与激光刚性同转 → 光斑位置本来就是常量。
        "detect"        每 LASER_INTERVAL_S 在标称位附近 ROI 实测一次（自校准）。
            只在需要重新标定 U/V、或想验证"写死的值还准不准"时临时启用。

    输出契约（dict）：
        found    bool    本次是否有可信光斑（未更新时间沿用的仍是它）
        updated  bool    本次是否真的重算了（False = 限频沿用 / fixed 模式）
        u, v     float   光斑位置，相机原图坐标。**调用方必须先看 found**
        peak/bg  float   ROI 最大灰度 / 背景灰度
        area     int     超过阈值的像素数
        reason   str     原因码：ok / fixed / no_peak / too_big / too_small / jumped / roi
        ms       float   本次计算耗时（毫秒），未更新时为 0
    """

    def __init__(self, config):
        self.cfg = config
        self.mode = str(getattr(config, "LASER_MODE", "detect")).strip().lower()
        self.nominal = (float(config.LASER_U_NOMINAL), float(config.LASER_V_NOMINAL))
        self.interval = float(getattr(config, "LASER_INTERVAL_S", 0.30))
        self.alpha = float(getattr(config, "LASER_SMOOTH_ALPHA", 0.0))
        self.max_jump = float(getattr(config, "LASER_MAX_JUMP_PX", 40.0))
        self.last = dict(found=False, updated=False, u=0.0, v=0.0, peak=0.0, bg=0.0,
                         area=0, reason="init", ms=0.0)
        self._t = None
        self._uv = None

    def _detect(self, g):
        """在标称位附近的方形 ROI 内做一次"阈值 + 加权质心"，返回 (u,v)。

        判据链（任一不满足即判无光斑，并带 reason 便于排障）：
            峰值 >= max(LASER_MIN_PEAK, 背景 + LASER_MIN_CONTRAST)  → 否则 no_peak
            亮点像素数在 [LASER_MIN_PIXELS, LASER_MAX_PIXELS] 内    → 过大 too_big / 过小 too_small
        质心用 (灰度−阈值) 加权，越亮的像素权重越大 → 亚像素级、抗噪。
        """
        cfg = self.cfg
        H, W = g.shape[:2]
        cx, cy = float(cfg.LASER_U_NOMINAL), float(cfg.LASER_V_NOMINAL)
        r = int(cfg.LASER_ROI_RADIUS)
        # ROI = 标称位 ± r，并夹取到图像内（标称值决定"往哪儿看"，不决定结果）。
        x0 = max(0, int(cx - r))
        y0 = max(0, int(cy - r))
        x1 = min(W, int(cx + r) + 1)
        y1 = min(H, int(cy + r) + 1)
        if x1 - x0 < 5 or y1 - y0 < 5:
            return dict(found=False, reason="roi", peak=0.0, bg=0.0, area=0, u=cx, v=cy)
        roi = g[y0:y1, x0:x1]
        # 背景用 1/4 子采样中位数：抗光斑/噪点污染，又不必对 16k 像素排序。
        bg = float(np.median(roi[::4, ::4]))
        peak = float(roi.max())
        thr = max(float(cfg.LASER_MIN_PEAK), bg + float(cfg.LASER_MIN_CONTRAST))
        if peak < thr:
            return dict(found=False, reason="no_peak", peak=peak, bg=bg, area=0, u=cx, v=cy)
        mask = roi >= thr
        area = int(mask.sum())
        if area > int(cfg.LASER_MAX_PIXELS):
            # 大片高光/反光，不是激光点（激光点在 165cm 处只有几个像素）。
            return dict(found=False, reason="too_big", peak=peak, bg=bg, area=area, u=cx, v=cy)
        if area < int(cfg.LASER_MIN_PIXELS):
            return dict(found=False, reason="too_small", peak=peak, bg=bg, area=area, u=cx, v=cy)
        ys, xs = np.nonzero(mask)
        w = roi[ys, xs].astype(np.float32) - thr
        total = float(w.sum())
        if total <= 0:
            return dict(found=False, reason="flat", peak=peak, bg=bg, area=area, u=cx, v=cy)
        # 加权质心：权重 = 灰度−阈值；坐标加 ROI 原点 (x0,y0) 回到全图坐标。
        return dict(found=True, reason="ok", peak=peak, bg=bg, area=area,
                    u=x0 + float((xs * w).sum() / total), v=y0 + float((ys * w).sum() / total))

    @staticmethod
    def _fixed_dict(nominal):
        return dict(found=True, updated=False, u=nominal[0], v=nominal[1],
                    peak=0.0, bg=0.0, area=0, reason="fixed", ms=0.0)

    def static_state(self):
        """fixed 模式的常量结果：光斑位置写死，不做任何图像运算。"""
        return self._fixed_dict(self.nominal)

    def process(self, gray, now=None):
        """每帧调用；fixed 模式恒返回标定常量，detect 模式内部按 LASER_INTERVAL_S 限频。

        限频逻辑：距上次实测不足 interval 时**直接沿用上次结果**（updated=False, ms=0），
        因此每帧调用的代价近似为零；真正重算时依次做跳变门限与平滑。
        """
        if self.mode == "fixed":
            return self.static_state()
        now = time.perf_counter() if now is None else float(now)
        if self._t is not None and (now - self._t) < self.interval:
            out = dict(self.last)                 # 沿用上次：位置不变，仅标记未更新
            out["updated"] = False
            out["ms"] = 0.0
            return out
        self._t = now
        g = np.asarray(gray)
        if g.ndim == 3 and g.shape[2] == 1:
            g = g[:, :, 0]
        started = time.perf_counter()
        res = self._detect(g)
        res["ms"] = (time.perf_counter() - started) * 1000.0
        res["updated"] = True
        if res["found"] and self._uv is not None and self.max_jump > 0:
            if abs(res["u"] - self._uv[0]) > self.max_jump or abs(res["v"] - self._uv[1]) > self.max_jump:
                # 单次跳太远：判为误检（高光/干扰物），保留上次位置。
                keep = dict(res)
                keep.update(found=True, reason="jumped", u=self._uv[0], v=self._uv[1])
                self.last = keep
                return keep
        if res["found"]:
            if self._uv is not None and 0.0 < self.alpha < 1.0:
                # 位置一阶低通（仅 detect 模式）；alpha=0 时关闭平滑，直接用最新质心。
                self._uv = (self._uv[0] + self.alpha * (res["u"] - self._uv[0]),
                            self._uv[1] + self.alpha * (res["v"] - self._uv[1]))
            else:
                self._uv = (res["u"], res["v"])
            res["u"], res["v"] = self._uv
        self.last = res
        return res



# ================================================================== 闭环决策
# 状态语义（给日志和上层判断用）
BOOT = "BOOT"        # 上电，等第一帧合法误差
COARSE = "COARSE"    # 大误差，大步快速逼近
FINE = "FINE"        # 小误差，小步逼近
SETTLE = "SETTLE"    # 进入死区，停止发指令
HOLD = "HOLD"        # 视觉失效，保持不动
FAULT = "FAULT"      # 链路/机械故障，停机不再发指令


def reference_distance_mm(result):
    """把参考点投回纸面，解二元一次方程，保留横放和竖放的物理尺寸对应关系。"""
    point = paper_offset(result)
    return math.hypot(*point) if point is not None else None


class RingStats:
    """从首次进入第一环开始统计，新一轮选题时重建，停止后保留读数。"""
    def __init__(self):
        self.peak = None
        self.total = self.outside = self.missing = 0
        self.yaw_pulses = 0

    def record(self, frame, drawing=False):
        field = 'circle_error' if drawing else 'ref_mm'
        radius = frame.get(field) if frame.get('valid') and not frame.get('hold') else None
        if radius is None:
            if drawing or self.total:
                self.missing += 1
            return
        if not drawing and not self.total and radius > 20.:
            return
        self.peak = max(self.peak or 0., radius)
        self.total += 1
        self.outside += int(radius > 20.)


class MotionFollow:
    """按实际下发节拍观察剩余偏差，避免在电机等待期间按视频帧数累加。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.error = 0.
        self.last_reverse = self.damp_until = -1e9
        self.pulses = 0
        self.extra = 0.
        self.lead = 0.
        self._sample = None
        self._rate = 0.

    def sample(self, error, captured, age, visible):
        """只预测连续两帧都在远离中心的分量，收敛和反向时不外推。"""
        previous, rate = self._sample, self._rate
        self.lead = self._rate = 0.
        if not visible or not 0 <= age <= self.cfg.FOLLOW_MAX_AGE_S:
            self.reset()
            return
        self._sample = (captured, error)
        if previous is None:
            return
        t, old = previous
        dt = captured-t
        if not .012 <= dt <= .10 or abs(error-old) > 12 or old*error < 0:
            return
        self._rate = (error-old)/dt
        if self._rate * rate <= 0 or self._rate*error <= 0:
            return
        speed = min(abs(self._rate), abs(rate))
        if speed >= 10:
            self.lead = min(self.cfg.FOLLOW_LEAD_PX, speed*(age+self.cfg.FOLLOW_LEAD_S),
                            abs(error)*.9)

    def observe(self, error, visible, age, turning):
        cfg = self.cfg
        enabled = (cfg.FOLLOW_ENABLED and visible and not turning
                   and 0 <= age <= cfg.FOLLOW_MAX_AGE_S
                   and cfg.DEADBAND_PX < abs(error) <= cfg.FOLLOW_MAX_ERROR_PX)
        if not enabled or error*self.error < 0:
            self.clear_correction()
        return enabled

    def clear_correction(self):
        self.error = self.extra = 0.
        self.pulses = 0

    def damping(self, now, reversing):
        """只按可执行的动作判断换向，等待中的重复帧不算新换向。"""
        window = self.cfg.FOLLOW_REVERSAL_S
        if reversing:
            if now-self.last_reverse <= window:
                self.damp_until = now+window
            self.last_reverse = now
        return now < self.damp_until

    def correction(self, error, ppp, gain, limit):
        cfg = self.cfg
        size = abs(error)
        base = size * ppp * min(1., max(gain, cfg.FOLLOW_GAIN))
        extra = self.lead * ppp
        if self.pulses and size <= .60*abs(self.error):
            extra = 0.
        elif self.pulses and size > cfg.DEADBAND_PX+1:
            # 若上一步后偏差收小 40% 或更多，立刻退回比例修正；
            # 否则按剩余比例连续衰减。偏差继续扩大时补偿本次增长的一部分。
            previous = abs(self.error)
            retain = min(1., max(0., (size/previous-.60)/.30))
            growth = max(0., size-previous)
            extra = retain * cfg.FOLLOW_CARRY * self.pulses + max(extra, .75 * ppp * growth)
        extra = min(extra, cfg.FOLLOW_EXTRA_LIMIT, 3*ppp*max(0., size-cfg.DEADBAND_PX))
        self.error, self.extra = error, extra
        self.pulses = min(limit, max(1, int(round(base+extra))))
        return self.pulses


class GimbalAim:
    """基于像素误差的两轴增量比例控制器 + 状态机。

    - 闭环输入 = ``result["dx"]/["dy"]``（靶心 − 光斑，见 `deviation`）；
    - 每帧只发一帧**相对位置**命令（0xFD、mode=0），单帧脉冲限幅；
      速度按误差排（远快近慢）、起停斜坡随指令下发，驱动器自己走完加/减速；
    - 状态机 ``BOOT / COARSE / FINE / SETTLE / HOLD / FAULT``；
    - 保护：离群拒收（``JUMP_REJECT_PX``）、死区（``DEADBAND_PX``）、指令限频
      （``COMMAND_INTERVAL_S``）、单帧限幅（``MAX_STEP_PULSES``）、发散看护（``DIVERGE_GUARD``）。

    本类**保持纯 Python（不 import maix）**，可在 PC 上离线仿真。
    控制律可整体替换：``controller(axis, error_px, now) -> 带符号脉冲数``，传 None 用内置比例律。
    """

    def __init__(self, cfg, controller=None):
        self.cfg = cfg
        self.controller = controller
        self.state = BOOT
        self.fault_reason = None
        self.last_command_time = {"yaw": -1e9, "pitch": -1e9}
        self.last = {"state": self.state, "dx": None, "dy": None,
                     "cmds": {"yaw": None, "pitch": None}}
        self._jump = {"yaw": 0, "pitch": 0}
        self._lost = 0
        self._busy_until = {"yaw": -1e9, "pitch": -1e9}
        self._capture_after = {"yaw": -1e9, "pitch": -1e9}
        self._direction = {"yaw": 0., "pitch": 0.}
        self._last_measurement_time = None
        self._previous_error = {'yaw': 0., 'pitch': 0.}
        self._follow = {name: MotionFollow(cfg) for name in ('yaw', 'pitch')}
        self._stops = []
        self._guard_error = {"yaw": None, "pitch": None}
        self._diverge = {"yaw": 0, "pitch": 0}
        self._gate = {"yaw": "-", "pitch": "-"}   # 最后一次没发指令的原因（排障用）
        self._tx = {"yaw": 0, "pitch": 0}         # 已下发指令计数（排障用）
        # 运行期可改的换算系数与方向：开机自标定直接写这里，不改磁盘配置。
        self.tuning = {
            "yaw": {"ppp": float(getattr(cfg, "PULSE_PER_PX_YAW", 3.67)),
                    "sign": float(getattr(cfg, "DIR_SIGN_YAW", 1))},
            "pitch": {"ppp": float(getattr(cfg, "PULSE_PER_PX_PITCH", 3.67)),
                      "sign": float(getattr(cfg, "DIR_SIGN_PITCH", 1))},
        }

    # ------------------------------------------------------------- 外部接口
    def fault(self, reason):
        """进入 FAULT：不再发任何指令，由上层决定是否复位。"""
        self.state = FAULT
        self.fault_reason = str(reason)
        print("[aim] FAULT: %s" % self.fault_reason)
        return self.state

    def reset(self):
        tuning = getattr(self, "tuning", None)
        self.__init__(self.cfg, self.controller)
        if tuning is not None:
            self.tuning = tuning          # 标定结果不能因为一次 reset 被抹掉
        self.state = BOOT
        self.fault_reason = None
        self._lost = 0
        self._jump = {"yaw": 0, "pitch": 0}
        self.last_command_time = {"yaw": -1e9, "pitch": -1e9}
        return self.state

    def update(self, result, now=0.0):
        """输入视觉 result，返回 ``cmds``；无效结果按状态机处理（HOLD）。"""
        now = float(now)
        self._stops = []
        if self.state == FAULT:
            return self._emit(None, None, {"yaw": None, "pitch": None})
        valid = bool(result and result.get("aim_valid") and
                     result.get("dx") is not None and result.get("dy") is not None)
        if not valid:
            return self._on_lost(now)
        dx, dy = float(result["dx"]), float(result["dy"])
        captured = float(result.get("captured_at", now))
        if not all(map(math.isfinite, (dx, dy, now, captured))) or captured > now:
            return self._on_lost(now)
        if self._last_measurement_time is not None:
            if captured <= self._last_measurement_time:
                return self._emit(dx, dy, {"yaw": None, "pitch": None})
            if captured-self._last_measurement_time > getattr(self.cfg, "AIM_HISTORY_MAX_GAP_S", .30):
                self._previous_error = {'yaw': 0., 'pitch': 0.}
                for follow in self._follow.values():
                    follow.reset()
                self._jump = {"yaw": 0, "pitch": 0}
                self._guard_error = {"yaw": None, "pitch": None}
                self._diverge = {"yaw": 0, "pitch": 0}
        self._last_measurement_time = self._captured_at = captured
        self._lost = 0
        visible = result.get('valid', True)
        for axis, error in (("yaw", dx), ("pitch", dy)):
            self._follow[axis].sample(error, captured, now-captured,
                                      visible and not result.get('turning', False))
            if self._busy_until[axis] > now and (abs(error) <= self._deadband() or error*self._direction[axis] < 0):
                self._stops.append(axis)
                self._busy_until[axis] = now
                self._capture_after[axis] = now
        deadband = self._deadband()
        if abs(dx) <= deadband and abs(dy) <= deadband:
            self._previous_error = {'yaw': 0., 'pitch': 0.}
            for follow in self._follow.values():
                follow.observe(0., visible, now-captured, False)
            self.state = SETTLE
            return self._emit(dx, dy, {"yaw": None, "pitch": None})
        coarse_px = float(getattr(self.cfg, "COARSE_PX", 0.0))
        self.state = COARSE if (coarse_px > 0 and max(abs(dx), abs(dy)) > coarse_px) else FINE
        cmds = {"yaw": self._axis_command("yaw", dx, now, result.get('turning', False), visible),
                "pitch": self._axis_command("pitch", dy, now, visible=visible)}
        self._previous_error = {'yaw': dx if visible else 0., 'pitch': dy if visible else 0.}
        return self._emit(dx, dy, cmds)

    def status_line(self):
        def fmt(cmd):
            if not cmd:
                return "-"
            return ("CCW" if cmd[0] else "CW") + "/%dp" % cmd[1]
        return ("[aim] state=%s dx=%s dy=%s yaw=%s pit=%s lost=%d tx=yaw:%d,pit:%d "
                "gate=yaw:%s,pit:%s tune=yaw:%.3f/%+d,pit:%.3f/%+d extra=%.1f/%.1f") % (
            self.last.get("state", self.state), self.last.get("dx"), self.last.get("dy"),
            fmt(self.last.get("cmds", {}).get("yaw")),
            fmt(self.last.get("cmds", {}).get("pitch")), self._lost,
            self._tx["yaw"], self._tx["pitch"],
            self._gate["yaw"], self._gate["pitch"],
            self.tuning["yaw"]["ppp"], self.tuning["yaw"]["sign"],
            self.tuning["pitch"]["ppp"], self.tuning["pitch"]["sign"],
            self._follow['yaw'].extra, self._follow['pitch'].extra)

    # ------------------------------------------------------------- 内部实现
    def _emit(self, dx, dy, cmds):
        out = {"state": self.state, "dx": dx, "dy": dy, "cmds": cmds, "stops": list(self._stops)}
        self.last = out
        return out

    def _deadband(self):
        return float(getattr(self.cfg, "DEADBAND_PX", 2.0))

    def _on_lost(self, now):
        for follow in self._follow.values():
            follow.reset()
        self._previous_error = {'yaw': 0., 'pitch': 0.}
        self._guard_error = {"yaw": None, "pitch": None}
        self._diverge = {"yaw": 0, "pitch": 0}
        self._lost += 1
        self.state = HOLD
        return self._emit(None, None, {"yaw": None, "pitch": None})

    def _mix(self, error):
        fine, coarse = self._deadband(), float(getattr(self.cfg, "COARSE_PX", 24.))
        if not getattr(self.cfg, "AIM_PROGRESSIVE", True):
            return float(abs(error) > coarse)
        return max(0., min(1., (abs(error)-fine)/max(.001, coarse-fine)))

    def _gain(self, axis, error):
        fine = float(getattr(self.cfg, "GAIN_"+axis.upper(), .3))
        coarse = float(getattr(self.cfg, "GAIN_COARSE", .65))
        if not 0 < fine <= 1 or not 0 < coarse <= 1:
            raise ValueError("gain must be in (0, 1]")
        return fine + self._mix(error)*(coarse-fine)

    def _speed(self, error):
        """远快近慢：目标角速度随误差线性上升，上下限夹住。

        单位是**电机轴**度/秒；有减速比时输出端按比例更慢。这里只管"想多快"，
        真正的 rpm/acc 换算在驱动层 `zdt.speed_profile`。
        """
        per_px = float(getattr(self.cfg, "AIM_DEG_S_PER_PX", 0.5))
        low = float(getattr(self.cfg, "AIM_MIN_DEG_S", 8.0))
        high = float(getattr(self.cfg, "AIM_MAX_DEG_S", 60.0))
        return max(low, min(high, abs(float(error))*per_px))

    def mark_stopped(self, now, axis=None):
        for name in ("yaw", "pitch") if axis is None else (axis,):
            self._follow[name].reset()
            self._busy_until[name] = now
            self._capture_after[name] = now
            self._direction[name] = 0.

    def _axis_command(self, axis, error, now, turning=False, visible=True):
        cfg = self.cfg
        follow = self._follow[axis]
        tracking = follow.observe(error, visible and self.controller is None,
                                  now-self._captured_at, turning)
        if self.state == FAULT:
            self._gate[axis] = "fault"
            return None
        # 离群拒收：单帧超大误差先当误检丢弃，连续若干帧才采信（防甩头）。
        jump = float(getattr(cfg, "JUMP_REJECT_PX", 0.0))
        if jump > 0 and abs(error) > jump:
            self._jump[axis] += 1
            if self._jump[axis] < int(getattr(cfg, "JUMP_CONFIRM_FRAMES", 3)):
                self._gate[axis] = "jump"
                return None
        else:
            self._jump[axis] = 0
        if abs(error) <= self._deadband():
            self._gate[axis] = "dead"
            return None
        fine = (cfg.FINE_TRACK_ENABLED and visible and not turning
                and abs(error) < cfg.COARSE_PX and self.controller is None)
        interval = cfg.FINE_INTERVAL_S if fine or tracking else cfg.COMMAND_INTERVAL_S
        if now - self.last_command_time[axis] < interval:
            self._gate[axis] = "interval"
            return None
        if getattr(cfg, "AIM_WAIT_MOTION", True) and (now < self._busy_until[axis] or self._captured_at <= max(self._busy_until[axis], self._capture_after[axis])):
            self._gate[axis] = "wait"
            return None
        damping = False
        if tracking:
            # 每次换向只记一次。处于抑制期时，先等图像更新再判断方向。
            if now < follow.damp_until and self._captured_at < self._busy_until[axis]+cfg.FOLLOW_SETTLE_S:
                self._gate[axis] = 'damp'
                return None
            damping = follow.damping(now, error*self._direction[axis] < 0)
        if getattr(cfg, "DIVERGE_GUARD", False):
            previous = self._guard_error[axis]
            if previous is not None:
                grew = abs(error) > abs(previous)*getattr(cfg, "DIVERGE_RATIO", 1.15)+getattr(cfg, "DIVERGE_MIN_PX", 4.)
                self._diverge[axis] = self._diverge[axis]+1 if grew and error*previous > 0 else 0
                if self._diverge[axis] >= getattr(cfg, "DIVERGE_CONFIRM_FRAMES", 6):
                    self.fault("diverge:"+axis)
                    return None
            self._guard_error[axis] = error
        tune = self.tuning[axis]
        sign = float(tune["sign"])
        max_pulses = int(getattr(cfg, "MAX_STEP_PULSES", 360))
        if self.controller is not None:
            output = self.controller(axis, float(error), now)
            if output is None or float(output) == 0:
                return None
            pulses = min(max_pulses, max(1, int(round(abs(float(output))))))
            ccw = float(output) * sign > 0
        else:
            ppp = float(tune["ppp"])
            if not math.isfinite(ppp) or ppp <= 0:
                self._gate[axis] = "scale"
                self.fault("invalid_scale:"+axis)
                return None
            gain = self._gain(axis, error)
            previous = self._previous_error[axis]
            if fine and previous*error > 0 and abs(previous) > self._deadband():
                gain = max(gain, min(1., cfg.FINE_GAIN_FLOOR))
            if damping:
                follow.clear_correction()
                pulses = min(max_pulses, max(1, int(round(abs(error)*ppp*cfg.FINE_GAIN_FLOOR))))
            elif tracking:
                pulses = follow.correction(error, ppp, gain, max_pulses)
            else:
                pulses = min(max_pulses, max(1, int(round(abs(error) * ppp * gain))))
            ccw = error * sign > 0
        if not math.isfinite(sign) or abs(sign) != 1:
            self._gate[axis] = "dir"
            self.fault("invalid_direction:"+axis)
            return None
        self._gate[axis] = "ok"
        self._tx[axis] += 1
        self.last_command_time[axis] = now
        # 速度按"误差大走得快、误差小走得慢"排，斜坡时间固定；驱动器自己完成
        # 加速—匀速—减速，一条指令就是一次完整动作，不会一顿一顿。
        ramp = cfg.TURN_RAMP_S if turning else float(getattr(cfg, "AIM_RAMP_S", 0.12))
        if tracking:
            ramp = cfg.FOLLOW_RAMP_S
        elif fine:
            ramp = cfg.FINE_RAMP_S
        rpm, acc = speed_profile(cfg.AIM_MAX_DEG_S if turning or tracking else self._speed(error), ramp)
        self._direction[axis] = error
        margin = cfg.FINE_MARGIN_S if fine else cfg.AIM_MOTION_MARGIN_S
        if tracking:
            margin = cfg.FOLLOW_MARGIN_S
        self._busy_until[axis] = now + estimate_move_seconds(
            pulses, rpm, acc, cfg.MOTOR_PULSES_PER_REV) + margin
        return ccw, pulses, rpm, acc



# ================================================================== 串口唯一所有者
class VisionControl:
    """识别 → 偏差 → 决策 → 下发。串口的唯一所有者（识别线程内调用）。

    职责边界：本类只做**决策**，任何 `link.move` / `link.stop` 都经 `apply_commands`
    与 `stop_motion` 走执行层；本类不直接写串口。
    """

    def __init__(self, cfg, link=None, aim=None, clock=None, calibrate=None, imu=None,
                 task_menu=False, chassis=None):
        self.cfg, self.link, self.aim = cfg, link, aim
        self._clock = clock if clock is not None else time
        self.detector = RectangleCenterDetector(cfg)
        self.laser = LaserSpotDetector(cfg) if cfg.ENABLE_LASER else None
        self.laser_static = self.laser is not None and self.laser.mode == 'fixed'
        self.laser_state = self.laser.static_state() if self.laser_static else None
        self.last_capture = -1e9
        self.stale_stopped = True
        self.control_source = 'vision'
        self.heading = HeadingReference(cfg, imu)
        self.commands = {'yaw': None, 'pitch': None}
        self._action_lock = threading.Lock()
        self._requested_action = None
        self._action = None
        self._action_steps = ()
        self._action_index = 0
        self._action_ready_at = 0.0
        self.task_menu = task_menu
        self.chassis = chassis
        self.circle = None
        self.task = None
        self.task_started = None
        self.task_found_s = None
        self.ring = RingStats()
        self.task_end = None
        self._manual_hold = task_menu or not getattr(cfg, 'AUTO_TRACK_ON_BOOT', True)
        self._cmd_prints = 0
        self._last_enable = -1e9        # 使能心跳：驱动器与应用同时上电时，第一帧可能丢
        # 开机自标定：拿到第一段稳定目标后自己走四步探针，测换算系数与方向。
        auto = bool(getattr(cfg, 'AUTO_CALIBRATE', False)) if calibrate is None else bool(calibrate)
        self._calib_done = task_menu or not (auto and link is not None and aim is not None)
        self._boot_search = (cfg.AUTO_SEARCH_ON_BOOT and self._calib_done and
                             not self._manual_hold and cfg.GIMBAL_CALIBRATED)
        self._resume_after = -1e9
        self._calib = None if self._calib_done else {
            'axis': 'yaw', 'phase': 'wait', 'points': [], 'n': 0, 'offset': 0,
            'center0': None, 'plus': None, 'back': None, 'minus': None,
            'ready': 0.0, 't0': self._clock.perf_counter(), 'result': {}}

    # ------------------------------------------------------------- 开机自标定
    def _calib_step(self, result, now, new_measurement):
        """四步探针状态机。返回 True 表示本帧归标定，不要再走追踪。

        每轴：正走 N → 回 → 反走 N → 回。位移由"靶心在画面里挪了多少像素"
        直接量出来，所以不依赖任何先验系数。中途丢目标就原路退回、保留原值。
        """
        c, cfg = self._calib, self.cfg
        started = now - c['t0']
        if c['phase'] == 'wait':
            if not (new_measurement and result and result.get('valid')
                    and not result.get('hold')):
                c['points'] = []
                if started > float(getattr(cfg, 'CAL_START_TIMEOUT_S', 8.0)):
                    print('[calib] %.0fs 内没拿到稳定目标，保留配置值' % started)
                    self._calib_done = True
                return True
            c['points'].append(self._calib_center(result))
            if len(c['points']) > int(cfg.CAL_VALID_FRAMES):
                c['points'].pop(0)
            if len(c['points']) < int(cfg.CAL_VALID_FRAMES):
                return True
            pts = c['points']
            spread = max(max(p[0] for p in pts)-min(p[0] for p in pts),
                         max(p[1] for p in pts)-min(p[1] for p in pts))
            if spread > float(cfg.CAL_STABLE_PX):
                return True
            c['center0'] = (sum(p[0] for p in pts)/len(pts),
                            sum(p[1] for p in pts)/len(pts))
            c['n'] = self._calib_probe_n(c['center0'], c['axis'])
            ok, wait = self._calib_send(c['axis'], True, c['n'], now)
            if not ok:
                self._calib_done = True
                return True
            c['offset'] = c['n']
            c['phase'] = 'plus'
            c['ready'] = now + wait
            print('[calib] %s 探针 n=%d (%.1f°)' %
                  (c['axis'], c['n'], c['n']*360.0/float(cfg.MOTOR_PULSES_PER_REV)))
            return True
        if now < c['ready']:
            return True
        if now - c['ready'] > float(getattr(cfg, 'CAL_TIMEOUT_S', 2.0)):
            self._calib_abort('等测量超时', now)
            return True
        if not new_measurement:
            return True
        if not (result and result.get('valid') and not result.get('hold')):
            return True                      # 这一帧没量到，等下一帧，超时再放弃
        # 只认"运动结束后才曝光"的帧：否则可能拿运动前的旧位置算位移
        captured = float(result.get('captured_at', now))
        if captured < c['ready'] - 0.02:
            return True
        center = self._calib_center(result)
        phase = c['phase']
        if phase == 'plus':
            c['plus'] = center
            ok, wait = self._calib_send(c['axis'], False, c['n'], now)
            c['offset'], c['phase'] = 0, 'back'
        elif phase == 'back':
            c['back'] = center
            ok, wait = self._calib_send(c['axis'], False, c['n'], now)
            c['offset'], c['phase'] = -c['n'], 'minus'
        elif phase == 'minus':
            c['minus'] = center
            ok, wait = self._calib_send(c['axis'], True, c['n'], now)
            c['offset'], c['phase'] = 0, 'return'
        else:
            self._calib_compute(c['axis'])
            self._calib_next_axis(now)
            return True
        if not ok:
            self._calib_done = True
            return True
        c['ready'] = now + wait
        return True

    def _calib_center(self, result):
        if result.get('raw_u') is not None and result.get('raw_v') is not None:
            return float(result['raw_u']), float(result['raw_v'])
        return float(result['u']), float(result['v'])

    def _calib_probe_n(self, center, axis):
        """按靶心到边缘的余量定探针幅度：假设最坏 1 脉冲走 4px，别把靶纸推出去。"""
        u, v = center
        margin = (min(u, self.cfg.CAMERA_W-u) if axis == 'yaw'
                  else min(v, self.cfg.CAMERA_H-v))
        return max(8, min(int(self.cfg.CAL_PROBE_PULSES), int(margin*0.6/4.0)))

    def _calib_send(self, axis, ccw, pulses, now):
        self.link.enable(axis, now=now)     # 探针前先确保该轴使能
        rpm, acc = speed_profile(float(self.cfg.CAL_PROBE_DEG_S),
                                 float(self.cfg.CAL_RAMP_S))
        ok, _failed, _applied = apply_commands(
            self.link, self.aim, {axis: (ccw, pulses, rpm, acc)}, now, acc)
        wait = estimate_move_seconds(pulses, rpm, acc,
                                     self.cfg.MOTOR_PULSES_PER_REV) + float(self.cfg.CAL_SETTLE_S)
        return ok, max(0.05, wait)

    def _calib_abort(self, reason, now):
        """中止：把还在偏移上的探针原路退回，未测的轴保留配置值。"""
        c = self._calib
        if c is None:
            return
        offset = int(c.get('offset', 0))
        if offset:
            self._calib_send(c['axis'], offset < 0, abs(offset), now)
        print('[calib] 中止（%s）：%s offset=%d' % (reason, c['axis'], offset))
        self._calib_next_axis(now)

    def _calib_compute(self, axis):
        c = self._calib
        comp = 0 if axis == 'yaw' else 1
        start = c['center0'][comp]
        d_plus = c['plus'][comp]-start
        d_minus = c['minus'][comp]-start
        travel = abs(d_plus)+abs(d_minus)
        back = abs(c['back'][comp]-start) if c['back'] is not None else float('nan')
        if travel < 6.0:
            print('[calib] %s 位移只有 %.1fpx，结果不可信，保留配置值' % (axis, travel))
            return
        k = 2.0*c['n']/travel
        sign = 1 if d_plus < 0 else -1
        fov = _implied_fov(k, self.cfg)
        print('[calib] %s Δ+=%+.1fpx Δ-=%+.1fpx 回程=%.1fpx → K=%.4f DIR=%+d 视场≈%.0f°'
              % (axis, d_plus, d_minus, back, k, sign, fov))
        if not (0.02 <= k <= 30.0) or not (10.0 <= fov <= 130.0):
            print('[calib] %s 数值不合理（K 或视场超界），保留配置值' % axis)
            return
        self.aim.tuning[axis]['ppp'] = k
        self.aim.tuning[axis]['sign'] = sign
        c['result'][axis] = (k, sign)

    def _calib_next_axis(self, now):
        c = self._calib
        if c['axis'] == 'yaw':
            c.update(axis='pitch', phase='wait', points=[], offset=0,
                     center0=None, plus=None, back=None, minus=None,
                     ready=0.0, t0=now)
            return
        self._calib_done = True
        parts = ['%s K=%.4f DIR=%+d' % (a, v[0], v[1]) for a, v in sorted(c['result'].items())]
        print('[calib] 完成：' + (' | '.join(parts) if parts else '两轴都没测出，保留配置值'))
        if parts:
            print('[calib] 可写入 config：' + '  '.join(
                'PULSE_PER_PX_%s=%.4f DIR_SIGN_%s=%+d' %
                (a.upper(), v[0], a.upper(), v[1]) for a, v in sorted(c['result'].items())))

    def request_action(self, name, pressed_at=None):
        """May be called from the camera/touch thread; UART work stays in this worker."""
        if name not in ('search', 'self_test', 'stop', 'Q1', 'Q2', 'Q3', 'Q4', 'Q5', 'Q6'):
            raise ValueError('unknown gimbal action: ' + str(name))
        if name == 'Q1' and self.chassis is None:
            return
        stamp = self._clock.perf_counter() if pressed_at is None else pressed_at
        with self._action_lock:
            if self._requested_action is None or self._requested_action[0] != 'stop':
                self._requested_action = (name, stamp)

    def _take_action(self):
        with self._action_lock:
            name, self._requested_action = self._requested_action, None
        return name or (None, None)

    def _start_request(self, name, stamp, now):
        if self.task and self.ring.total:
            print('[ring] %s peak=%.1fmm outside=%d/%d missing=%d' %
                  (self.task, self.ring.peak, self.ring.outside, self.ring.total, self.ring.missing))
        if self.circle and self.circle.start is not None:
            print('[circle] planned=%.1f estimated=%s' %
                  (self.circle.sample(now)[0], self.circle.measured))
        self.circle = None
        self.task = self.task_started = self.task_found_s = self.task_end = None
        if name.startswith('Q'):
            self.ring = RingStats()
            self.task, self.task_started = name, stamp
            if name == 'Q6':
                baseline = self.chassis.timing.predict_finish_ms(1) if self.chassis else None
                try:
                    lead = self.cfg.CIRCLE_FINISH_LEAD_S if self.chassis else 0.
                    self.circle = Circle(self.cfg, baseline, lead)
                except (TypeError, ValueError, OverflowError):
                    self._start_action('stop', now)
                    self.task_end = 'BAD CIRCLE CONFIG'
                    return
            self._start_action('search', now)
            if not self._action:
                self.task_end = 'DISABLED'
                self._manual_hold = True
        else:
            self._start_action(name, now)

    def _end_search(self, reason, now):
        if not self._stop_motion(now):
            return
        self.heading.reset()
        self._action = None
        self._manual_hold = True
        self.task_end = reason
        self.aim.update({'aim_valid': False}, now=now)
        print('[gimbal] %s %s' % (self.task or 'search', reason))

    def _start_action(self, name, now):
        self._boot_search = False
        self.heading.reset()
        if not self._stop_motion(now):
            return
        self.stale_stopped = True
        self._action = None
        if name == 'stop':
            self._manual_hold = True
            self.aim.update({'aim_valid': False}, now=now)
            return
        self._manual_hold = False
        if not getattr(self.cfg, 'GIMBAL_CALIBRATED', False):
            print('[gimbal] %s ignored: GIMBAL_CALIBRATED=False' % name)
            return
        ppr = int(self.cfg.MOTOR_PULSES_PER_REV)
        angle = float(self.cfg.SEARCH_ANGLE_DEG if name == 'search' else self.cfg.SELF_TEST_ANGLE_DEG)
        ratio = float(self.cfg.YAW_GEAR_RATIO) if name == 'search' else 1.
        if (ppr <= 0 or not 0 < angle <= (90 if name == 'search' else 60)
                or not math.isfinite(ratio) or ratio <= 0):
            self.aim.fault('invalid_action_angle')
            return
        pulses = round(ppr * ratio * angle / 360.0)
        if not 0 < pulses <= 0xffffffff:
            self.aim.fault('invalid_action_pulses')
            return
        if name == 'search':
            # 四条独立相对位移，中心点有独立停稳和观测机会。
            self._action_steps = tuple(('yaw', left, pulses)
                                       for left in (True, False, False, True))
            self.detector.reset()
        else:
            self._action_steps = (('yaw', True, pulses), ('yaw', False, 2*pulses),
                                  ('yaw', True, pulses), ('pitch', True, pulses),
                                  ('pitch', False, 2*pulses), ('pitch', True, pulses))
        self._action = name
        self._action_index = 0
        self._action_ready_at = now
        self.aim.update({'aim_valid': False}, now=now)
        print('[gimbal] %s started, angle=%.1f deg' % (name, angle))

    def _search_limit(self):
        return getattr(self.cfg, 'TASK_SEARCH_LIMITS', {}).get(self.task, self.cfg.TASK_SEARCH_S)

    def _advance_action(self, result, now):
        if self.task:
            if now - self.task_started >= self._search_limit():
                self._end_search('TIMEOUT', now)
                return
            if result is not None and result['captured_at'] < self.task_started:
                return  # 按下前采到的画面不计入本题
        if self._action == 'search' and result and result.get('valid') and not result.get('hold'):
            if not self._stop_motion(now):
                return
            self._action = None
            if self.task:
                self.task_found_s = now - self.task_started
                print('[task] %s found %.3fs' % (self.task, self.task_found_s))
            self.aim.reset()
            self._resume_after = now
            self.stale_stopped = True
            if result.get('aim_valid'):
                self.heading.correct(result, now, self.aim.tuning['yaw'])
            print('[gimbal] target acquired; tracking')
            return
        if self._action == 'search' and result is None:
            # 没有新画面时不能开始下一段。摄像头断流时中止本次搜索。
            if self._action_index and now-self.last_capture > self.cfg.RESULT_MAX_AGE_S:
                self._end_search('CAMERA STALE', now)
            return
        if now < self._action_ready_at:
            return
        if self._action_index >= len(self._action_steps):
            if self.task:
                return  # 扫完仍在原点观察，直至本题搜索时限到期
            print('[gimbal] %s complete' % self._action)
            self._manual_hold = self._action != 'search'
            self._action = None
            return
        axis, ccw, pulses = self._action_steps[self._action_index]
        rpm, acc = int(self.cfg.MANUAL_RPM), int(self.cfg.MANUAL_ACC)
        if self.task:
            acc = self.cfg.TASK_SCAN_ACC
        if not 0 < rpm <= 5000 or not 0 < acc <= 255:
            self.aim.fault('invalid_manual_speed')
            self._stop_motion(now)
            return
        ok, _, applied = apply_commands(self.link, self.aim,
                                         {axis: (ccw, pulses, rpm, acc)}, now, acc)
        if not ok:
            self._action = None
            return
        self.commands.update(applied)
        self._action_index += 1
        settle = self.cfg.TASK_SETTLE_S if self.task else self.cfg.MANUAL_SETTLE_S
        self._action_ready_at = (now + estimate_move_seconds(pulses, rpm, acc,
                                 self.cfg.MOTOR_PULSES_PER_REV) + settle)

    def process(self, gray, captured_at):
        started = self._clock.perf_counter()
        result = self.detector.process(gray, timestamp=captured_at)
        detected = self._clock.perf_counter()
        if self.laser is not None and not self.laser_static:
            self.laser_state = self.laser.process(gray, captured_at)
        dv = deviation(self.laser_state, result, use_raw=self.cfg.AIM_USE_RAW) if self.laser_state else None
        if dv is not None:
            result.update(laser_u=self.laser_state['u'], laser_v=self.laser_state['v'], dx=dv[0], dy=dv[1])
            point = paper_offset(result)
            result['paper_xy'] = point
            result['ref_mm'] = math.hypot(*point) if point is not None else None
        result['aim_valid'] = dv is not None
        output = self.accept_result(result, captured_at)
        return dict(result=output, detector_result=result,
                    laser=dict(self.laser_state) if self.laser_state else None,
                    captured_at=captured_at, completed_at=self._clock.perf_counter(),
                    detect_ms=(detected-started)*1000, status=self.status())

    def accept_result(self, result, captured_at, now=None):
        now = self._clock.perf_counter() if now is None else float(now)
        captured_at = float(captured_at)
        fresh = (math.isfinite(now) and math.isfinite(captured_at) and
                 0 <= now-captured_at <= self.cfg.RESULT_MAX_AGE_S and captured_at > self.last_capture)
        output = dict(result) if fresh else dict(valid=False, aim_valid=False, stage='stale')
        output.update(captured_at=captured_at, age_s=now-captured_at)
        if fresh:
            self.last_capture = captured_at
        self._control(output, now, new_measurement=fresh)
        if self.task_found_s is not None and not self.task_end and self.aim.state != FAULT:
            if self.circle is None or self.circle.start is not None:
                self.ring.record(output, drawing=self.circle is not None)
            yaw = self.commands.get('yaw')
            if yaw:
                self.ring.yaw_pulses += yaw[1] if yaw[0] else -yaw[1]
        if self.ring.total:
            output.update(ref_peak_mm=self.ring.peak, outside=self.ring.outside,
                          measured=self.ring.total, missing=self.ring.missing,
                          yaw_sent=self.ring.yaw_pulses)
        output.update(aim_state=self.aim.state if self.aim else None, cmds=dict(self.commands),
                      control_source=self.control_source, task=self.task,
                      found_s=self.task_found_s, task_end=self.task_end)
        return output

    def idle(self):
        self._control(None, self._clock.perf_counter(), new_measurement=False)

    def status(self):
        if self.aim is not None and self.aim.state == 'FAULT':
            return 'FAULT'
        if self.chassis is not None:
            car = self.chassis
            if car.message:
                return car.message
            if car.task == 'Q1' or (car.task in ('Q4', 'Q5', 'Q6') and self.task_found_s is not None):
                return car.status() + (' ' + self.aim.state if car.task != 'Q1' else '')
        if not self._calib_done:
            return 'CALIB'
        if self.task:
            if self.task_end:
                return '%s %s' % (self.task, self.task_end)
            if self.task_found_s is None:
                left = max(0., self._search_limit() - (self._clock.perf_counter()-self.task_started))
                return '%s SEARCH %.1fs' % (self.task, left)
            if self.circle:
                return 'Q6 BENCH ' + ('DRAW' if self.circle.start is not None else 'ALIGN')
            return '%s FOUND %.2fs  %s' % (self.task, self.task_found_s, self.aim.state)
        if self.task_menu and self._manual_hold:
            if self.chassis is not None:
                return 'SELECT  Q1 - Q6' if self.aim else 'SELECT  Q1'
            return 'SELECT  Q2 - Q6' if self.aim else 'VISION ONLY'
        return self._action.upper() if self._action else (self.aim.state if self.aim else 'vision')

    def _stop_motion(self, now, axis=None):
        """停机（实现在执行层 `stop_motion`）。False = 停机失败，调用方必须终止决策链。"""
        return stop_motion(self.link, self.aim, now, axis)

    def _control(self, result, now, new_measurement):
        self.commands = {'yaw': None, 'pitch': None}
        if new_measurement:
            self.control_source = 'vision'
        requested, pressed_at = self._take_action()
        car = self.chassis
        if car is not None:
            if requested == 'stop':
                car.stop()
            elif requested and requested.startswith('Q'):
                if requested == 'Q1' and not self._manual_hold and self.aim is not None:
                    self._start_request('stop', pressed_at, now)
                if self.aim is not None and self.aim.state == FAULT:
                    car.stop('FAULT')
                    return
                car.select(requested, now, pressed_at)
                if not car.task:
                    if self.aim is not None:
                        self._start_request('stop', now, now)
                    return
                if requested == 'Q1':
                    requested = None
        self._gimbal_control(result, now, new_measurement, requested, pressed_at)
        if car is None:
            if self.circle and not self.task_end and self.task_found_s is not None:
                self._bench_circle(result if new_measurement else None, now)
            return
        if not car.task:
            return
        if car.task != 'Q1' and (not self.aim or self.aim.state == FAULT or self.task_end):
            car.stop(self.task_end or 'NO GIMBAL')
            return
        reason = car.poll(now, result if new_measurement else None, self.task_found_s is not None)
        if self.circle and not reason and car.phase == 'RUN':
            self.circle.begin(now)
            self.circle.correct(now, car.timing)
        if reason:
            if self.circle and reason.startswith('DONE'):
                reason += ' PLAN %.0f' % self.circle.sample(now)[0]
            tracking = car.task != 'Q1'
            car.stop(reason)
            if tracking:
                self._start_request('stop', now, now)
                self.commands = {'yaw': None, 'pitch': None}

    def _bench_circle(self, result, now):
        circle = self.circle
        if self.aim.state == FAULT:
            return
        if circle.start is None:
            if now-self.task_started >= self.cfg.CHASSIS_WAIT_S:
                self._end_search('ALIGN TIMEOUT', now)
            elif result and result.get('circle_ready'):
                circle.begin(now)
        elif now-circle.last_valid >= self.cfg.CHASSIS_LOST_S:
            self._end_search('LOST', now)
        elif now-circle.start >= circle.period + self.cfg.CIRCLE_FINISH_LEAD_S:
            self._end_search('BENCH END', now)

    def _gimbal_control(self, result, now, new_measurement, requested, pressed_at):
        link, aim = self.link, self.aim
        if link is None or aim is None:
            return
        # FAULT before poll: even E2 re-enable is forbidden once motion is faulted.
        if aim.state == 'FAULT':
            return
        if self.task_menu and requested == 'stop':
            self._start_request('stop', pressed_at, now)
            return
        if self.task_menu and self._manual_hold and requested is None:
            return  # 选题待机期间不发送使能心跳
        # 使能心跳：驱动器上电比应用慢时，开机那一帧 F3 会丢，之后永远不动。
        # 每 2s 补一次，代价可忽略；收不到回帧也不影响（开环发令）。
        if now - self._last_enable > 2.0:
            self._last_enable = now
            if link.enable(now=now) is False:
                self._stop_motion(now)
                aim.fault('enable_failed')
                return
        feedback = link.poll(now)
        if feedback and feedback.get('fault'):
            self._stop_motion(now)
            aim.fault('link:%s' % feedback.get('reason'))
            return
        if requested is None and self._boot_search and new_measurement:
            self._boot_search = False
            if not result.get('valid') or result.get('hold'):
                requested = 'search'
        if requested is not None:
            if not self._calib_done:
                self._calib_abort('按键打断', now)
                self._calib_done = True
            self._start_request(requested, pressed_at, now)
            if aim.state == 'FAULT':
                return
        if self.circle and not self.task_end and result is not None:
            if new_measurement and result['captured_at'] >= self.task_started:
                self.circle.target(result, now)
            else:
                self.circle.aligned = 0
        if self._action is not None:
            self.control_source = self._action
            self._advance_action(result if new_measurement else None, now)
            return
        if self._manual_hold:
            aim.update({'aim_valid': False}, now=now)
            return
        if not getattr(self.cfg, 'GIMBAL_CALIBRATED', True):
            if not self.stale_stopped:
                self._stop_motion(now)
            self.stale_stopped = True
            aim.update({'aim_valid': False}, now=now)
            return
        if not self._calib_done:
            if self._calib_step(result, now, new_measurement):
                return
        if not new_measurement:
            if (result is not None and result.get('stage') == 'stale' or
                    now-self.last_capture > self.cfg.RESULT_MAX_AGE_S):
                self.heading.reset()
                if not self.stale_stopped:
                    if not self._stop_motion(now):
                        return
                    aim.update({'aim_valid': False}, now=now)
                    self.stale_stopped = True
            return
        if result.get('captured_at', now) <= self._resume_after:
            return
        measurement = result
        result, self.control_source = self.heading.correct(
            result, now, aim.tuning['yaw'], max(aim._busy_until['yaw'], self._resume_after + .03))
        if not result or not result.get('aim_valid'):
            if self.circle:
                measurement['aim_valid'] = False
                self.circle.aligned = 0
            if not self.stale_stopped:
                if not self._stop_motion(now):
                    return
            self.stale_stopped = True
        else:
            self.stale_stopped = False
        if aim.state == 'FAULT':
            return
        output = aim.update(result or {'aim_valid': False}, now=now)
        if aim.state == 'FAULT':
            self._stop_motion(now)
            return
        for axis in output.get('stops', ()):
            if not self._stop_motion(now, axis):
                return
        # 顺序（stops 先、cmds 后）与失败路径是不可变的时序约定。
        ok, _failed, applied = apply_commands(link, aim, output['cmds'], now, self.cfg.ACC_TRACK)
        if not ok:
            return
        self.commands.update(applied)
        if applied and self._cmd_prints < 5:
            self._cmd_prints += 1
            print('[aim] send %s' % applied)


# ================================================================== 主循环
def _capture_loop(cfg, clock, app, image, state, build_id):
    cam, worker, controller, preview = (state[k] for k in ('camera', 'worker', 'controller', 'preview'))
    capture_rate = FrameRate()
    last_log = clock.perf_counter()
    read_times, draw_times, loop_times = [], [], []
    poller = FramePoller(cam, image, getattr(cfg, 'LENS_CORR', False),
                         getattr(cfg, 'LENS_STRENGTH', 1.5), clock)
    buttons = state.get('buttons')
    # 按 CAPTURE_MAX_FPS 排节拍，实际相机帧率较低时 read 仍可能等待。
    #   `loop=` 从 sleep 之后开始计，量到的仍是"真正干活的时间"。
    cap_fps = float(getattr(cfg, 'CAPTURE_MAX_FPS', 0) or 0)
    interval = (1.0 / cap_fps) if cap_fps > 0 else 0.0
    next_at = clock.perf_counter()
    while not app.need_exit():
        if interval > 0:
            now0 = clock.perf_counter()
            if next_at > now0:
                time.sleep(min(interval, next_at - now0))
            else:
                next_at = now0          # 落后了就重新对齐，不追帧
            next_at += interval
        started = clock.perf_counter()
        if buttons is not None:
            action = buttons.poll(started)
            if action is not None:
                controller.request_action(action, started)
        gray, captured, read_ms = poller.poll()
        if worker.error is not None:
            raise RuntimeError('vision worker failed: ' + worker.error)
        if gray is None:
            if not cfg.VISION_ASYNC:
                controller.idle()
            continue
        read_times.append(read_ms)
        capture_rate.record(captured)
        worker.submit(gray, captured)
        now = clock.perf_counter()
        snapshot, fps, _ = worker.snapshot(now)
        if worker.error is not None:
            raise RuntimeError('vision worker failed: ' + worker.error)
        result, laser, age = display_result(snapshot, now, cfg.RESULT_MAX_AGE_S)
        if preview.due(now):
            t_draw = clock.perf_counter()
            try:
                # 这里只投递（≤1ms）；标注/letterbox/show 都在显示线程，见 output.Preview。
                view = aligned_frame(snapshot, gray, result)
                draw_preview(cfg, preview, view, result, laser, age, fps,
                             snapshot['status'] if snapshot else 'waiting', now,
                             owned=view is not gray)
            except Exception as exc:
                # 绘制/转换错误属于显示，绝不能升级成电机错误。
                preview.enabled = False
                print('[preview] render disabled: %s' % exc)
            draw_times.append((clock.perf_counter()-t_draw)*1000)
        loop_times.append((clock.perf_counter()-started)*1000)
        now = clock.perf_counter()
        if now-last_log >= cfg.LOG_INTERVAL:
            capture_fps, _ = capture_rate.values(now)
            display_fps, low1 = preview.rate.values(now)
            avg, p95, worst, n = preview.take_show_stats()
            paint_avg = preview.take_paint_stats()[0]
            mean = lambda values: float(np.mean(values)) if values else 0.
            loop_avg = mean(loop_times)
            detector_result = snapshot.get('detector_result', snapshot['result']) if snapshot else {}
            print(perf_line(build_id, capture_fps, display_fps, low1, fps, result,
                             mean(read_times), mean(draw_times), loop_avg, avg, p95, worst, n, age,
                             preview.shown, preview.dropped, worker.dropped,
                             detector_result=detector_result, paint_avg=paint_avg))
            metrics = worker.metrics(now)
            print('[throughput] valid_fps=%.1f valid_low1=%.1f worker_p95=%.1fms' %
                  (metrics['valid_fps'], metrics['valid_low1'], metrics['worker_p95_ms']))
            if state['aim'] is not None:
                print(state['aim'].status_line())
                print('[heading] source=%s' % controller.control_source)
            if p95 > 100:
                preview.warn_slow_once(p95)
            if loop_avg > MAIN_LOOP_SLOW_MS:
                print('[preview] main loop slow: loop=%.0fms（不含 show）；看 read= 是否偏大' % loop_avg)
            last_log = now
            read_times.clear(); draw_times.clear(); loop_times.clear()


def _release(state):
    errors = []
    def close(resource):
        if resource is not None and hasattr(resource, 'close'):
            try:
                resource.close()
            except Exception as exc:
                errors.append(exc)
    worker = state.get('worker')
    close(worker)
    if worker is None or worker.thread is None or not worker.thread.is_alive():
        close(state.get('chassis'))
        link = state.get('link')
        if link is not None:
            # 退出停机也走执行层入口：`stop_motion` 内部已捕获异常并回报 False。
            if stop_motion(link, None, time.perf_counter()) is False:
                errors.append(RuntimeError('stop on exit failed'))
        close(link)
    close(state.get('imu'))
    close(state.get('preview'))
    close(state.get('camera'))
    if errors:
        raise RuntimeError('cleanup: ' + '; '.join(map(str, errors)))


def run():
    # 兜底：绕过 main.py 直接调 run()（单文件版/其它入口）时同样关掉内置图传。
    os.environ.setdefault("MAIXVISION", "0")
    from config import Config
    cfg, clock = Config, time
    state = dict(camera=None, link=None, aim=None, worker=None, controller=None, preview=None)
    try:
        from maix import app, camera, image
        cv2.setNumThreads(cfg.OPENCV_THREADS)
        cam = state['camera'] = camera.Camera(cfg.CAMERA_W, cfg.CAMERA_H,
                                             image.Format.FMT_GRAYSCALE,
                                             fps=cfg.CAMERA_FPS, buff_num=cfg.CAMERA_BUFFERS)
        cam.skip_frames(cfg.SKIP_FRAMES)
        if cfg.ENABLE_GIMBAL:
            link = state['link'] = StepperLink(cfg, clock=clock)
            aim = state['aim'] = GimbalAim(cfg)
            if not cfg.TASK_MENU and link.enable() is False:
                aim.fault('enable_failed')
            print('[gimbal] configured yaw=%s(ID%d) pitch=%s(ID%d) acc=%d' %
                  (cfg.YAW_DEV, cfg.ADDR_YAW, cfg.PITCH_DEV, cfg.ADDR_PITCH, cfg.ACC_TRACK))
        preview = state['preview'] = Preview(cfg, clock=clock)
        if getattr(cfg, 'ENABLE_TOUCH_BUTTONS', False) and preview.enabled:
            try:
                state['buttons'] = TouchButtons(preview.width, preview.height, task_menu=cfg.TASK_MENU)
                preview.buttons = state['buttons']
            except Exception as exc:
                print('[touch] unavailable: %s' % exc)
        state['imu'] = CameraIMU.open(cfg, clock) if cfg.ENABLE_GIMBAL else None
        if cfg.TASK_MENU and cfg.CHASSIS_ENABLE:
            try:
                state['chassis'] = Chassis.open(cfg)
            except Exception as exc:
                print('[car] unavailable: %s' % exc)
                state['chassis'] = Chassis(cfg, None)
        controller = state['controller'] = VisionControl(cfg, state['link'], state['aim'],
                                                        clock=clock, imu=state['imu'], task_menu=cfg.TASK_MENU,
                                                        chassis=state.get('chassis'))
        worker = state['worker'] = LatestFrameWorker(controller.process, controller.idle,
                                                    cfg.VISION_ASYNC, clock=clock)
        print('[rect-center] %s search_width=%d tape=%.0fmm edge=%d refine=%d track_radius=%d '
              'display_width=%d display_fps=%d' %
              (BUILD_ID, cfg.SEARCH_WIDTH, cfg.BLACK_FRAME_MM, cfg.EDGE_SAMPLES,
               cfg.REFINE_RADIUS, cfg.TRACK_RADIUS, preview.render_width, cfg.SHOW_FPS))
        print('[preview] async=%s canvas=%dx%d' % (cfg.SHOW_ASYNC, preview.render_width, preview.render_height))
        print('[vision] latest-frame worker=%s max_result_age=%.0fms capture_max_fps=%d'
              % (cfg.VISION_ASYNC, cfg.RESULT_MAX_AGE_S*1000, int(getattr(cfg, 'CAPTURE_MAX_FPS', 0))))
        _capture_loop(cfg, clock, app, image, state, BUILD_ID)
    finally:
        _release(state)
'''

# ===== vision  (vision/__init__.py) =====
_MOD_SRC['vision'] = r'''
"""vision 包：四个分层 + 一个设备驱动，目录结构即分层结构。

    ① poll.py     轮询层  取帧 → 灰度 → 帧率 → 识别线程
    ② algo.py     算法层  纯函数：几何 / 采样模板 / 四边形判据 / 偏差
    ③ logic.py    逻辑层  结果契约 / 检测器（提案-验证-精修） / 闭环决策 / 主循环
    ④ output.py   执行层  绘制 / 屏幕 / 下发入口 —— 唯一允许产生副作用处
       zdt.py     驱动层  张大头 ZDT 步进：协议帧 + 双串口链路（只管收发，不做决策）

`zdt` 是 `output` 的下层：电机怎么说话只有它知道；`output` 只决定"该不该发、发什么"。
其它模块要转云台，一律通过 `zdt.StepperLink` 的 enable / move / speed / stop，
不允许自己拼协议帧、也不允许直接开串口。

依赖方向单向，不可反向：

    poll  ←──  algo  ←──  zdt
      ↑                    ↑
      └────────  output ←──┘
                   ↑
                 logic

    logic  → {poll, algo, output, zdt}    output → {poll, algo, zdt}
    zdt    → {}                           algo   → {}          poll → {}

`main.py`（应用根目录）也属逻辑层，只做路径引导后转交 `logic.run`。

本文件只作包标记（`app.yaml` 打包与 `check_app.py` 的 C3 都要求它存在），
不 re-export 任何符号 —— 需要什么直接 `from vision.xxx import yyy`，
依赖关系在 import 行上一眼可见，也不会出现"改了模块忘了改这里"的隐式入口。
"""
'''

# ===== target_api  (target_api.py) =====
_MOD_SRC['target_api'] = r'''
"""25Efork 视觉能力对外 API —— 识别黑框 / 追踪靶心中心（B 轨）。

把工程内部的「检测器 + 追踪器 + 光斑偏差 + 云台闭环」收成一层稳定门面，
**不同小问直接 import 就能用**，不必关心内部模块路径与参数。

──────────────────────────────── 两个核心 API ────────────────────────────────

① 识别黑框（**无状态**，每帧独立、全图搜索，适合"取一次框"）::

    from target_api import detect_black_frame

    res = detect_black_frame(gray)      # gray: numpy uint8 或 MaixPy image
    if res:                             # res 为真 = 识别到（见"返回值"）
        print(res.center)               # (u, v)
        print(res.quad)                 # 外框四角 (4,2)

② 追踪中心（**有状态**，ROI 跟踪 + 速度外推 + 失锁自动重捕获，适合连续视频流）::

    from target_api import CenterTracker

    tracker = CenterTracker()
    while True:
        res = tracker.track(gray)
        if res:
            print(res.u, res.v, res.stage)     # stage: plane_frame / no_black_frame

函数式快捷用法（内部持有一个默认追踪器，小问里一行搞定）::

    from target_api import track_center, reset
    res = track_center(gray)             # 等价于 CenterTracker().track()，实例复用
    reset()                              # 换场景/重开一题时清状态

──────────────────────────────── 可选：激光偏差与云台 ────────────────────────────────

需要"光斑到靶心的偏差"或"自动瞄准"的小问::

    tracker = CenterTracker(with_laser=True)     # res 额外带 laser_u/v、dx、dy
    res = tracker.track(gray)
    print(res.dx, res.dy)                        # dx = 靶心 − 光斑（正=靶心在光斑右侧）

    from target_api import AimLoop               # 完整闭环（会驱动电机，谨慎）
    loop = AimLoop()                             # 需已完成开环标定，见 README
    loop.step(frame)                             # 内部：追踪 → 偏差 → 发脉冲
    loop.stop()

──────────────────────────────── 返回值 ────────────────────────────────

统一返回 ``Result``（dict 子类，支持 ``res["u"]`` 与 ``res.u`` 两种写法）：

    valid      bool    是否识别/追踪到黑框
    u, v       float   靶心像素坐标（一阶低通平滑后，供显示/常规使用）
    raw_u/v    float   未平滑中心（闭环用，见 config.AIM_USE_RAW）
    center     tuple   (u, v)；无效时为 None
    quad       (4,2)   外框四角（胶带外沿，仅画图用）
    inner_quad (4,2)   内框四角（纸边，靶心由它的对角线交点给出）
    stage      str     plane_frame / no_black_frame（另有 stale = 结果过期）
    hold       bool    True = 本帧是"速度外推续命"帧（跟踪短暂失败，仍在输出）
    fail_stage str     仅 valid=False 时：本帧实际走过的层级（调试用）
    fail_reason str    仅 valid=False 时：no_proposal / all_area / all_filtered
    ms         float   本帧检测耗时（毫秒）
    laser_u/v  float   光斑位置（仅 with_laser=True 且光斑有效时有意义）
    dx, dy     float   靶心 − 光斑（仅 with_laser=True 时；无效为 None）
    aim_valid  bool    靶心与光斑都有效才为 True

``Result`` 的布尔值 = ``valid``，所以 ``if res:`` 直接就是"识别到了吗"。

──────────────────────────────── 输入 ────────────────────────────────

``frame`` 可以是 numpy uint8 灰度图（``(H,W)`` 或 ``(H,W,1)``）、三/四通道图（按 RGB 处理），
也可以是 MaixPy 的 ``image.Image``（自动 ``image2cv``，需要板上环境）。
**本模块顶层不 import maix**，PC 上用 numpy 即可离线跑通、便于单测。

──────────────────────────────── 参数覆盖 ────────────────────────────────

不想改 ``config.py`` 时用 ``load_config(...)`` 造一份覆盖::

    cfg = load_config(MIN_EDGE_CONTRAST=30.0, MIN_EDGE_COVERAGE=0.65)
    tracker = CenterTracker(cfg)
"""

import os
import sys
import time

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from vision.algo import deviation
from vision.logic import LaserSpotDetector, RectangleCenterDetector

__all__ = ["Result", "load_config", "to_gray", "detect_black_frame",
           "CenterTracker", "track_center", "reset", "AimLoop", "fixed_laser_error"]

_default_tracker = None


# --------------------------------------------------------------------- 工具
class Result(dict):
    """识别/追踪结果：``res["u"]`` 与 ``res.u`` 均可；``bool(res)`` 等价于 ``res.valid``。"""

    __slots__ = ()

    def __getattr__(self, name):
        try:
            return self[name]
        except KeyError:
            raise AttributeError("Result has no field %r" % name)

    def __setattr__(self, name, value):
        self[name] = value

    def __bool__(self):
        return bool(self.get("valid"))

    def __repr__(self):
        if not self.get("valid"):
            if self.get("fail_stage"):
                return "Result(invalid, stage=%s, fail=%s/%s)" % (
                    self.get("stage"), self.get("fail_stage"), self.get("fail_reason", "-"))
            return "Result(invalid, stage=%s)" % self.get("stage")
        return "Result(u=%.1f, v=%.1f, stage=%s)" % (
            self.get("u", float("nan")), self.get("v", float("nan")), self.get("stage"))


def load_config(**overrides):
    """返回 config.Config（可带覆盖项，不改磁盘上的 config.py）。

    ``load_config(MIN_EDGE_COVERAGE=0.65)`` → 派生一个只改了该字段的配置类。
    """
    from config import Config
    if not overrides:
        return Config
    cfg = type("ApiConfig", (Config,), dict(overrides))
    if "AIM_PROFILE" in overrides:
        from config import apply_aim_profile
        apply_aim_profile(cfg)
        for key, value in overrides.items():
            setattr(cfg, key, value)
    return cfg


def fixed_laser_error(result, cfg=None, laser_uv=None):
    """仅计算未平滑靶心减固定激光点，返回(dx,dy)像素；无效/非有限/越界返回None。

    默认固定点取config；laser_uv=(u,v)可覆盖。无图像处理、无硬件副作用。
    """
    cfg = cfg if cfg is not None else load_config()
    u, v = laser_uv if laser_uv is not None else (cfg.LASER_U_NOMINAL,cfg.LASER_V_NOMINAL)
    return deviation(dict(found=True,u=u,v=v),result,use_raw=True)


def to_gray(frame, image_module=None):
    """把输入统一成 ``(H, W)`` uint8 灰度图；无法转换返回 None。

    兼容：numpy 数组（含 ``(H,W,1)`` 哑轴）、有 ``__array__`` 的对象、MaixPy ``image.Image``。
    三/四通道按 **RGB/RGBA** 解释（MaixPy 相机默认 RGB）。
    """
    if frame is None:
        return None
    a = frame
    if not isinstance(a, np.ndarray):
        if hasattr(a, "__array__"):
            a = np.asarray(a)
        else:
            if image_module is None:
                from maix import image as image_module
            a = image_module.image2cv(frame, ensure_bgr=False, copy=False)
    a = np.asarray(a)
    if a.ndim == 3 and a.shape[2] == 1:
        a = a[:, :, 0]
    elif a.ndim == 3 and a.shape[2] == 3:
        a = cv2.cvtColor(a, cv2.COLOR_RGB2GRAY)
    elif a.ndim == 3 and a.shape[2] == 4:
        a = cv2.cvtColor(a, cv2.COLOR_RGBA2GRAY)
    if a.ndim != 2 or a.size == 0:
        return None
    if a.dtype != np.uint8:
        a = np.clip(a, 0, 255).astype(np.uint8)
    return a


def _wrap(raw, gray):
    """把检测器的 dict 包成 Result，并补 center / image_size 等便捷字段。"""
    res = Result(raw)
    res["center"] = (res["u"], res["v"]) if res.get("valid") else None
    res["raw_center"] = (res["raw_u"], res["raw_v"]) if res.get("valid") else None
    if gray is not None:
        res["image_size"] = (int(gray.shape[1]), int(gray.shape[0]))
    res.setdefault("ms", res.get("detector_ms", 0.))
    res.setdefault("dx", None)
    res.setdefault("dy", None)
    res.setdefault("aim_valid", False)
    return res


# ------------------------------------------------------------- API ① 识别黑框
def detect_black_frame(frame, cfg=None, detector=None):
    """**无状态**识别黑框，返回 ``Result``（没识别到则 ``valid=False``，``bool(res)`` 为假）。

    每帧都是一次完整的"降采样 Otsu 提案 → 窄带黑带验证 → 四边拟线精修 → 内框对角线交点"，
    不依赖上一帧，适合"只在某几问里取一次黑框"的用法。传 ``detector`` 可复用分配，
    但每次都清空跟踪状态；连续视频使用 ``CenterTracker``。

    :param frame:    numpy uint8 灰度图或 MaixPy image
    :param cfg:      配置类（默认 config.Config；可用 load_config(...) 覆盖）
    :param detector: 复用已有的 RectangleCenterDetector（可选）
    """
    cfg = cfg if cfg is not None else load_config()
    det = detector if detector is not None else RectangleCenterDetector(cfg)
    gray = to_gray(frame)
    if gray is None:
        return Result(valid=False, stage="empty_frame", center=None,
                      dx=None, dy=None, aim_valid=False, ms=0.0)
    started = time.perf_counter()
    det.reset()  # This API is stateless even when callers reuse a detector allocation.
    raw = det.process(gray)
    out = _wrap(raw, gray)
    out["ms"] = out.get("detector_ms", (time.perf_counter() - started) * 1000.0)
    return out


# ------------------------------------------------------------- API ② 追踪中心
class CenterTracker:
    """**有状态**中心追踪器：锁定后只在 ROI 里找 + 速度外推续命，失锁回全图重捕获。

    典型用法：连续 ``track(gray)``；换场景/重新开题时 ``reset()``。
    ``with_laser=True`` 时返回值额外带光斑位置与 ``dx/dy``（靶心 − 光斑）。
    """

    def __init__(self, cfg=None, with_laser=False, use_raw=None):
        self.cfg = cfg if cfg is not None else load_config()
        self.detector = RectangleCenterDetector(self.cfg)
        self.laser = LaserSpotDetector(self.cfg) if with_laser else None
        if use_raw is None:
            use_raw = bool(getattr(self.cfg, "AIM_USE_RAW", True))
        self.use_raw = bool(use_raw)

    def reset(self):
        """清空跟踪锁定状态（换靶、换场景时调用，避免拿旧框去搜）。"""
        self.detector = RectangleCenterDetector(self.cfg)
        if self.laser is not None:
            self.laser = LaserSpotDetector(self.cfg)
        return self

    def track(self, frame, now=None):
        """追踪一帧：返回 ``Result``；``valid`` 表示本帧是否拿到靶心。"""
        gray = to_gray(frame)
        if gray is None:
            self.detector.reset()
            return Result(valid=False, stage="empty_frame", center=None,
                          dx=None, dy=None, aim_valid=False, ms=0.0)
        raw = self.detector.process(gray, timestamp=now)
        res = _wrap(raw, gray)
        if not res.get("valid"):
            return res
        if self.laser is not None:
            ls = self.laser.process(gray, now)
            res["laser"] = ls
            dv = deviation(ls, res, use_raw=self.use_raw)
            if dv is not None:
                res["laser_u"], res["laser_v"] = ls["u"], ls["v"]
                res["dx"], res["dy"] = dv
            res["aim_valid"] = dv is not None
        return res


def track_center(frame, cfg=None, now=None):
    """函数式追踪：内部复用同一个默认 ``CenterTracker``（首次调用时创建）。"""
    global _default_tracker
    if _default_tracker is None:
        _default_tracker = CenterTracker(cfg)
    return _default_tracker.track(frame, now)


def reset():
    """重置 ``track_center()`` 使用的默认追踪器。"""
    if _default_tracker is not None:
        _default_tracker.reset()


# ------------------------------------------------------- 可选：追踪 + 云台闭环
class AimLoop:
    """追踪 + 光斑偏差 + 双轴云台闭环（会驱动 ZDT 电机）。

    ⚠ 使用前必须完成开环标定（把实测的 ``PULSE_PER_PX_*`` / ``DIR_SIGN_*`` 填回 config），
    否则方向/增益是占位值，可能正反馈甩头。不需要电机的问请只用 ``detect_black_frame`` /
    ``CenterTracker``，不要实例化本类。

    ``step(frame)`` 返回的 ``Result`` 比追踪器多两个字段：
        aim_state  str   状态机状态（FINE/COARSE/SETTLE/HOLD/FAULT…）
        cmds       dict  {"yaw": (ccw, pulses, rpm, acc) or None, "pitch": ...}
    """

    def __init__(self, cfg=None, enable_motors=True, with_laser=True, clock=None):
        self.cfg = cfg if cfg is not None else load_config()
        self.clock = clock if clock is not None else time
        self.tracker = CenterTracker(self.cfg, with_laser=with_laser)
        self.link = self.aim = None
        self.closed = False
        if enable_motors:
            from vision.logic import GimbalAim
            from vision.zdt import StepperLink
            self.link = StepperLink(self.cfg, clock=self.clock)
            self.aim = GimbalAim(self.cfg)
            if self.link.enable() is False:
                self.aim.fault("enable_failed")
        from vision.logic import VisionControl
        from vision.heading import CameraIMU
        self.imu = CameraIMU.open(self.cfg, self.clock) if enable_motors else None
        self.control = VisionControl(self.cfg, self.link, self.aim,
                                     clock=self.clock, calibrate=False, imu=self.imu)

    def step(self, frame, now=None):
        if self.closed:
            raise RuntimeError("AimLoop is closed")
        captured = self.clock.perf_counter() if now is None else float(now)
        gray = to_gray(frame)
        res = self.tracker.track(gray, captured)
        out = self.control.accept_result(res, captured)
        return _wrap(out, gray)

    def idle(self):
        if not self.closed:
            self.control.idle()

    def request_search(self):
        """以当前位置为本轮原点分段搜索，识别到黑框后切回闭环。"""
        if not self.closed:
            self.control.request_action('search')

    def request_self_test(self):
        """请求小角度左、右、上、下电机自检。"""
        if not self.closed:
            self.control.request_action('self_test')

    def stop(self):
        if self.link is not None:
            self.control.request_action('stop')
            self.control._stop_motion(self.clock.perf_counter())

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.stop()
        finally:
            if self.imu is not None:
                self.imu.close()
            if self.link is not None:
                self.link.close()
'''

_MAIN_SRC = r'''
"""MaixPy v4 入口：只做路径引导，然后转交逻辑层。

四层结构（见 `docs/识别链路四层分层方案.md`）：

    vision/poll.py     ① 轮询层  取帧 → 灰度 → 帧率 → 识别线程
    vision/algo.py     ② 算法层  纯函数：模糊 / 二值化 / 轮廓 / 几何 / 偏差
    vision/logic.py    ③ 逻辑层  结果契约 + 检测器 + 闭环决策 + 主循环（本文件的业务本体）
    vision/output.py   ④ 执行层  绘制 / 屏幕 / 下发入口 —— 唯一允许产生副作用处
    vision/zdt.py      ④b 驱动层 张大头 ZDT 协议帧 + 双串口（使能 / 转动 / 停止）

**本文件属逻辑层**：MaixCAM 要求入口必须名为 `main.py` 且位于应用根目录，
所以这里只保留 `sys.path` 引导与一次转交。装配、三条时间轴调度、退出释放
全部在 `vision/logic.py`（`run` / `_capture_loop` / `_release`），两边不重复实现。

三条独立时间轴：
    A 采图（主线程）→ 投递最新帧给 B
    B 识别+闭环（LatestFrameWorker 线程，串口归它独占）
    C 显示（Preview 的 show 线程）
跨轴只传"带时间戳的最新结果"，过期结果整体判废、不进闭环（RESULT_MAX_AGE_S）。
"""
import os
import sys

# ★ 关掉 MaixCDK 内置图传：本项目用独立子进程（vision/maixvision_stream.py）转发画面。
#   内置通道在「连着 MaixVision 但连接未就绪」时会在 C++ 里忙等 500ms 并占住解释器锁，
#   能把识别拖到 20 秒/帧。必须在**任何 maix 模块被导入之前**设置：这一段是模块级语句，
#   早于下面的 `from vision.logic import run`（output.py 顶层不 import maix），
#   也早于 run() 里的 `from maix import ...`。放在 Display() 构造前后临时改是不够的。
os.environ["MAIXVISION"] = "0"

ROOT = os.path.dirname(os.path.abspath(__file__))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from vision.logic import run


def main():
    return run()


if __name__ == "__main__":
    try:
        main()
    except ModuleNotFoundError as exc:
        if exc.name != "maix":
            raise
        print("MaixPy SDK unavailable. PC: python -B tools/check_app.py")
'''

_MOD_ORDER = ('config', 'vision.poll', 'vision.heading', 'vision.algo', 'vision.maixvision_stream', 'vision.circle', 'vision.chassis', 'vision.zdt', 'vision.output', 'vision.logic', 'vision', 'target_api')

_REL_OF = {'config': 'config.py', 'vision.poll': 'vision/poll.py', 'vision.heading': 'vision/heading.py', 'vision.algo': 'vision/algo.py', 'vision.maixvision_stream': 'vision/maixvision_stream.py', 'vision.circle': 'vision/circle.py', 'vision.chassis': 'vision/chassis.py', 'vision.zdt': 'vision/zdt.py', 'vision.output': 'vision/output.py', 'vision.logic': 'vision/logic.py', 'vision': 'vision/__init__.py', 'target_api': 'target_api.py'}

_pkg = _types.ModuleType("vision")          # 造出虚拟包 vision
_pkg.__path__ = []
_sys.modules["vision"] = _pkg
for _full in _MOD_ORDER:
    if _full == "vision":
        continue
    if "." in _full:                       # vision.logic 这类子模块
        _parent, _leaf = _full.split(".", 1)
        _m = _types.ModuleType(_full)
        setattr(_sys.modules[_parent], _leaf, _m)
        _sys.modules[_full] = _m
    else:                                  # config / target_api 这类顶层模块
        _sys.modules[_full] = _types.ModuleType(_full)
for _full in _MOD_ORDER:
    _m = _sys.modules[_full]
    _m.__dict__["__name__"] = _full
    _m.__dict__["__file__"] = _REL_OF[_full]   # 源码里若用 __file__（如 target_api）
    _m.__dict__["__source__"] = _MOD_SRC[_full]
    _m.__dict__["__package__"] = "vision" if _full == "vision" else _full.rpartition(".")[0]
    exec(compile(_MOD_SRC[_full], _full.replace(".", "/") + ".py", "exec"),
         _m.__dict__)
del _m, _full, _MOD_SRC

# --------------------------------------------------------------------------
# ② 主程序：入口原文照搬，exec 进本文件全局命名空间
#    这样 __name__ == "__main__" 判断、traceback 文件名都与原来一致
# --------------------------------------------------------------------------
exec(compile(_MAIN_SRC, 'main.py', "exec"), globals())
