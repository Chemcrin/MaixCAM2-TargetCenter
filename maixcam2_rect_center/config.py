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
