-- 机器人机构与控制参数单一数据源（构建期由 Tools/ConfigGen/generate_config.lua 生成 C++ 头文件）。
-- 内部物理量统一使用 SI：角度 rad、角速度 rad/s、线速度 m/s、转矩 N·m；时间注明 s/ms/us。

local deg = math.rad
local pi2 = 2.0 * math.pi

-- M3508 参考换算：S = 16384 / (20 A * 0.30 N·m/A)。
local wheel_torque_to_current_raw = 16384.0 / (20.0 * 0.30)

return {
    -- GimbalBoard 可选键鼠。速度比例以 Input 的平移上限为基准，Shift 使用全量程。
    keyboard = {
        normal_scale = 0.5,
        slow_scale = 0.2,
        yaw_rad_per_count = -0.0005,
        pitch_rad_per_count = 0.0003,
    },

    gimbal = {
        yaw = {
            id = 0x03,
            feedback_id = 0x005,
            reverse = false,
            -- 协议量程：rad、rad/s、N·m，须与电机端一致。
            position_max = 3.14,
            velocity_max = 30.0,
            torque_max = 10.0,
        },
        pitch = {
            id = 0x09,
            feedback_id = 0x019,
            reverse = false,
            position_max = 3.14,
            velocity_max = 30.0,
            torque_max = 10.0,
        },
        imu = {
            yaw_gyro_axis = "Z",
            pitch_gyro_axis = "Y",
            yaw_gyro_sign = 1.0,
            pitch_gyro_sign = 1.0,
        },
        -- Yaw 角度环输出 rad/s，速度环输出 N·m。
        yaw_control = {
            angle_kp = 8.0,
            speed_limit = 15.0,
            -- 待实机整定：默认不产生 Yaw 主动转矩。
            speed_kp = 0.0,
            speed_ki = 0.0,
            speed_kd = 0.0,
            integral_limit = 0.0,
            torque_limit = 10.0,
        },
        -- Pitch MIT 位置/速度目标及机械限位，单位 rad、rad/s。
        pitch_control = {
            kp = 20.0,
            kd = 1.0,
            min_rad = deg(-40.0),
            max_rad = deg(15.0),
            speed_limit = 1.0,
            motor_per_imu = 1.0,
        },
    },

    shoot = {
        default_friction_speed_rad_s = 25.0, -- 摩擦轮开启且命令速度不为正时的备用输出轴速度。
        default_rate_hz = 10.0, -- 连发未提供正射速时的备用弹数/s。
        one_bullet_angle_rad = deg(36.0), -- 拨弹盘输出轴每个弹位的机械角，用于事件和射速换算。
        reverse_speed_rad_s = deg(-360.0), -- 反转模式未提供非零速度时的备用角速度。
        friction_gear_ratio = 1.0, -- 摩擦轮直驱，不使用 M3508 默认减速比 19。
        ids = {
            friction_left = 3, -- 左摩擦轮 DJI 节点编号。
            friction_right = 2, -- 右摩擦轮 DJI 节点编号，初始化中配置 reverse=true。
            loader = 8, -- 拨弹电机 DJI 节点编号，必须与总线其他设备兼容。
        },
        pid = {
            friction_speed = { kp = 7.5, ki = 5.0, kd = 0.0, integral_limit = 16000.0, output_limit = 16000.0 },
            loader_current = { kp = 1.0, ki = 50.0, kd = 0.0, integral_limit = 12000.0, output_limit = 12000.0 },
            loader_speed = { kp = 7.5, ki = 20.0, kd = 0.0, integral_limit = 12000.0, output_limit = 12000.0 },
            loader_angle = { kp = 10.0, ki = 0.0, kd = 0.0, integral_limit = 0.0, output_limit = deg(360.0) },
        },
    },

    -- 轮序：0 左前 (+L,+W)、1 右前 (+L,-W)、2 左后 (-L,+W)、3 右后 (-L,-W)。
    -- 几何量、方向、舵向绝对零位与 PID 均须实车标定。
    chassis = {
        calibration_confirmed = false, -- 确认接线、零位、方向及控制量范围后再改为 true 允许输出。
        half_length_m = 0.369 / 2.0, -- 几何中心到轮模块的纵向距离，m，须大于零。
        half_width_m = 0.369 / 2.0, -- 几何中心到轮模块的横向距离，m，须大于零。
        wheel_radius_m = 0.058, -- 有效滚动半径，m，用于线速度与轮轴 rad/s 换算。
        wheel_gear_ratio = 19.0, -- 行走 M3508 减速比。
        steer_gear_ratio = 1.0, -- 舵向 GM6020 1:1 直驱；单圈绝对零位不支持多圈减速机构。
        wheel_motor_id = { 1, 2, 3, 4 }, -- M3508 电机编号 1~4，对应 0x200 四个槽位。
        steer_motor_id = { 1, 2, 3, 4 }, -- GM6020 电机编号 1~4，对应电流模式 0x1FE 四个槽位。
        wheel_reverse = { false, false, false, false },
        steer_reverse = { false, false, false, false },
        steer_offset_rad = { deg(0.0), deg(0.0), deg(0.0), deg(0.0) },
        max_translation_m_s = 3.5, -- 平移目标合速度上限，m/s。
        translation_accel_m_s2 = 5.0, -- 平移各分量加速斜率，m/s²。
        translation_decel_m_s2 = 10.0, -- 平移各分量减速斜率，m/s²；换向前先减至零。
        max_rotation_rad_s = 10.0, -- 底盘旋转目标角速度上限，rad/s。
        stop_speed_m_s = 0.001, -- 单轮目标线速度低于此值时，行走目标清零并保持舵角。
        feedback_alpha = 0.032258, -- 每个 1 ms 控制周期的一阶低通平滑权重。
        compensation_deadband_rad = 0.05, -- 非 ROTATE 模式下小于此值的舵角误差不参与 cos³ 衰减。
        command_max_age_us = 100000,
        wheel_torque_to_current_raw = wheel_torque_to_current_raw,
        pid = {
            -- 行走速度环输出电流原始指令，输出限幅 ±8192（±10 A 电流指令）。
            wheel_speed = {
                kp = 0.5 * wheel_torque_to_current_raw,
                ki = 0.001 * wheel_torque_to_current_raw / 0.001,
                kd = 0.1 * wheel_torque_to_current_raw * 0.001,
                integral_limit = 0.5 * wheel_torque_to_current_raw,
                output_limit = 8192.0,
                d_filter_cutoff_hz = 0.0,
            },
            -- 舵速目标上限取 GM6020 在 24 V 下的空载规格 320 rpm（约 33.51 rad/s）。
            steer_angle = {
                kp = 60.0,
                ki = 0.0,
                kd = 0.0,
                integral_limit = 0.0,
                output_limit = 320.0 * (pi2 / 60.0),
                d_filter_cutoff_hz = 0.0,
            },
            steer_speed = {
                kp = 770.0,
                ki = 450.0,
                kd = 0.0,
                integral_limit = 1500.0,
                output_limit = 9000.0,
                d_filter_cutoff_hz = 0.0,
            },
        },
    },

    client_ui = {
        -- 0：从裁判 0x0201 获取；只接 TX 调试时显式改为红/蓝步兵 3/4/5。
        robot_id = 0,
        feedback_max_age_us = 100000,
        snapshot_max_age_us = 200000,
        target_max_age_ms = 100,
        target_blink_phase_ms = 250,
        send_interval_ms = 40,
        dynamic_readd_interval_ms = 1000,
        value_interval_ms = 200,
        referee_max_age_ms = 500,
        power_max_age_us = 100000,
        fire_mode_max_age_us = 200000,
        rebuild_interval_ms = 5000,
    },
}
