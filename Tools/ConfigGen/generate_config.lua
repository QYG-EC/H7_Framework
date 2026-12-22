-- 构建期配置代码生成器：将 Lua 参数表校验并生成纯静态 C++ 头文件。
-- 兼容标准 Lua 5.x 与 LuaJIT 2.1，不依赖任何第三方库。
-- 用法：lua Tools/ConfigGen/generate_config.lua <input_lua> <output_dir>

local function fail(msg)
    io.stderr:write("config_gen error: " .. tostring(msg) .. "\n")
    os.exit(1)
end

local input_path = arg and arg[1]
local output_dir = arg and arg[2]
if not input_path or not output_dir or input_path == "" or output_dir == "" then
    fail("usage: lua generate_config.lua <input_lua> <output_dir>")
end

local function load_params(path)
    local chunk, err = loadfile(path)
    if not chunk then
        fail("failed to load " .. path .. ": " .. tostring(err))
    end
    local ok, data = pcall(chunk)
    if not ok then
        fail("failed to execute " .. path .. ": " .. tostring(data))
    end
    if type(data) ~= "table" then
        fail(path .. " must return a table")
    end
    return data
end

local function is_finite(v)
    return v == v and v ~= math.huge and v ~= -math.huge
end

local function req_table(parent, key, path)
    local v = parent[key]
    if type(v) ~= "table" then
        fail(path .. "." .. tostring(key) .. " must be a table")
    end
    return v
end

local function req_bool(parent, key, path)
    local v = parent[key]
    if type(v) ~= "boolean" then
        fail(path .. "." .. tostring(key) .. " must be a boolean")
    end
    return v
end

local function req_float(parent, key, path)
    local v = parent[key]
    if type(v) ~= "number" or not is_finite(v) then
        fail(path .. "." .. tostring(key) .. " must be a finite number")
    end
    return v
end

local function req_uint(parent, key, path, max_val)
    local v = parent[key]
    if type(v) ~= "number" or not is_finite(v) or v ~= math.floor(v) or v < 0 or v > max_val then
        fail(path .. "." .. tostring(key) .. " must be an integer in [0, " .. tostring(max_val) .. "]")
    end
    return v
end

local function req_axis(parent, key, path)
    local v = parent[key]
    if v ~= "X" and v ~= "Y" and v ~= "Z" then
        fail(path .. "." .. tostring(key) .. ' must be "X", "Y", or "Z"')
    end
    return v
end

local function req_array(parent, key, path, expected_len)
    local arr = req_table(parent, key, path)
    if #arr ~= expected_len then
        fail(path .. "." .. tostring(key) .. " must have length " .. tostring(expected_len))
    end
    return arr
end

local function fmt_float(v)
    if v == 0.0 then
        v = 0.0 -- 消除 -0.0
    end
    local s = string.format("%.9g", v)
    if not s:find("%.") and not s:find("[eE]") then
        s = s .. ".0"
    end
    return s .. "f"
end

local function fmt_bool(v)
    return v and "true" or "false"
end

local function fmt_uint(v)
    return string.format("%dU", v)
end

local function fmt_uint64(v)
    return string.format("%dULL", v)
end

local function fmt_hex_u8(v)
    return string.format("0x%02XU", v)
end

local function fmt_hex_u16(v)
    return string.format("0x%03XU", v)
end

local function write_file_atomic(path, content)
    local f, err = io.open(path, "wb")
    if not f then
        fail("failed to open output " .. path .. ": " .. tostring(err))
    end
    local ok, werr = f:write(content)
    f:close()
    if not ok then
        fail("failed to write output " .. path .. ": " .. tostring(werr))
    end
end

local MAX_U8 = 255
local MAX_U16 = 65535
local MAX_U32 = 4294967295
local MAX_U64_SAFE = 9007199254740992 -- 2^53, Lua double 精确整数上限

local function validate_and_build_input(root)
    local k = req_table(root, "keyboard", "root")
    local normal = req_float(k, "normal_scale", "keyboard")
    local slow = req_float(k, "slow_scale", "keyboard")
    if slow <= 0 or slow > normal or normal > 1 then
        fail("keyboard requires 0 < slow_scale <= normal_scale <= 1")
    end
    return table.concat({
        "// AUTO-GENERATED FILE — DO NOT EDIT.",
        "#pragma once",
        "namespace KeyboardConfig",
        "{",
        "constexpr float NormalScale = " .. fmt_float(normal) .. ";",
        "constexpr float SlowScale = " .. fmt_float(slow) .. ";",
        "constexpr float YawRadPerCount = " .. fmt_float(req_float(k, "yaw_rad_per_count", "keyboard")) .. ";",
        "constexpr float PitchRadPerCount = " .. fmt_float(req_float(k, "pitch_rad_per_count", "keyboard")) .. ";",
        "}",
        "",
    }, "\n")
end

local function validate_and_build_gimbal(root)
    local g = req_table(root, "gimbal", "root")
    local yaw = req_table(g, "yaw", "gimbal")
    local pitch = req_table(g, "pitch", "gimbal")
    local imu = req_table(g, "imu", "gimbal")
    local yc = req_table(g, "yaw_control", "gimbal")
    local pc = req_table(g, "pitch_control", "gimbal")

    local function fmt_motor_init(m, path)
        return string.format(
            "{.bus = nullptr, .id = %s, .feedback_id = %s, .reverse = %s, .position_max = %s, .velocity_max = %s, .torque_max = %s}",
            fmt_hex_u8(req_uint(m, "id", path, MAX_U8)),
            fmt_hex_u16(req_uint(m, "feedback_id", path, MAX_U16)),
            fmt_bool(req_bool(m, "reverse", path)),
            fmt_float(req_float(m, "position_max", path)),
            fmt_float(req_float(m, "velocity_max", path)),
            fmt_float(req_float(m, "torque_max", path)))
    end

    local lines = {
        "// AUTO-GENERATED FILE — DO NOT EDIT.",
        "// Source: Config/robot_params.lua",
        "// Generator: Tools/ConfigGen/generate_config.lua",
        "#ifndef GIMBAL_CONFIG_H",
        "#define GIMBAL_CONFIG_H",
        "",
        '#include "board_config.h"',
        '#include "fdcan.h"',
        "",
        "#include <cstdint>",
        "",
        "enum class GimbalGyroAxis : uint8_t",
        "{",
        "    X,",
        "    Y,",
        "    Z",
        "};",
        "",
        "struct Struct_Gimbal_Motor_Config",
        "{",
        "    FDCAN_HandleTypeDef* bus = nullptr;",
        "    uint8_t id = " .. fmt_hex_u8(req_uint(yaw, "id", "gimbal.yaw", MAX_U8)) .. ";",
        "    uint16_t feedback_id = " .. fmt_hex_u16(req_uint(yaw, "feedback_id", "gimbal.yaw", MAX_U16)) .. ";",
        "    bool reverse = " .. fmt_bool(req_bool(yaw, "reverse", "gimbal.yaw")) .. ";",
        "    float position_max = " .. fmt_float(req_float(yaw, "position_max", "gimbal.yaw")) .. ";",
        "    float velocity_max = " .. fmt_float(req_float(yaw, "velocity_max", "gimbal.yaw")) .. ";",
        "    float torque_max = " .. fmt_float(req_float(yaw, "torque_max", "gimbal.yaw")) .. ";",
        "};",
        "",
        "struct Struct_Gimbal_Config",
        "{",
        "    Struct_Gimbal_Motor_Config yaw" .. fmt_motor_init(yaw, "gimbal.yaw") .. ";",
        "    Struct_Gimbal_Motor_Config pitch" .. fmt_motor_init(pitch, "gimbal.pitch") .. ";",
        "    GimbalGyroAxis yaw_gyro_axis = GimbalGyroAxis::" .. req_axis(imu, "yaw_gyro_axis", "gimbal.imu") .. ";",
        "    GimbalGyroAxis pitch_gyro_axis = GimbalGyroAxis::" .. req_axis(imu, "pitch_gyro_axis", "gimbal.imu") .. ";",
        "    float yaw_gyro_sign = " .. fmt_float(req_float(imu, "yaw_gyro_sign", "gimbal.imu")) .. ";",
        "    float pitch_gyro_sign = " .. fmt_float(req_float(imu, "pitch_gyro_sign", "gimbal.imu")) .. ";",
        "    float yaw_angle_kp = " .. fmt_float(req_float(yc, "angle_kp", "gimbal.yaw_control")) .. ";",
        "    float yaw_speed_limit = " .. fmt_float(req_float(yc, "speed_limit", "gimbal.yaw_control")) .. ";",
        "    float yaw_speed_kp = " .. fmt_float(req_float(yc, "speed_kp", "gimbal.yaw_control")) .. ";",
        "    float yaw_speed_ki = " .. fmt_float(req_float(yc, "speed_ki", "gimbal.yaw_control")) .. ";",
        "    float yaw_speed_kd = " .. fmt_float(req_float(yc, "speed_kd", "gimbal.yaw_control")) .. ";",
        "    float yaw_integral_limit = " .. fmt_float(req_float(yc, "integral_limit", "gimbal.yaw_control")) .. ";",
        "    float yaw_torque_limit = " .. fmt_float(req_float(yc, "torque_limit", "gimbal.yaw_control")) .. ";",
        "    float pitch_kp = " .. fmt_float(req_float(pc, "kp", "gimbal.pitch_control")) .. ";",
        "    float pitch_kd = " .. fmt_float(req_float(pc, "kd", "gimbal.pitch_control")) .. ";",
        "    float pitch_min = " .. fmt_float(req_float(pc, "min_rad", "gimbal.pitch_control")) .. ";",
        "    float pitch_max = " .. fmt_float(req_float(pc, "max_rad", "gimbal.pitch_control")) .. ";",
        "    float pitch_speed_limit = " .. fmt_float(req_float(pc, "speed_limit", "gimbal.pitch_control")) .. ";",
        "    float pitch_motor_per_imu = " .. fmt_float(req_float(pc, "motor_per_imu", "gimbal.pitch_control")) .. ";",
        "};",
        "",
        "inline Struct_Gimbal_Config Gimbal_Default_Config()",
        "{",
        "    Struct_Gimbal_Config config;",
        "    config.yaw.bus = BoardConfig_Get().gimbal_yaw_bus;",
        "    config.pitch.bus = BoardConfig_Get().gimbal_pitch_bus;",
        "    return config;",
        "}",
        "",
        "#endif",
        "",
    }
    return table.concat(lines, "\n")
end

local function fmt_shoot_pid(pid, path)
    return string.format(
        "{.kp = %s, .ki = %s, .kd = %s, .integral_limit = %s, .output_limit = %s}",
        fmt_float(req_float(pid, "kp", path)),
        fmt_float(req_float(pid, "ki", path)),
        fmt_float(req_float(pid, "kd", path)),
        fmt_float(req_float(pid, "integral_limit", path)),
        fmt_float(req_float(pid, "output_limit", path)))
end

local function validate_and_build_shoot(root)
    local s = req_table(root, "shoot", "root")
    local ids = req_table(s, "ids", "shoot")
    local pid = req_table(s, "pid", "shoot")

    local lines = {
        "// AUTO-GENERATED FILE — DO NOT EDIT.",
        "// Source: Config/robot_params.lua",
        "// Generator: Tools/ConfigGen/generate_config.lua",
        "#ifndef SHOOT_CONFIG_H",
        "#define SHOOT_CONFIG_H",
        "",
        '#include "physical_units.h"',
        "",
        "#include <cstdint>",
        "",
        "struct ShootPidConfig",
        "{",
        "    float kp;",
        "    float ki;",
        "    float kd;",
        "    float integral_limit;",
        "    float output_limit;",
        "};",
        "",
        "struct ShootConfig",
        "{",
        "    float default_friction_speed_rad_s = " .. fmt_float(req_float(s, "default_friction_speed_rad_s", "shoot")) .. ";",
        "    float default_rate_hz = " .. fmt_float(req_float(s, "default_rate_hz", "shoot")) .. ";",
        "    float one_bullet_angle_rad = " .. fmt_float(req_float(s, "one_bullet_angle_rad", "shoot")) .. ";",
        "    float reverse_speed_rad_s = " .. fmt_float(req_float(s, "reverse_speed_rad_s", "shoot")) .. ";",
        "    float friction_gear_ratio = " .. fmt_float(req_float(s, "friction_gear_ratio", "shoot")) .. ";",
        "    uint8_t friction_left_id = " .. fmt_uint(req_uint(ids, "friction_left", "shoot.ids", MAX_U8)) .. ";",
        "    uint8_t friction_right_id = " .. fmt_uint(req_uint(ids, "friction_right", "shoot.ids", MAX_U8)) .. ";",
        "    uint8_t loader_id = " .. fmt_uint(req_uint(ids, "loader", "shoot.ids", MAX_U8)) .. ";",
        "    ShootPidConfig friction_speed_pid" .. fmt_shoot_pid(req_table(pid, "friction_speed", "shoot.pid"), "shoot.pid.friction_speed") .. ";",
        "    ShootPidConfig loader_current_pid" .. fmt_shoot_pid(req_table(pid, "loader_current", "shoot.pid"), "shoot.pid.loader_current") .. ";",
        "    ShootPidConfig loader_speed_pid" .. fmt_shoot_pid(req_table(pid, "loader_speed", "shoot.pid"), "shoot.pid.loader_speed") .. ";",
        "    ShootPidConfig loader_angle_pid" .. fmt_shoot_pid(req_table(pid, "loader_angle", "shoot.pid"), "shoot.pid.loader_angle") .. ";",
        "};",
        "",
        "inline constexpr ShootConfig kShootConfig{};",
        "",
        "#endif",
        "",
    }
    return table.concat(lines, "\n")
end

local function fmt_chassis_pid(pid, path)
    return string.format(
        "{.kp = %s, .ki = %s, .kd = %s, .integral_limit = %s, .output_limit = %s, .d_filter_cutoff_hz = %s}",
        fmt_float(req_float(pid, "kp", path)),
        fmt_float(req_float(pid, "ki", path)),
        fmt_float(req_float(pid, "kd", path)),
        fmt_float(req_float(pid, "integral_limit", path)),
        fmt_float(req_float(pid, "output_limit", path)),
        fmt_float(req_float(pid, "d_filter_cutoff_hz", path)))
end

local function fmt_uint_array(parent, key, path, len, max_val)
    local arr = req_array(parent, key, path, len)
    local items = {}
    for i = 1, len do
        items[i] = fmt_uint(req_uint(arr, i, path .. "." .. key, max_val))
    end
    return "{" .. table.concat(items, ", ") .. "}"
end

local function fmt_bool_array(parent, key, path, len)
    local arr = req_array(parent, key, path, len)
    local items = {}
    for i = 1, len do
        items[i] = fmt_bool(req_bool(arr, i, path .. "." .. key))
    end
    return "{" .. table.concat(items, ", ") .. "}"
end

local function fmt_float_array(parent, key, path, len)
    local arr = req_array(parent, key, path, len)
    local items = {}
    for i = 1, len do
        items[i] = fmt_float(req_float(arr, i, path .. "." .. key))
    end
    return "{" .. table.concat(items, ", ") .. "}"
end

local function validate_and_build_chassis(root)
    local c = req_table(root, "chassis", "root")
    local pid = req_table(c, "pid", "chassis")

    local lines = {
        "// AUTO-GENERATED FILE — DO NOT EDIT.",
        "// Source: Config/robot_params.lua",
        "// Generator: Tools/ConfigGen/generate_config.lua",
        "#ifndef CHASSIS_CONFIG_H",
        "#define CHASSIS_CONFIG_H",
        "",
        '#include "physical_units.h"',
        "",
        "#include <cstdint>",
        "",
        "struct ChassisPidConfig",
        "{",
        "    float kp;",
        "    float ki;",
        "    float kd;",
        "    float integral_limit;",
        "    float output_limit;",
        "    float d_filter_cutoff_hz = 0.0f;",
        "};",
        "",
        "struct ChassisConfig",
        "{",
        "    bool calibration_confirmed = " .. fmt_bool(req_bool(c, "calibration_confirmed", "chassis")) .. ";",
        "    float half_length_m = " .. fmt_float(req_float(c, "half_length_m", "chassis")) .. ";",
        "    float half_width_m = " .. fmt_float(req_float(c, "half_width_m", "chassis")) .. ";",
        "    float wheel_radius_m = " .. fmt_float(req_float(c, "wheel_radius_m", "chassis")) .. ";",
        "    float wheel_gear_ratio = " .. fmt_float(req_float(c, "wheel_gear_ratio", "chassis")) .. ";",
        "    float steer_gear_ratio = " .. fmt_float(req_float(c, "steer_gear_ratio", "chassis")) .. ";",
        "    uint8_t wheel_motor_id[4] = " .. fmt_uint_array(c, "wheel_motor_id", "chassis", 4, MAX_U8) .. ";",
        "    uint8_t steer_motor_id[4] = " .. fmt_uint_array(c, "steer_motor_id", "chassis", 4, MAX_U8) .. ";",
        "    bool wheel_reverse[4] = " .. fmt_bool_array(c, "wheel_reverse", "chassis", 4) .. ";",
        "    bool steer_reverse[4] = " .. fmt_bool_array(c, "steer_reverse", "chassis", 4) .. ";",
        "    float steer_offset_rad[4] = " .. fmt_float_array(c, "steer_offset_rad", "chassis", 4) .. ";",
        "    float max_translation_m_s = " .. fmt_float(req_float(c, "max_translation_m_s", "chassis")) .. ";",
        "    float translation_accel_m_s2 = " .. fmt_float(req_float(c, "translation_accel_m_s2", "chassis")) .. ";",
        "    float translation_decel_m_s2 = " .. fmt_float(req_float(c, "translation_decel_m_s2", "chassis")) .. ";",
        "    float max_rotation_rad_s = " .. fmt_float(req_float(c, "max_rotation_rad_s", "chassis")) .. ";",
        "    float stop_speed_m_s = " .. fmt_float(req_float(c, "stop_speed_m_s", "chassis")) .. ";",
        "    float feedback_alpha = " .. fmt_float(req_float(c, "feedback_alpha", "chassis")) .. ";",
        "    float compensation_deadband_rad = " .. fmt_float(req_float(c, "compensation_deadband_rad", "chassis")) .. ";",
        "    static constexpr float wheel_torque_to_current_raw = " .. fmt_float(req_float(c, "wheel_torque_to_current_raw", "chassis")) .. ";",
        "    ChassisPidConfig wheel_speed_pid" .. fmt_chassis_pid(req_table(pid, "wheel_speed", "chassis.pid"), "chassis.pid.wheel_speed") .. ";",
        "    ChassisPidConfig steer_angle_pid" .. fmt_chassis_pid(req_table(pid, "steer_angle", "chassis.pid"), "chassis.pid.steer_angle") .. ";",
        "    ChassisPidConfig steer_speed_pid" .. fmt_chassis_pid(req_table(pid, "steer_speed", "chassis.pid"), "chassis.pid.steer_speed") .. ";",
        "};",
        "",
        "inline constexpr ChassisConfig kChassisConfig{};",
        "inline constexpr uint64_t kChassisCommandMaxAgeUs = " .. fmt_uint64(req_uint(c, "command_max_age_us", "chassis", MAX_U64_SAFE)) .. ";",
        "",
        "#endif",
        "",
    }
    return table.concat(lines, "\n")
end

local function validate_and_build_client_ui(root)
    local ui = req_table(root, "client_ui", "root")

    local lines = {
        "// AUTO-GENERATED FILE — DO NOT EDIT.",
        "// Source: Config/robot_params.lua",
        "// Generator: Tools/ConfigGen/generate_config.lua",
        "#ifndef CLIENT_UI_CONFIG_H",
        "#define CLIENT_UI_CONFIG_H",
        "",
        "#include <cstdint>",
        "",
        "namespace ClientUIConfig",
        "{",
        "inline constexpr uint16_t kRobotId = " .. fmt_uint(req_uint(ui, "robot_id", "client_ui", MAX_U16)) .. ";",
        "inline constexpr uint64_t kFeedbackMaxAgeUs = " .. fmt_uint64(req_uint(ui, "feedback_max_age_us", "client_ui", MAX_U64_SAFE)) .. ";",
        "inline constexpr uint64_t kSnapshotMaxAgeUs = " .. fmt_uint64(req_uint(ui, "snapshot_max_age_us", "client_ui", MAX_U64_SAFE)) .. ";",
        "inline constexpr uint32_t kTargetMaxAgeMs = " .. fmt_uint(req_uint(ui, "target_max_age_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint32_t kTargetBlinkPhaseMs = " .. fmt_uint(req_uint(ui, "target_blink_phase_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint32_t kSendIntervalMs = " .. fmt_uint(req_uint(ui, "send_interval_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint32_t kDynamicReaddIntervalMs = " .. fmt_uint(req_uint(ui, "dynamic_readd_interval_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint32_t kValueIntervalMs = " .. fmt_uint(req_uint(ui, "value_interval_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint32_t kRefereeMaxAgeMs = " .. fmt_uint(req_uint(ui, "referee_max_age_ms", "client_ui", MAX_U32)) .. ";",
        "inline constexpr uint64_t kPowerMaxAgeUs = " .. fmt_uint64(req_uint(ui, "power_max_age_us", "client_ui", MAX_U64_SAFE)) .. ";",
        "inline constexpr uint64_t kFireModeMaxAgeUs = " .. fmt_uint64(req_uint(ui, "fire_mode_max_age_us", "client_ui", MAX_U64_SAFE)) .. ";",
        "inline constexpr uint32_t kRebuildIntervalMs = " .. fmt_uint(req_uint(ui, "rebuild_interval_ms", "client_ui", MAX_U32)) .. ";",
        "} // namespace ClientUIConfig",
        "",
        "#endif",
        "",
    }
    return table.concat(lines, "\n")
end

local root = load_params(input_path)
local input_header = validate_and_build_input(root)
local gimbal_header = validate_and_build_gimbal(root)
local shoot_header = validate_and_build_shoot(root)
local chassis_header = validate_and_build_chassis(root)
local client_ui_header = validate_and_build_client_ui(root)

local sep = "/"
if output_dir:sub(-1) == "/" or output_dir:sub(-1) == "\\" then
    sep = ""
end

write_file_atomic(output_dir .. sep .. "Input_Config.h", input_header)
write_file_atomic(output_dir .. sep .. "Gimbal_Config.h", gimbal_header)
write_file_atomic(output_dir .. sep .. "Shoot_Config.h", shoot_header)
write_file_atomic(output_dir .. sep .. "Chassis_Config.h", chassis_header)
write_file_atomic(output_dir .. sep .. "ClientUI_Config.h", client_ui_header)
