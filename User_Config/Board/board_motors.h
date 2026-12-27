#ifndef H7_BOARD_MOTORS_H
#define H7_BOARD_MOTORS_H

#include "fdcan.h"

#include <cstdint>

enum class BoardMotorDriver : uint8_t
{
    DMMotor,
    DJIMotor,
    LKMotor,
    VESCMotor,
    RobStrideMotor,
};

enum class BoardDJIMotorModel : uint8_t
{
    M3508,
    M2006,
    GM6020,
};

enum class BoardDJIMotorControlMode : uint8_t
{
    CURRENT,
    VOLTAGE,
};

enum class BoardDMMotorMode : uint8_t
{
    MIT = 1U,
    POSITION_SPEED = 2U,
    SPEED = 3U,
    FORCE_POSITION = 4U,
};

enum class BoardLKMotorMode : uint8_t
{
    SINGLE,
    BROADCAST,
};

enum class BoardRobStrideModel : uint8_t
{
    EL05,
    RS00,
    RS01,
    RS02,
    RS03,
    RS04,
    RS05,
    RS06,
};

/** @brief QYG 从模块清单 motors 生成的物理接线描述，不含机构参数或控制环。 */
struct BoardMotorBinding
{
    FDCAN_HandleTypeDef *bus = nullptr;
    uint8_t id = 0U;
    uint16_t feedback_id = 0U; // DMMotor: master_id; RobStrideMotor: host_id; 其余为 0
    BoardMotorDriver driver = BoardMotorDriver::DJIMotor;
    BoardDJIMotorModel dji_model = BoardDJIMotorModel::M3508;
    BoardDJIMotorControlMode dji_control_mode = BoardDJIMotorControlMode::CURRENT;
    BoardDMMotorMode dm_mode = BoardDMMotorMode::MIT;
    BoardLKMotorMode lk_mode = BoardLKMotorMode::SINGLE;
    BoardRobStrideModel robstride_model = BoardRobStrideModel::EL05;
};

#include "board_motors_generated.hpp"

#endif
