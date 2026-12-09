/**
 * @file arm_types.hpp
 * @brief Wire-order motor command and feedback value types; no I/O or ownership.
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace rars_arm
{

inline constexpr std::size_t kArmJointCount = 6;
inline constexpr std::size_t kGripperMotorIndex = 6;
inline constexpr std::size_t kArmMotorCount = kArmJointCount + 1;

/**
 * @brief Motor model selecting the native encoding ranges.
 */
enum class ArmMotorType : std::uint8_t
{
    Unknown = 0,
    DM4310,
    DM4340
};
/**
 * @brief Native MIT torque/gain mode or position with a positive speed limit.
 */
enum class ArmControlMode : std::uint8_t
{
    MIT = 0x01,
    PositionVelocity = 0x02
};

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~//

/**
 * @brief One motor-coordinate command: q in rad, dq in rad/s, torque in N m and MIT gains.
 */
class ArmMotorCmd
{
public:

    /**
     * @brief Access a mutable reference to the motor model used for wire encoding.
     * @return Mutable reference. Configured motor model.
     */
    ArmMotorType& motor_type() noexcept
    {
        return motor_type_;
    } // возврат неконстантной ссылки (можем изменять обьект мотора)

    /**
     * @brief Read the motor model used for wire encoding.
     * @return Configured motor model.
     */
    ArmMotorType motor_type() const noexcept
    {
        return motor_type_;
    } // обратная связь

    /**
     * @brief Access a mutable reference to the motor control mode.
     * @return Mutable reference. MIT or position/velocity mode.
     */
    ArmControlMode& mode() noexcept
    {
        return mode_;
    }

    /**
     * @brief Read the motor control mode.
     * @return MIT or position/velocity mode.
     */
    ArmControlMode mode() const noexcept
    {
        return mode_;
    }

    /**
     * @brief Access a mutable reference to the native motor position.
     * @return Mutable reference. Motor-coordinate angle in rad.
     */
    float& q() noexcept
    {
        return q_;
    }

    /**
     * @brief Read the native motor position.
     * @return Motor-coordinate angle in rad.
     */
    float q() const noexcept
    {
        return q_;
    }

    /**
     * @brief Access a mutable reference to the native motor velocity field.
     * @return Mutable reference. Rad/s; for a POS_VEL command this is a positive speed limit.
     */
    float& dq() noexcept
    {
        return dq_;
    }

    /**
     * @brief Read the native motor velocity field.
     * @return Rad/s; for a POS_VEL command this is a positive speed limit.
     */
    float dq() const noexcept
    {
        return dq_;
    }

    /**
     * @brief Access a mutable reference to the MIT position gain.
     * @return Mutable reference. Position gain consumed only by MIT control.
     */
    float& kp() noexcept
    {
        return kp_;
    }

    /**
     * @brief Read the MIT position gain.
     * @return Position gain consumed only by MIT control.
     */
    float kp() const noexcept
    {
        return kp_;
    }

    /**
     * @brief Access a mutable reference to the MIT velocity gain.
     * @return Mutable reference. Velocity gain consumed only by MIT control.
     */
    float& kd() noexcept
    {
        return kd_;
    }

    /**
     * @brief Read the MIT velocity gain.
     * @return Velocity gain consumed only by MIT control.
     */
    float kd() const noexcept
    {
        return kd_;
    }

    /**
     * @brief Access a mutable reference to the native motor torque field.
     * @return Mutable reference. N m; feed-forward torque in a command, measured torque in
     *   feedback.
     */
    float& tau() noexcept
    {
        return tau_;
    }

    /**
     * @brief Read the native motor torque field.
     * @return N m; feed-forward torque in a command, measured torque in feedback.
     */
    float tau() const noexcept
    {
        return tau_;
    }

private:

    ArmMotorType   motor_type_ = ArmMotorType::Unknown;
    ArmControlMode mode_	   = ArmControlMode::MIT;

    float q_   = 0.0F;
    float dq_  = 0.0F;
    float kp_  = 0.0F;
    float kd_  = 0.0F;
    float tau_ = 0.0F;
};

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~//

/**
 * @brief Seven native commands in wire order, with the gripper in slot 6.
 */
class ArmLowCmd
{ // команды 7 моторов
public:

    using CommandArray = std::array<ArmMotorCmd, kArmMotorCount>;

    /**
     * @brief Access a mutable reference to the seven-command array.
     * @return Mutable reference. Commands in wire order; slot 6 controls the gripper.
     */
    CommandArray& motor_cmd() noexcept
    {
        return motor_cmd_;
    }

    /**
     * @brief Read the seven-command array.
     * @return Commands in wire order; slot 6 controls the gripper.
     */
    const CommandArray& motor_cmd() const noexcept
    {
        return motor_cmd_;
    }

private:

    CommandArray motor_cmd_{};
};

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~//
/**
 * @brief One decoded native motor feedback slot, before conversion to joint coordinates.
 */
class ArmMotorState
{
public:

    /**
     * @brief Read the native motor position.
     * @return Motor-coordinate angle in rad.
     */
    float q() const noexcept
    {
        return q_;
    }

    /**
     * @brief Read the native motor velocity field.
     * @return Decoded motor-coordinate angular velocity in rad/s.
     */
    float dq() const noexcept
    {
        return dq_;
    }

    /**
     * @brief Read the native motor torque field.
     * @return N m; feed-forward torque in a command, measured torque in feedback.
     */
    float tau() const noexcept
    {
        return tau_;
    }

    /**
     * @brief Read the driver MOS temperature.
     * @return Decoded temperature in degrees C.
     */
    float mos_temperature() const noexcept
    {
        return mos_temperature_;
    }

    /**
     * @brief Read the motor rotor temperature.
     * @return Decoded temperature in degrees C.
     */
    float rotor_temperature() const noexcept
    {
        return rotor_temperature_;
    }

    /**
     * @brief Read the native motor status nibble.
     * @return 0 means disabled, 1 enabled/normal and 8..14 a motor fault; inspect freshness
     *   separately.
     */
    std::uint8_t error() const noexcept
    {
        return error_;
    }

    /**
     * @brief Read the motor ID returned by the native feedback frame.
     * @return One-based wire ID; a slot expects its index plus one.
     */
    std::uint8_t motor_id() const noexcept
    {
        return motor_id_;
    }

    /**
     * @brief Read whether the returned motor ID matched its configured slot.
     * @return ID-validity flag only; it does not certify fresh, enabled or fault-free feedback.
     */
    bool valid() const noexcept
    {
        return valid_;
    }

private:

    friend class ArmMotorControl;

    float q_   = 0.0F;
    float dq_  = 0.0F;
    float tau_ = 0.0F;

    float mos_temperature_	 = 0.0F;
    float rotor_temperature_ = 0.0F;

    std::uint8_t error_	   = 0;
    std::uint8_t motor_id_ = 0;
    bool		 valid_	   = false;
};

//~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~//

/**
 * @brief Seven decoded native motor slots; each slot exposes its own identity validity and status.
 */
class ArmLowState
{ // состояния семи моторов
public:

    using StateArray = std::array<ArmMotorState, kArmMotorCount>;

    /**
     * @brief Read the seven decoded native motor slots.
     * @return Read-only array in wire order; validate each slot before using its measurements.
     */
    const StateArray& motor_state() const noexcept
    {
        return motor_state_;
    }

private:

    friend class ArmMotorControl;

    StateArray motor_state_{};
};

} // namespace rars_arm
