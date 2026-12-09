/**
 * @file arm_motor_control.cpp
 * @brief Native motor command codecs and seven-slot feedback decoding.
 */
#include "arm_motor_control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstring>
#include <utility>

namespace rars_arm
{

/**
 * @brief Create protocol codecs for the standard three DM4340 and four DM4310 slots.
 */
ArmMotorControl::ArmMotorControl()
    : ArmMotorControl({ArmMotorType::DM4340,
                       ArmMotorType::DM4340,
                       ArmMotorType::DM4340,
                       ArmMotorType::DM4310,
                       ArmMotorType::DM4310,
                       ArmMotorType::DM4310,
                       ArmMotorType::DM4310})
{}
/**
 * @brief Create protocol codecs for the configured seven motor slots.
 * @param[in] motor_types Motor models in wire order: six arm joints followed by the gripper.
 */
ArmMotorControl::ArmMotorControl(std::array<ArmMotorType, kArmMotorCount> motor_types)
    : dm4310_protocol_{
          -12.5F,
          12.5F,
          -30.0F,
          30.0F,
          0.0F,
          500.0F,
          0.0F,
          5.0F,
          -10.0F,
          10.0F},
      dm4340_protocol_{
          -12.5F,
          12.5F,
          -10.0F,
          10.0F,
          0.0F,
          500.0F,
          0.0F,
          5.0F,
          -28.0F,
          28.0F},
      configured_motor_types_(std::move(motor_types)),
      last_command_motor_types_(configured_motor_types_)
{}

/**
 * @brief Transmit the enable action for all seven configured modes.
 * @param[in,out] serial Open transport used for the outgoing payload.
 * @param[in] modes Control mode selected for each motor slot.
 * @return True if the action payload was transmitted; no physical enable acknowledgment is implied.
 */
bool ArmMotorControl::enable(ArmSerialPort& serial, const ControlModes& modes)
{
    return sendAction(serial, modes, ActionEnable);
}

/**
 * @brief Transmit the disable action for all seven configured modes.
 * @param[in,out] serial Open transport used for the outgoing payload.
 * @param[in] modes Control mode selected for each motor slot.
 * @return True if the payload was transmitted; confirm disabled motor state from feedback.
 */
bool ArmMotorControl::disable(ArmSerialPort& serial, const ControlModes& modes)
{
    return sendAction(serial, modes, ActionDisable);
}

/**
 * @brief Transmit the board action that resets motor zero positions.
 *
 * @details The caller must enforce the disabled-motor precondition.
 * @param[in,out] serial Open transport used for the outgoing payload.
 * @param[in] modes Control mode selected for each motor slot.
 * @return True if the action payload was transmitted.
 */
bool ArmMotorControl::setZero(ArmSerialPort& serial, const ControlModes& modes)
{
    return sendAction(serial, modes, ActionSetZero);
}

/**
 * @brief Repeat a special motor action across all slots and append board metadata.
 * @param[in,out] serial Open outgoing transport.
 * @param[in] modes Control modes encoded in the board mode mask.
 * @param[in] action Board control action code.
 * @return True if the complete payload was transmitted.
 */
bool ArmMotorControl::sendAction(ArmSerialPort& serial,
                                 const ControlModes& modes,
                                 std::uint8_t action)
{
    ArmSerialPort::Payload payload{};

    std::uint8_t special_byte = EnableByte;
    if (action == ActionDisable)
        special_byte = DisableByte;
    else if (action == ActionSetZero)
        special_byte = SetZeroByte;

    const auto special_command = makeSpecialCommand(special_byte);

    for (std::size_t i = 0; i < kArmMotorCount; ++i)
    {
        std::copy(special_command.begin(),
                  special_command.end(),
                  payload.begin() + static_cast<std::ptrdiff_t>(i * 8));
    }

    addProtocolMetadata(payload, modes, action);
    return serial.sendPayload(payload);
}

/**
 * @brief Validate and encode seven commands into one board payload.
 *
 * @details MIT uses q, dq, kp, kd and feed-forward torque; POS_VEL uses q and a positive speed
 *   limit.
 * @param[in,out] serial Open serial transport.
 * @param[in] low_cmd Motor-coordinate commands in configured slot order.
 * @return True if validation and transmission succeeded; false otherwise.
 */
bool ArmMotorControl::write(ArmSerialPort& serial, const ArmLowCmd& low_cmd)
{
    ArmSerialPort::Payload payload{};

    for (std::size_t i = 0; i < kArmMotorCount; ++i)
    {
        const auto& command = low_cmd.motor_cmd()[i];
        if (!validateMotorType(i, command.motor_type()))
            return false;

        if (!validateProtocolLimits(command, i))
            return false;

        std::array<std::uint8_t, 8> frame{};
        if (command.mode() == ArmControlMode::MIT)
            frame = packMitCommand(command);
        else if (command.mode() == ArmControlMode::PositionVelocity)
            frame = packPositionVelocityCommand(command);
        else
        {
            setLastError("Unsupported control mode for motor "
                         + std::to_string(i + 1U) + ".");
            return false;
        }

        std::copy(frame.begin(), frame.end(), payload.begin() + static_cast<std::ptrdiff_t>(i * 8));

        last_command_motor_types_[i] = command.motor_type();
    }

    ControlModes modes{};
    for (std::size_t i = 0; i < kArmMotorCount; ++i)
        modes[i] = low_cmd.motor_cmd()[i].mode();
    addProtocolMetadata(payload, modes, ActionCommand);
    return serial.sendPayload(payload);
}

/**
 * @brief Consume and decode the newest payload without exposing its metadata.
 * @param[in,out] serial Serial transport containing the latest unread payload.
 * @param[out] low_state Output motor states; unchanged when no new payload exists.
 * @return True when a new payload was decoded; individual slots can still be invalid.
 */
bool ArmMotorControl::read(ArmSerialPort& serial, ArmLowState& low_state)
{
    FeedbackFrame frame;
    return readFeedback(serial, low_state, frame);
}

/**
 * @brief Decode a payload while preserving the metadata of that exact received frame.
 *
 * @details Also updates cached protocol-v2, watchdog and action-acknowledgment fields.
 * @param[in,out] serial Serial transport containing the latest unread payload.
 * @param[out] low_state Output states in raw motor coordinates; check each slot valid flag.
 * @param[out] frame Output sequence and steady-clock receipt time copied with the payload.
 * @return True when a new transport payload was consumed, including frames with invalid motor
 *   slots.
 */
bool ArmMotorControl::readFeedback(ArmSerialPort& serial, ArmLowState& low_state, FeedbackFrame& frame)
{
    ArmSerialPort::Payload payload{};

    if (!serial.getReceivedFrame(payload, frame))
        return false;

    protocol_v2_detected_ = payload[ProtocolMarkerIndex] == ProtocolMarker;
    if (protocol_v2_detected_)
    {
        stm32_watchdog_tripped_ = (payload[ProtocolModeMaskIndex] & 0x80U) != 0U;
        last_acknowledged_control_ = payload[ProtocolControlIndex] & 0x03U;
    }

    for (std::size_t i = 0; i < kArmMotorCount; ++i)
        if (!decodeMotorFeedback(payload,
                                 i,
                                 last_command_motor_types_[i],
                                 low_state.motor_state_[i]))
            low_state.motor_state_[i].valid_ = false;

    return true;
}

/**
 * @brief Read whether the most recently decoded payload carries the v2 marker.
 * @return Cached protocol-detection result; not a new serial read.
 */
bool ArmMotorControl::protocolV2Detected() const noexcept
{
    return protocol_v2_detected_;
}

/**
 * @brief Read the board watchdog flag from the last decoded v2 payload.
 * @return Cached board flag; interpret together with protocol detection and feedback age.
 */
bool ArmMotorControl::stm32WatchdogTripped() const noexcept
{
    return stm32_watchdog_tripped_;
}

/**
 * @brief Read the two-bit control action acknowledged by the last v2 payload.
 * @return Cached board action code; not a live motor-state confirmation.
 */
std::uint8_t ArmMotorControl::lastAcknowledgedControl() const noexcept
{
    return last_acknowledged_control_;
}

/**
 * @brief Quantize one MIT command into the native eight-byte motor format.
 * @param[in] command Validated command in motor coordinates: rad, rad/s and N m.
 * @return The eight command bytes using the selected motor model limits.
 */
std::array<std::uint8_t, 8> ArmMotorControl::packMitCommand(const ArmMotorCmd& command)
{
    const auto& protocol = protocolLimits(command.motor_type());

    const float q = command.q();
    const float dq = command.dq();
    const float kp = command.kp();
    const float kd = command.kd();
    const float tau = command.tau();

    const std::uint32_t q_int = floatToUint(q, protocol.position_min, protocol.position_max, 16);

    const std::uint32_t dq_int = floatToUint(dq, protocol.velocity_min, protocol.velocity_max, 12);

    const std::uint32_t kp_int = floatToUint(kp, protocol.kp_min, protocol.kp_max, 12);

    const std::uint32_t kd_int = floatToUint(kd, protocol.kd_min, protocol.kd_max, 12);

    const std::uint32_t tau_int = floatToUint(tau, protocol.torque_min, protocol.torque_max, 12);

    std::array<std::uint8_t, 8> frame{};

    frame[0] = static_cast<std::uint8_t>(q_int >> 8U);

    frame[1] = static_cast<std::uint8_t>(q_int & 0xFFU);

    frame[2] = static_cast<std::uint8_t>(dq_int >> 4U);

    frame[3] = static_cast<std::uint8_t>(((dq_int & 0x0FU) << 4U) | (kp_int >> 8U));

    frame[4] = static_cast<std::uint8_t>(kp_int & 0xFFU);

    frame[5] = static_cast<std::uint8_t>(kd_int >> 4U);

    frame[6] = static_cast<std::uint8_t>(((kd_int & 0x0FU) << 4U) | (tau_int >> 8U));

    frame[7] = static_cast<std::uint8_t>(tau_int & 0xFFU);

    return frame;
}

/**
 * @brief Encode a native position/speed-limit command.
 * @param[in] command Validated motor position in rad and positive speed limit in rad/s.
 * @return Two IEEE float values packed into eight bytes.
 */
std::array<std::uint8_t, 8> ArmMotorControl::packPositionVelocityCommand(
  const ArmMotorCmd& command) const
{
    std::array<std::uint8_t, 8> frame{};
    const float position = command.q();
    const float velocity_limit = command.dq();
    static_assert(sizeof(float) == 4, "Position-velocity protocol requires float32");
    std::memcpy(frame.data(), &position, sizeof(position));
    std::memcpy(frame.data() + sizeof(position), &velocity_limit, sizeof(velocity_limit));
    return frame;
}

/**
 * @brief Append the protocol marker, mode mask and rolling control sequence.
 * @param[in,out] payload Payload whose three metadata bytes are updated in place.
 * @param[in] modes Control modes to encode in the mask.
 * @param[in] action Two-bit board action code.
 */
void ArmMotorControl::addProtocolMetadata(ArmSerialPort::Payload& payload,
                                          const ControlModes& modes,
                                          std::uint8_t action)
{
    payload[ProtocolMarkerIndex] = ProtocolMarker;
    payload[ProtocolModeMaskIndex] = modeMask(modes);
    payload[ProtocolControlIndex] = static_cast<std::uint8_t>(
      ((sequence_++ & 0x3FU) << 2U) | (action & 0x03U));
}

/**
 * @brief Encode POS_VEL selections into one seven-bit mask.
 * @param[in] modes Control mode for each motor slot.
 * @return Bit i is set when slot i uses position/velocity control.
 */
std::uint8_t ArmMotorControl::modeMask(const ControlModes& modes)
{
    std::uint8_t mask = 0;
    for (std::size_t i = 0; i < kArmMotorCount; ++i)
        if (modes[i] == ArmControlMode::PositionVelocity)
            mask |= static_cast<std::uint8_t>(1U << i);
    return mask;
}

/**
 * @brief Build the native eight-byte special-action command.
 * @param[in] special_byte Enable, disable or set-zero command byte.
 * @return Seven 0xFF bytes followed by the selected action byte.
 */
std::array<std::uint8_t, 8> ArmMotorControl::makeSpecialCommand(std::uint8_t special_byte) const
{
    return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, special_byte};
}

/**
 * @brief Decode one native feedback slot using the selected motor model limits.
 *
 * @details The high status nibble is a separate motor status code; ID validity alone does not mean
 *   the motor is enabled or fault-free.
 * @param[in] payload Complete board feedback payload.
 * @param[in] motor_index Zero-based slot index, in the range [0, 7).
 * @param[in] motor_type Motor model used to decode quantized physical values.
 * @param[out] state Output motor state; inspect valid() before using it.
 * @return True when the returned motor ID matches this slot; false for an invalid index/model/ID.
 */
bool ArmMotorControl::decodeMotorFeedback(const ArmSerialPort::Payload& payload,
                                          std::size_t					motor_index,
                                          ArmMotorType					motor_type,
                                          ArmMotorState&				state)
{
    if (motor_index >= kArmMotorCount)
        return false;

    if (motor_type == ArmMotorType::Unknown)
        return false;

    const auto& protocol = protocolLimits(motor_type);

    const std::size_t offset = motor_index * 8;

    const std::uint8_t status = payload[offset];

    const std::uint32_t q_int = (static_cast<std::uint32_t>(payload[offset + 1]) << 8U)
                              | static_cast<std::uint32_t>(payload[offset + 2]);

    const std::uint32_t dq_int = (static_cast<std::uint32_t>(payload[offset + 3]) << 4U)
                               | (static_cast<std::uint32_t>(payload[offset + 4]) >> 4U);

    const std::uint32_t tau_int = (static_cast<std::uint32_t>(payload[offset + 4] & 0x0FU) << 8U)
                                | static_cast<std::uint32_t>(payload[offset + 5]);

    state.motor_id_ = static_cast<std::uint8_t>(status & 0x0FU);

    state.error_ = static_cast<std::uint8_t>((status >> 4U) & 0x0FU);

    state.q_ = uintToFloat(q_int, protocol.position_min, protocol.position_max, 16);

    state.dq_ = uintToFloat(dq_int, protocol.velocity_min, protocol.velocity_max, 12);

    state.tau_ = uintToFloat(tau_int, protocol.torque_min, protocol.torque_max, 12);

    state.mos_temperature_ = static_cast<float>(payload[offset + 6]);

    state.rotor_temperature_ = static_cast<float>(payload[offset + 7]);

    const std::uint8_t expected_id = static_cast<std::uint8_t>(motor_index + 1U);

    /*
     * The first 56 bytes remain the motor's native feedback frames in both
     * protocol revisions.  Their returned motor ID is the authoritative
     * validity check.  Byte 57 in v2 is a best-effort STM freshness snapshot;
     * it can be zero while an FDCAN interrupt is being serviced on another
     * bus, even though the copied native feedback frame is valid.  Do not turn
     * such a valid motor frame into an invalid one here.
     */
    state.valid_ = state.motor_id_ == expected_id;

    return state.valid_;
}

/**
 * @brief Select the physical encoding ranges for a supported motor model.
 * @param[in] motor_type Motor model whose wire ranges are required.
 * @return Reference to this codec instance model limits.
 * @throws std::invalid_argument for an unknown or unsupported motor model.
 */
const ArmMotorControl::MotorProtocolLimits& ArmMotorControl::protocolLimits(
  ArmMotorType motor_type) const
{
    switch (motor_type)
    {
        case ArmMotorType::DM4310:
            return dm4310_protocol_;

        case ArmMotorType::DM4340:
            return dm4340_protocol_;

        case ArmMotorType::Unknown:
            throw std::invalid_argument("Не задан тип двигателя.");
    }

    throw std::invalid_argument("Неизвестный тип двигателя.");
}

/**
 * @brief Check a command motor model against the configured slot.
 * @param[in] motor_index Zero-based motor slot.
 * @param[in] motor_type Model supplied by the caller.
 * @return True only for a configured matching model; false with a stored diagnostic otherwise.
 */
bool ArmMotorControl::validateMotorType(std::size_t motor_index, ArmMotorType motor_type)
{
    if (motor_index >= kArmMotorCount)
    {
        setLastError("Недопустимый индекс мотора.");
        return false;
    }

    if (motor_type == ArmMotorType::Unknown)
    {
        setLastError("Тип двигателя не задан.");
        return false;
    }

    if (motor_type != configured_motor_types_[motor_index])
    {
        setLastError("Тип двигателя не совпадает с конфигурацией руки.");
        return false;
    }

    return true;
}

/**
 * @brief Check finite command values against model-specific wire ranges.
 *
 * @details Checks protocol encoding limits; joint-coordinate mechanical limits belong to RarsArm.
 * @param[in] command Motor-coordinate command to validate.
 * @param[in] motor_index Zero-based slot index used in diagnostics.
 * @return True when all mode-relevant command fields are representable.
 */
bool ArmMotorControl::validateProtocolLimits(const ArmMotorCmd& command,
                                             std::size_t motor_index)
{
    if (motor_index >= kArmMotorCount)
    {
        setLastError("Invalid motor index.");
        return false;
    }

    const auto& protocol = protocolLimits(command.motor_type());
    const std::string prefix = "Motor " + std::to_string(motor_index + 1U) + ": ";

    const auto in_range = [](float value, float minimum, float maximum) {
        return std::isfinite(value) && value >= minimum && value <= maximum;
    };

    if (!in_range(command.q(), protocol.position_min, protocol.position_max))
    {
        setLastError(prefix + "position is outside protocol limits.");
        return false;
    }
    const bool velocity_valid = command.mode() == ArmControlMode::PositionVelocity
                                  ? std::isfinite(command.dq()) && command.dq() > 0.0F
                                      && command.dq() <= protocol.velocity_max
                                  : in_range(command.dq(), protocol.velocity_min,
                                             protocol.velocity_max);
    if (!velocity_valid)
    {
        setLastError(prefix + "velocity is outside protocol limits.");
        return false;
    }
    if (command.mode() == ArmControlMode::MIT
        && !in_range(command.tau(), protocol.torque_min, protocol.torque_max))
    {
        setLastError(prefix + "torque is outside protocol limits.");
        return false;
    }
    if (command.mode() == ArmControlMode::MIT
        && !in_range(command.kp(), protocol.kp_min, protocol.kp_max))
    {
        setLastError(prefix + "kp is outside protocol limits.");
        return false;
    }
    if (command.mode() == ArmControlMode::MIT
        && !in_range(command.kd(), protocol.kd_min, protocol.kd_max))
    {
        setLastError(prefix + "kd is outside protocol limits.");
        return false;
    }

    return true;
}

/**
 * @brief Clamp and linearly quantize a physical value to an unsigned field.
 * @param[in] value Physical value to encode.
 * @param[in] value_min Lower physical endpoint.
 * @param[in] value_max Upper physical endpoint.
 * @param[in] bits Field width in bits, valid for the configured wire format.
 * @return Integer code in [0, 2^bits - 1].
 */
std::uint32_t ArmMotorControl::floatToUint(float		value,
                                           float		value_min,
                                           float		value_max,
                                           unsigned int bits)
{
    value = std::clamp(value, value_min, value_max);

    const float span = value_max - value_min;

    const std::uint32_t maximum_integer = (1U << bits) - 1U;

    const float normalized = (value - value_min) / span;

    return static_cast<std::uint32_t>(normalized * static_cast<float>(maximum_integer));
}

/**
 * @brief Linearly decode an unsigned protocol field to physical units.
 * @param[in] value Unsigned field value.
 * @param[in] value_min Lower physical endpoint.
 * @param[in] value_max Upper physical endpoint.
 * @param[in] bits Field width in bits.
 * @return Decoded physical value using the specified endpoint range.
 */
float ArmMotorControl::uintToFloat(std::uint32_t value,
                                   float		 value_min,
                                   float		 value_max,
                                   unsigned int	 bits)
{
    const std::uint32_t maximum_integer = (1U << bits) - 1U;

    const float span = value_max - value_min;

    return static_cast<float>(value) * span / static_cast<float>(maximum_integer) + value_min;
}

/**
 * @brief Replace the codec diagnostic.
 * @param[in] message Diagnostic text, or an empty string to clear it.
 */
void ArmMotorControl::setLastError(const std::string& message)
{
    last_error_ = message;
}

/**
 * @brief Copy the most recent codec diagnostic.
 * @return Diagnostic text; callers serialize access to this codec.
 */
std::string ArmMotorControl::lastError() const
{
    return last_error_;
}

} // namespace rars_arm
