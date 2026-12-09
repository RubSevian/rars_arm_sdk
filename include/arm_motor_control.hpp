/**
 * @file arm_motor_control.hpp
 * @brief Native motor command codecs and seven-slot feedback decoding.
 */
#pragma once

#include "arm_serial_port.hpp"
#include "arm_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rars_arm
{

/**
 * @brief Encode seven motor commands and decode feedback; the owning SDK serializes access to
 *   cached protocol state.
 */
class ArmMotorControl
{
public:

    /**
     * @brief Create protocol codecs for the standard three DM4340 and four DM4310 slots.
     */
    ArmMotorControl();
    /**
     * @brief Create protocol codecs for the configured seven motor slots.
     * @param[in] motor_types Motor models in wire order: six arm joints followed by the gripper.
     */
    explicit ArmMotorControl(std::array<ArmMotorType, kArmMotorCount> motor_types);

    using ControlModes = std::array<ArmControlMode, kArmMotorCount>;

    /**
     * @brief Transmit the enable action for all seven configured modes.
     * @param[in,out] serial Open transport used for the outgoing payload.
     * @param[in] modes Control mode selected for each motor slot.
     * @return True if the action payload was transmitted; no physical enable acknowledgment is
     *   implied.
     */
    bool enable(ArmSerialPort& serial, const ControlModes& modes);

    /**
     * @brief Transmit the disable action for all seven configured modes.
     * @param[in,out] serial Open transport used for the outgoing payload.
     * @param[in] modes Control mode selected for each motor slot.
     * @return True if the payload was transmitted; confirm disabled motor state from feedback.
     */
    bool disable(ArmSerialPort& serial, const ControlModes& modes);

    /**
     * @brief Transmit the board action that resets motor zero positions.
     *
     * @details The caller must enforce the disabled-motor precondition.
     * @param[in,out] serial Open transport used for the outgoing payload.
     * @param[in] modes Control mode selected for each motor slot.
     * @return True if the action payload was transmitted.
     */
    bool setZero(ArmSerialPort& serial, const ControlModes& modes);

    /**
     * @brief Validate and encode seven commands into one board payload.
     *
     * @details MIT uses q, dq, kp, kd and feed-forward torque; POS_VEL uses q and a positive speed
     *   limit.
     * @param[in,out] serial Open serial transport.
     * @param[in] command Motor-coordinate commands in configured slot order.
     * @return True if validation and transmission succeeded; false otherwise.
     */
    bool write(ArmSerialPort& serial, const ArmLowCmd& command);

    /**
     * @brief Consume and decode the newest payload without exposing its metadata.
     * @param[in,out] serial Serial transport containing the latest unread payload.
     * @param[out] state Output motor states; unchanged when no new payload exists.
     * @return True when a new payload was decoded; individual slots can still be invalid.
     */
    bool read(ArmSerialPort& serial, ArmLowState& state);
    /**
     * @brief Decode a payload while preserving the metadata of that exact received frame.
     *
     * @details Also updates cached protocol-v2, watchdog and action-acknowledgment fields.
     * @param[in,out] serial Serial transport containing the latest unread payload.
     * @param[out] state Output states in raw motor coordinates; check each slot valid flag.
     * @param[out] frame Output sequence and steady-clock receipt time copied with the payload.
     * @return True when a new transport payload was consumed, including frames with invalid motor
     *   slots.
     */
    bool readFeedback(ArmSerialPort& serial, ArmLowState& state, FeedbackFrame& frame);

    /**
     * @brief Read whether the most recently decoded payload carries the v2 marker.
     * @return Cached protocol-detection result; not a new serial read.
     */
    [[nodiscard]] bool protocolV2Detected() const noexcept;
    /**
     * @brief Read the board watchdog flag from the last decoded v2 payload.
     * @return Cached board flag; interpret together with protocol detection and feedback age.
     */
    [[nodiscard]] bool stm32WatchdogTripped() const noexcept;
    /**
     * @brief Read the two-bit control action acknowledged by the last v2 payload.
     * @return Cached board action code; not a live motor-state confirmation.
     */
    [[nodiscard]] std::uint8_t lastAcknowledgedControl() const noexcept;

    /**
     * @brief Copy the most recent codec diagnostic.
     * @return Diagnostic text; callers serialize access to this codec.
     */
    [[nodiscard]] std::string lastError() const;

private:

    /**
     * @brief Motor-model encoding endpoints; these are wire ranges, not joint mechanical limits.
     */
    /**
     * @brief Motor protocol limits state and value representation used by this component.
     */
    struct MotorProtocolLimits
    {
        float position_min;
        float position_max;

        float velocity_min;
        float velocity_max;

        float kp_min;
        float kp_max;

        float kd_min;
        float kd_max;

        float torque_min;
        float torque_max;
    };

private:

    /**
     * @brief Quantize one MIT command into the native eight-byte motor format.
     * @param[in] command Validated command in motor coordinates: rad, rad/s and N m.
     * @return The eight command bytes using the selected motor model limits.
     */
    [[nodiscard]] std::array<std::uint8_t, 8> packMitCommand(const ArmMotorCmd& command);

    /**
     * @brief Encode a native position/speed-limit command.
     * @param[in] command Validated motor position in rad and positive speed limit in rad/s.
     * @return Two IEEE float values packed into eight bytes.
     */
    [[nodiscard]] std::array<std::uint8_t, 8> packPositionVelocityCommand(
      const ArmMotorCmd& command) const;

    /**
     * @brief Build the native eight-byte special-action command.
     * @param[in] special_byte Enable, disable or set-zero command byte.
     * @return Seven 0xFF bytes followed by the selected action byte.
     */
    [[nodiscard]] std::array<std::uint8_t, 8> makeSpecialCommand(std::uint8_t special_byte) const;

    /**
     * @brief Repeat a special motor action across all slots and append board metadata.
     * @param[in,out] serial Open outgoing transport.
     * @param[in] modes Control modes encoded in the board mode mask.
     * @param[in] action Board control action code.
     * @return True if the complete payload was transmitted.
     */
    bool sendAction(ArmSerialPort& serial,
                    const ControlModes& modes,
                    std::uint8_t action);

    /**
     * @brief Append the protocol marker, mode mask and rolling control sequence.
     * @param[in,out] payload Payload whose three metadata bytes are updated in place.
     * @param[in] modes Control modes to encode in the mask.
     * @param[in] action Two-bit board action code.
     */
    void addProtocolMetadata(ArmSerialPort::Payload& payload,
                             const ControlModes& modes,
                             std::uint8_t action);

    /**
     * @brief Encode POS_VEL selections into one seven-bit mask.
     * @param[in] modes Control mode for each motor slot.
     * @return Bit i is set when slot i uses position/velocity control.
     */
    [[nodiscard]] static std::uint8_t modeMask(const ControlModes& modes);

    /**
     * @brief Decode one native feedback slot using the selected motor model limits.
     *
     * @details The high status nibble is a separate motor status code; ID validity alone does not
     *   mean the motor is enabled or fault-free.
     * @param[in] payload Complete board feedback payload.
     * @param[in] motor_index Zero-based slot index, in the range [0, 7).
     * @param[in] motor_type Motor model used to decode quantized physical values.
     * @param[out] state Output motor state; inspect valid() before using it.
     * @return True when the returned motor ID matches this slot; false for an invalid
     *   index/model/ID.
     */
    bool decodeMotorFeedback(const ArmSerialPort::Payload& payload,
                             std::size_t				   motor_index,
                             ArmMotorType				   motor_type,
                             ArmMotorState&				   state);

    /**
     * @brief Select the physical encoding ranges for a supported motor model.
     * @param[in] motor_type Motor model whose wire ranges are required.
     * @return Reference to this codec instance model limits.
     * @throws std::invalid_argument for an unknown or unsupported motor model.
     */
    [[nodiscard]] const MotorProtocolLimits& protocolLimits(ArmMotorType motor_type) const;

    /**
     * @brief Check a command motor model against the configured slot.
     * @param[in] motor_index Zero-based motor slot.
     * @param[in] motor_type Model supplied by the caller.
     * @return True only for a configured matching model; false with a stored diagnostic otherwise.
     */
    bool validateMotorType(std::size_t motor_index, ArmMotorType motor_type);
    /**
     * @brief Check finite command values against model-specific wire ranges.
     *
     * @details Checks protocol encoding limits; joint-coordinate mechanical limits belong to
     *   RarsArm.
     * @param[in] command Motor-coordinate command to validate.
     * @param[in] motor_index Zero-based slot index used in diagnostics.
     * @return True when all mode-relevant command fields are representable.
     */
    bool validateProtocolLimits(const ArmMotorCmd& command, std::size_t motor_index);

    /**
     * @brief Clamp and linearly quantize a physical value to an unsigned field.
     * @param[in] value Physical value to encode.
     * @param[in] value_min Lower physical endpoint.
     * @param[in] value_max Upper physical endpoint.
     * @param[in] bits Field width in bits, valid for the configured wire format.
     * @return Integer code in [0, 2^bits - 1].
     */
    static std::uint32_t floatToUint(float		  value,
                                     float		  value_min,
                                     float		  value_max,
                                     unsigned int bits);

    /**
     * @brief Linearly decode an unsigned protocol field to physical units.
     * @param[in] value Unsigned field value.
     * @param[in] value_min Lower physical endpoint.
     * @param[in] value_max Upper physical endpoint.
     * @param[in] bits Field width in bits.
     * @return Decoded physical value using the specified endpoint range.
     */
    static float uintToFloat(std::uint32_t value,
                             float		   value_min,
                             float		   value_max,
                             unsigned int  bits);

    /**
     * @brief Replace the codec diagnostic.
     * @param[in] message Diagnostic text, or an empty string to clear it.
     */
    void setLastError(const std::string& message);

private:

    static constexpr std::uint8_t EnableByte  = 0xFC;
    static constexpr std::uint8_t DisableByte = 0xFD;
    static constexpr std::uint8_t SetZeroByte = 0xFE;
    static constexpr std::uint8_t ProtocolMarker = 0xA2;
    static constexpr std::size_t ProtocolMarkerIndex = 56;
    static constexpr std::size_t ProtocolModeMaskIndex = 57;
    static constexpr std::size_t ProtocolControlIndex = 58;
    static constexpr std::uint8_t ActionCommand = 0;
    static constexpr std::uint8_t ActionEnable = 1;
    static constexpr std::uint8_t ActionDisable = 2;
    static constexpr std::uint8_t ActionSetZero = 3;

    const MotorProtocolLimits dm4310_protocol_;
    const MotorProtocolLimits dm4340_protocol_;

    std::array<ArmMotorType, kArmMotorCount> configured_motor_types_;

    std::array<ArmMotorType, kArmMotorCount> last_command_motor_types_;

    std::uint8_t sequence_ = 0;
    bool protocol_v2_detected_ = false;
    bool stm32_watchdog_tripped_ = false;
    std::uint8_t last_acknowledged_control_ = 0;

    std::string last_error_;
};

} // namespace rars_arm
