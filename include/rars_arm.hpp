/**
 * @file rars_arm.hpp
 * @brief Guarded arm SDK lifecycle, joint-coordinate commands and feedback snapshots.
 */
#pragma once

#include "arm_motor_control.hpp"
#include "arm_serial_port.hpp"
#include "arm_types.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace rars_arm
{

/**
 * @brief Per-joint motor model, direction, zero offset and mechanical limits in rad, rad/s and N m.
 */
struct MotorConfiguration
{
    ArmMotorType type = ArmMotorType::Unknown;
    float direction = 1.0F;
    float zero_offset = 0.0F;
    float joint_position_min = -1.5F;
    float joint_position_max = 1.5F;
    float joint_velocity_max = 2.57F;
    float joint_torque_max = 5.0F;
};

/**
 * @brief Serial, gain, control-mode and feedback-watchdog settings for six arm joints and one
 *   gripper.
 */
struct ArmConfiguration
{
    std::string port_name = "/dev/ttyACM0";
    unsigned int baud_rate = 921600;

    std::array<float, kArmMotorCount> default_kp{
      60.0F, 60.0F, 60.0F, 20.0F, 20.0F, 20.0F, 20.0F};
    std::array<float, kArmMotorCount> default_kd{
      1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F};
    // Arm joints use the motor's internal position-velocity controller;
    // the current RARS01 gripper keeps MIT torque control.
    std::array<ArmControlMode, kArmMotorCount> control_modes{
      ArmControlMode::PositionVelocity, ArmControlMode::PositionVelocity,
      ArmControlMode::PositionVelocity, ArmControlMode::PositionVelocity,
      ArmControlMode::PositionVelocity, ArmControlMode::PositionVelocity,
      ArmControlMode::MIT};
    std::array<float, kArmMotorCount> position_velocity_limits{
      2.0F, 2.0F, 2.0F, 3.0F, 3.0F, 3.0F, 2.0F};
    // The SDK caller streams commands at this rate. STM32 only measures the
    // independent command timeout; it does not generate trajectories.
    float command_rate_hz = 100.0F;
    // std::array<float, kArmMotorCount> default_kp{
    //   0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    // std::array<float, kArmMotorCount> default_kd{
    //   0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};


    // Entries 0..5 are arm joints; entry 6 is the gripper motor.
    std::array<MotorConfiguration, kArmMotorCount> motors{{
      {ArmMotorType::DM4340, 1.0F, 0.0F, -2.8F, 2.8F, 2.57F, 15.0F},
      {ArmMotorType::DM4340, 1.0F, 0.0F, 0.0F, 3.5F, 2.57F, 20.0F},
      {ArmMotorType::DM4340, 1.0F, 0.0F, 0.0F, 3.14F, 2.57F, 20.0F},
      {ArmMotorType::DM4310, 1.0F, 0.0F, -2.0F, 1.4F, 4.57F, 7.0F},
      {ArmMotorType::DM4310, 1.0F, 0.0F, -1.57F, 1.57F, 4.57F, 7.0F},
      {ArmMotorType::DM4310, 1.0F, 0.0F, -3.14F, 3.14F, 4.57F, 5.0F},
      {ArmMotorType::DM4310, 1.0F, 0.0F, 0.0F, 1.4F, 4.57F, 5.0F},
    }};

    bool feedback_watchdog_enabled = true;
    std::chrono::milliseconds feedback_timeout{200};
    std::chrono::milliseconds initial_feedback_grace{1000};
};

/**
 * @brief Decoded joint-coordinate values with independent motor-ID validity and motor status flags;
 *   slot 6 is the gripper.
 */
struct JointState
{
    std::array<float, kArmMotorCount> position{};
    std::array<float, kArmMotorCount> velocity{};
    std::array<float, kArmMotorCount> torque{};
    std::array<float, kArmMotorCount> mos_temperature{};
    std::array<float, kArmMotorCount> rotor_temperature{};
    // DAMIAO status nibble: 0=disabled, 1=enabled/normal, 8..14=fault.
    // The field keeps its historical name for API compatibility.
    std::array<std::uint8_t, kArmMotorCount> error{};
    std::array<std::uint8_t, kArmMotorCount> motor_id{};
    std::array<bool, kArmMotorCount> valid{};
};

/**
 * @brief One decoded joint snapshot paired with the sequence and receipt time of the same transport
 *   frame.
 */
struct JointFeedback
{
    JointState joints;
    FeedbackFrame frame;
};

/**
 * @brief Local transport/enable state and cached feedback diagnostics; not independent proof of
 *   motor power-off.
 */
struct CommunicationStatus
{
    bool connected = false;
    bool enabled = false;
    bool feedback_received = false;
    bool watchdog_armed = false;
    bool watchdog_tripped = false;
    bool protocol_v2_detected = false;
    bool stm32_watchdog_tripped = false;
    std::uint8_t last_acknowledged_control = 0;
    int board_temperature_c = -1;
    std::chrono::milliseconds feedback_age{0};
    std::uint64_t valid_frames = 0;
    std::uint64_t invalid_frames = 0;
    std::uint64_t read_timeouts = 0;
    std::uint64_t read_errors = 0;
};

/**
 * @brief Own a guarded seven-motor serial SDK; construction is passive and hardware actions require
 *   explicit calls.
 */
class RarsArm
{
public:
    using MotorValues = std::array<float, kArmMotorCount>;

    /**
     * @brief Validate configuration and construct a disconnected SDK instance.
     * @param[in] configuration Port, motor transforms, control modes, gains and watchdog settings.
     * @throws std::invalid_argument if configuration values violate the supported ranges.
     */
    explicit RarsArm(ArmConfiguration configuration = {});
    /**
     * @brief Perform best-effort motor disable and release the owned serial transport.
     */
    ~RarsArm();

    RarsArm(const RarsArm&) = delete;
    RarsArm& operator=(const RarsArm&) = delete;
    RarsArm(RarsArm&&) = delete;
    RarsArm& operator=(RarsArm&&) = delete;

    /**
     * @brief Open the configured serial device and start feedback reception.
     *
     * @details Does not enable motors. Resets local enable/watchdog state on a new connection.
     * @return True if already connected or both startup steps succeeded; false otherwise.
     */
    bool connect();
    /**
     * @brief Best-effort disable locally enabled motors, then close the transport.
     *
     * @details Does not throw on the shutdown path; sending disable is not proof of physical
     *   power-off.
     */
    void disconnect() noexcept;

    /**
     * @brief Read whether the port is open and reception is requested.
     * @return Local connection state; use communicationStatus() to inspect feedback freshness.
     */
    [[nodiscard]] bool isConnected() const noexcept;
    /**
     * @brief Read the local SDK enable flag.
     * @return True after successful enable transmission; this is not independent motor feedback.
     */
    [[nodiscard]] bool isEnabled() const noexcept;

    /**
     * @brief Transmit the proven two-frame enable sequence with a 200 ms separation.
     *
     * @details Requires a connected receiver, clears pre-enable feedback and leaves the feedback
     *   watchdog unarmed until the first cyclic command.
     * @return True when both enable transmissions succeed; false otherwise.
     */
    bool enable();
    /**
     * @brief Transmit disable and clear the local enable/watchdog flags on success.
     *
     * @details Physical disable must be confirmed from fresh feedback by the caller.
     * @return True when the disable payload was sent; false if disconnected or transmission fails.
     */
    bool disable();

    /**
     * @brief Transmit set-zero only when connected and locally disabled.
     *
     * @details This changes hardware zero references; normal mission control must not invoke it.
     * @return True when the action was sent; false if enabled, disconnected or transmission fails.
     */
    bool setZero();

    /**
     * @brief Send an all-MIT command through the common guarded send path.
     *
     * @details Fails if the modes selected before enable are not all MIT.
     * @param[in] position Seven joint targets in rad; index 6 is the gripper linkage angle.
     * @param[in] velocity Seven desired joint velocities in rad/s; ignored for POS_VEL slots.
     * @param[in] kp Seven MIT position gains; ignored for POS_VEL slots.
     * @param[in] kd Seven MIT velocity gains; ignored for POS_VEL slots.
     * @param[in] torque Seven feed-forward joint torques in N m; ignored for POS_VEL slots.
     * @return True when all checks and transmission succeed; false otherwise.
     */
    bool sendMit(const MotorValues& position,
                 const MotorValues& velocity,
                 const MotorValues& kp,
                 const MotorValues& kd,
                 const MotorValues& torque);

    /**
     * @brief Send commands using the control modes chosen before enable.
     *
     * @details POS_VEL slots use configured positive speed limits. MIT slots use all supplied
     *   command arrays.
     * @param[in] position Seven joint targets in rad; index 6 is the gripper linkage angle.
     * @param[in] velocity Seven desired joint velocities in rad/s; ignored for POS_VEL slots.
     * @param[in] kp Seven MIT position gains; ignored for POS_VEL slots.
     * @param[in] kd Seven MIT velocity gains; ignored for POS_VEL slots.
     * @param[in] torque Seven feed-forward joint torques in N m; ignored for POS_VEL slots.
     * @return True when all checks and transmission succeed; false otherwise.
     */
    bool sendConfigured(const MotorValues& position,
                        const MotorValues& velocity,
                        const MotorValues& kp,
                        const MotorValues& kd,
                        const MotorValues& torque);

    /**
     * @brief Send configured-mode position targets using default gains and zero feed-forward.
     * @param[in] position Seven joint-coordinate positions in rad.
     * @return The guarded configured-command send result.
     */
    bool sendPositionTargets(const MotorValues& position);

    /**
     * @brief Replace selected modes only while motors are locally disabled.
     *
     * @details Does not send commands. Subsequent transmission still validates the selected modes.
     * @param[in] modes Control mode for each of the seven slots.
     * @return True when replaced; false while enabled.
     */
    bool setControlModes(const ArmMotorControl::ControlModes& modes);
    /**
     * @brief Copy the currently selected motor control modes.
     * @return Seven configured modes under the operation lock.
     */
    [[nodiscard]] ArmMotorControl::ControlModes controlModes() const;

    /**
     * @brief Consume the latest unread feedback in raw motor coordinates.
     * @param[out] state Output state; unchanged when no new payload is available.
     * @return True for a newly consumed payload; check per-motor validity and status separately.
     */
    bool tryReadState(ArmLowState& state);

    /**
     * @brief Consume feedback and convert motor values to configured joint coordinates.
     * @param[out] state Output joint state, assigned only when a new payload is available.
     * @return True when a new payload is consumed; each joint still has its own validity/status
     *   flags.
     */
    bool tryReadJointState(JointState& state);
    /**
     * @brief Read joint values with the sequence and receipt time of one accepted frame.
     *
     * @details Positions are rad, velocities rad/s, torques N m and temperatures degrees C. Slot 6
     *   is the gripper; no getter-time timestamp is substituted.
     * @param[out] feedback Output joint state and matching frame metadata; use only when the call
     *   returns true.
     * @return True when a new payload was consumed, not a claim that every motor is healthy.
     */
    bool tryReadJointFeedback(JointFeedback& feedback);

    /**
     * @brief Collect local connection, watchdog and cached protocol diagnostics.
     *
     * @details Reading this snapshot does not consume a payload or refresh its original receipt
     *   time.
     * @return Communication snapshot with feedback age in milliseconds.
     */
    [[nodiscard]] CommunicationStatus communicationStatus() const;

    /// Host timestamp of the first accepted cyclic send, empty outside a stream.
    /// Compare FeedbackFrame::received_at against this same watchdog boundary.
    [[nodiscard]] std::optional<std::chrono::steady_clock::time_point> controlStreamStartedAt() const;

    /**
     * @brief Access the configuration owned by this SDK instance.
     * @return Const reference valid for the instance lifetime; coordinate access with mode changes.
     */
    [[nodiscard]] const ArmConfiguration& configuration() const noexcept;
    /**
     * @brief Copy the SDK diagnostic under the error lock.
     * @return Diagnostic text; an empty string means no stored error.
     */
    [[nodiscard]] std::string lastError() const;

private:
    /**
     * @brief Serialize a connected-state check and coherent feedback decode.
     * @param[out] state Output raw motor-coordinate states.
     * @param[in] frame Original sequence and steady-clock receipt time for the same payload.
     * @return True when a new payload is consumed; false when disconnected or no unread payload
     *   exists.
     */
    bool readState(ArmLowState& state, FeedbackFrame& frame);
    /**
     * @brief Validate communication, modes, gains and motor mechanical limits.
     * @param[in] configuration Complete configuration to validate before opening hardware.
     * @throws std::invalid_argument for an unsupported or inconsistent configuration.
     */
    static void validateConfiguration(const ArmConfiguration& configuration);
    /**
     * @brief Extract motor models in configured wire order.
     * @param[in] configuration Configuration holding the seven motor slots.
     * @return Model array with six arm joints followed by the gripper.
     */
    [[nodiscard]] static std::array<ArmMotorType, kArmMotorCount> motorTypes(
      const ArmConfiguration& configuration) noexcept;
    /**
     * @brief Check all seven values for NaN and infinity.
     * @param[in] values Seven physical command values to inspect.
     * @return True only when every entry is finite.
     */
    [[nodiscard]] static bool allFinite(const MotorValues& values) noexcept;
    /**
     * @brief Check joint targets against configured limits plus the existing representation
     *   allowance.
     *
     * @details Uses the existing 0.008 rad allowance; this method does not change mechanical
     *   calibration.
     * @param[in] position Seven joint-coordinate positions in rad.
     * @param[out] invalid_index First rejected zero-based index; only meaningful when the return
     *   value is false.
     * @return True when all positions lie within the checked ranges.
     */
    [[nodiscard]] bool positionsWithinLimits(const MotorValues& position,
                                             std::size_t& invalid_index) const noexcept;
    /**
     * @brief Evaluate feedback age against the normal timeout or initial grace period.
     * @param[in] statistics Transport counters and original last-valid-frame timestamp.
     * @param[in] now Current steady-clock time.
     * @return False if the watchdog is disabled; otherwise true when the applicable feedback
     *   deadline is exceeded.
     */
    [[nodiscard]] bool watchdogTripped(const SerialStatistics& statistics,
                                       std::chrono::steady_clock::time_point now) const noexcept;
    /**
     * @brief Replace the SDK diagnostic under the error lock.
     * @param[in] message Diagnostic text, moved into storage.
     */
    void setLastError(std::string message);
    /**
     * @brief Attach the current transport diagnostic to an operation context.
     * @param[in] context Human-readable operation context.
     */
    void copySerialError(const std::string& context);
    /**
     * @brief Attach the current codec diagnostic to an operation context.
     * @param[in] context Human-readable operation context.
     */
    void copyMotorError(const std::string& context);
    /**
     * @brief Guard, transform and send one cyclic seven-motor command.
     *
     * @details Serializes operations, checks feedback age and joint limits, converts joint targets
     *   to motor coordinates and arms the feedback watchdog after the first successful send.
     * @param[in] position Seven joint targets in rad; index 6 is the gripper linkage angle.
     * @param[in] velocity Seven desired joint velocities in rad/s; ignored for POS_VEL slots.
     * @param[in] kp Seven MIT position gains; ignored for POS_VEL slots.
     * @param[in] kd Seven MIT velocity gains; ignored for POS_VEL slots.
     * @param[in] torque Seven feed-forward joint torques in N m; ignored for POS_VEL slots.
     * @param[in] modes Modes that must match the configuration selected before enable.
     * @return True only after validation and successful transmission.
     */
    bool sendWithModes(const MotorValues& position,
                       const MotorValues& velocity,
                       const MotorValues& kp,
                       const MotorValues& kd,
                       const MotorValues& torque,
                       const ArmMotorControl::ControlModes& modes);

private:
    ArmConfiguration configuration_;
    ArmSerialPort serial_;
    ArmMotorControl motor_control_;

    mutable std::mutex operation_mutex_;
    mutable std::mutex error_mutex_;
    bool enabled_ = false;
    bool watchdog_armed_ = false;
    std::chrono::steady_clock::time_point watchdog_armed_at_{};
    std::string last_error_;
};

} // namespace rars_arm
