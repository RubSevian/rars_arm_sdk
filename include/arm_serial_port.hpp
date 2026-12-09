/**
 * @file arm_serial_port.hpp
 * @brief Fixed-frame serial transport, CRC checks and coherent feedback receipt metadata.
 */
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <libserial/SerialPort.h>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rars_arm
{

/**
 * @brief Transport counters and the original steady-clock receipt time; resetStatistics() starts a
 *   new counter epoch.
 */
struct SerialStatistics
{
    std::uint64_t valid_frames = 0;
    std::uint64_t invalid_frames = 0;
    std::uint64_t read_timeouts = 0;
    std::uint64_t read_errors = 0;
    bool feedback_received = false;
    std::chrono::steady_clock::time_point last_valid_frame{};
};

/**
 * @brief Sequence and host steady-clock receipt time attached to one CRC-valid payload, not the
 *   getter call time.
 */
struct FeedbackFrame
{
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point received_at{};
};

/**
 * @brief Own a fixed-frame serial port and its receiving thread; callers serialize lifecycle
 *   changes.
 */
class ArmSerialPort
{
public:

    // -------------------- Формат протокола --------------------

    static constexpr std::uint8_t FrameHead = 0xAA;
    static constexpr std::uint8_t FrameTail = 0x55;

    // Полезная часть пакета.
    static constexpr std::size_t FrameDataLength = 59;

    // AA + length + 59 data + CRC16 + 55 = 64 байта.
    static constexpr std::size_t FrameSize = 1 + 1 + FrameDataLength + 2 + 1;

    using Payload = std::array<std::uint8_t, FrameDataLength>;

    using Frame = std::array<std::uint8_t, FrameSize>;

    // -------------------- Конструкторы --------------------

    /**
     * @brief Create a closed /dev/ttyACM0 transport configured for 921600 baud.
     */
    ArmSerialPort();

    /**
     * @brief Create a closed serial transport; no receiving thread is started.
     * @param[in] port_name Serial device path to use when open() is called.
     * @param[in] baud_rate Supported serial bit rate in baud.
     */
    ArmSerialPort(std::string port_name, unsigned int baud_rate);

    /**
     * @brief Stop the receiving thread and close the owned serial port.
     */
    ~ArmSerialPort();

    // Запрещаем копирование, потому что объект владеет serial-портом и отдельным потоком.
    ArmSerialPort(const ArmSerialPort&)			   = delete;
    ArmSerialPort& operator=(const ArmSerialPort&) = delete;

    // Пока также запрещаем перемещение.
    ArmSerialPort(ArmSerialPort&&)			  = delete;
    ArmSerialPort& operator=(ArmSerialPort&&) = delete;

    // -------------------- Настройки --------------------

    /**
     * @brief Change the device path while the port is closed.
     * @param[in] port_name Nonempty serial device path.
     * @return True when the path is accepted; false for an open port or an empty path.
     */
    bool setPortName(const std::string& port_name);

    /**
     * @brief Validate and select the bit rate while the port is closed.
     * @param[in] baud_rate Supported serial bit rate in baud.
     * @return True when the rate is accepted; false for an open port or an unsupported rate.
     */
    bool setBaudRate(unsigned int baud_rate);

    /**
     * @brief Read the configured device path.
     * @return Reference valid for this transport lifetime; coordinate access with configuration
     *   changes.
     */
    [[nodiscard]] const std::string& portName() const noexcept;

    /**
     * @brief Read the configured serial bit rate.
     * @return Bit rate in baud.
     */
    [[nodiscard]] unsigned int baudRate() const noexcept;

    // -------------------- Подключение --------------------

    /**
     * @brief Open the configured device as 8N1 with no flow control.
     *
     * @details Flushes the device buffers. Does not start receiving or send motor commands.
     * @return True if already open or successfully configured; false on an I/O/configuration error.
     */
    bool open();

    /**
     * @brief Join the receiver, flush the device buffers and close the port.
     *
     * @details Closing errors are stored in lastError(); this operation sends no motor-disable
     *   command.
     */
    void close();

    /**
     * @brief Read the serial library open state.
     * @return True if the device handle is open; this does not prove feedback is fresh.
     */
    [[nodiscard]] bool isOpen() const noexcept;

    // -------------------- Передача --------------------

    /**
     * @brief Frame and synchronously transmit one payload under the write lock.
     *
     * @details Adds framing and CRC16. Successful transmission is not an actuator acknowledgment.
     * @param[in] payload The 59 protocol data bytes, including motor and board metadata.
     * @return True if writing and draining succeeded; false when closed or on an I/O error.
     */
    bool sendPayload(const Payload& payload);

    // -------------------- Приём --------------------

    /**
     * @brief Start the owned feedback reader if the port is open.
     *
     * @details A newly started receiver resets packet statistics and the unread-payload flag.
     * @return True if already receiving or the thread was created; false otherwise.
     */
    bool startReceiving();

    /**
     * @brief Request reader shutdown and join the owned thread.
     *
     * @details Read timeouts bound individual byte reads; call from outside the receiving thread.
     */
    void stopReceiving();

    /**
     * @brief Read the receiver run flag.
     * @return True while receiving is requested; this is not a packet-freshness check.
     */
    [[nodiscard]] bool isReceiving() const noexcept;

    /**
     * @brief Consume the newest unread CRC-valid payload.
     * @param[out] payload Output buffer, modified only when an unread payload exists.
     * @return True when a new payload is copied; false otherwise.
     */
    bool getReceivedPayload(Payload& payload);
    /**
     * @brief Consume one payload together with its original receipt metadata.
     *
     * @details Holds the receive lock for both copies and clears the unread flag once.
     * @param[out] payload Output payload, unchanged when no unread frame exists.
     * @param[out] frame Output sequence and steady-clock receipt time belonging to that same
     *   payload.
     * @return True when both outputs are copied atomically; false when no unread frame exists.
     */
    bool getReceivedFrame(Payload& payload, FeedbackFrame& frame);

    /**
     * @brief Copy the most recently accepted payload without consuming it.
     * @return Payload copy; zero-filled before reception or after statistics reset.
     */
    [[nodiscard]] Payload lastReceivedPayload() const;

    /**
     * @brief Inspect whether an unread accepted payload exists.
     * @return True until a consuming read or statistics reset clears the flag.
     */
    [[nodiscard]] bool hasNewPayload() const;

    /**
     * @brief Copy packet counters and the latest valid-frame timestamp.
     * @return A receive-lock-protected statistics snapshot; counters may reset within a connection.
     */
    [[nodiscard]] SerialStatistics statistics() const;

    /**
     * @brief Reset counters, the cached payload and the unread flag under the receive lock.
     *
     * @details The next accepted packet starts a new sequence epoch. Existing consumers must not
     *   treat a reset as continued ordering.
     */
    void resetStatistics();

    /**
     * @brief Copy the latest serial error under the error lock.
     * @return Diagnostic text; an empty string means no stored error.
     */
    [[nodiscard]] std::string lastError() const;

private:

    // -------------------- Упаковка протокола --------------------

    /**
     * @brief Build the fixed 64-byte serial envelope.
     * @param[in] payload The 59 bytes covered by the CRC.
     * @return Header, data length, payload, little-endian CRC16 and tail.
     */
    [[nodiscard]] Frame packFrame(const Payload& payload) const;

    /**
     * @brief Check fixed framing, data length and payload CRC16.
     *
     * @details This validates transport integrity, not motor identity, motor state or freshness.
     * @param[in] frame Complete 64-byte received frame.
     * @param[out] payload Destination payload; only meaningful when validation succeeds.
     * @return True only when framing and CRC match.
     */
    [[nodiscard]] bool validateFrame(const Frame& frame, Payload& payload) const;

    /**
     * @brief Compute the STM32-compatible table-driven payload CRC16.
     *
     * @details The table and update order must stay compatible with the board protocol.
     * @param[in] data Readable data buffer of at least length bytes.
     * @param[in] length Number of data bytes to include.
     * @return CRC initialized with 0xFFFF; framing bytes are not included.
     */
    [[nodiscard]] static std::uint16_t calculateCrc16(const std::uint8_t* data, std::size_t length);

    // -------------------- Работа потока --------------------

    /**
     * @brief Read frames and publish only CRC-valid payloads to the latest-value slot.
     *
     * @details Records sequence and steady-clock receipt time under the same lock as the payload.
     *   Ordinary read timeouts keep the receiver running.
     */
    void receiveLoop();

    /**
     * @brief Find the next frame header and read the remaining fixed-size bytes.
     *
     * @details Uses a 20 ms timeout per byte. CRC verification is performed separately.
     * @param[out] frame Destination frame, valid only when the full read succeeds.
     * @return True for a complete frame; false on stop, timeout or I/O error.
     */
    bool readFrame(Frame& frame);

    // -------------------- Вспомогательные функции --------------------

    /**
     * @brief Translate a supported numeric rate to the serial library enum.
     * @param[in] baud_rate Bit rate in baud.
     * @return The matching LibSerial rate.
     * @throws std::invalid_argument if the rate is not supported.
     */
    [[nodiscard]] static LibSerial::BaudRate toLibSerialBaudRate(unsigned int baud_rate);

    /**
     * @brief Replace the serial diagnostic under the error lock.
     * @param[in] message Diagnostic text, or an empty string to clear it.
     */
    void setLastError(const std::string& message);

private:

    // Конфигурация.
    std::string	 port_name_ = "/dev/ttyACM0";
    unsigned int baud_rate_ = 921600;

    // Непосредственно serial-порт LibSerial.
    LibSerial::SerialPort serial_port_;

    // Поток приёма.
    std::thread		  receive_thread_;
    std::atomic<bool> receiving_{false};

    // Защита отправки, чтобы два потока одновременно
    // не писали в serial.
    mutable std::mutex write_mutex_;

    // Последний принятый payload.
    mutable std::mutex received_mutex_;
    Payload			   last_payload_{};

    // true, когда получен новый корректный пакет.
    bool new_payload_available_ = false;

    SerialStatistics statistics_{};

    // Последняя ошибка.
    mutable std::mutex error_mutex_;
    std::string		   last_error_;
};

} // namespace rars_arm
