/**
 * @file feedback_snapshot_test.cpp
 * @brief Feedback snapshot test assertion fixtures and regression contracts.
 */
// Virtual serial feedback only. The arm is connected to this test's PTY.
#include "rars_arm.hpp"
#include <cassert>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <type_traits>
#include <pty.h>
#include <sys/ioctl.h>
#include <unistd.h>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using rars_arm::ArmSerialPort;

static_assert(std::is_member_function_pointer_v<decltype(&rars_arm::RarsArm::tryReadState)>);
static_assert(std::is_member_function_pointer_v<decltype(&rars_arm::ArmMotorControl::read)>);
static_assert(std::is_member_function_pointer_v<decltype(&ArmSerialPort::getReceivedPayload)>);

/**
 * @brief Build a valid serial-feedback fixture frame containing the requested sequence marker and
 *   CRC.
 * @param[in] sequence Producer sequence used to distinguish newly accepted evidence from repeated
 *   snapshots.
 * @return Current `frame` value.
 */
ArmSerialPort::Frame packet(unsigned sequence) {
    ArmSerialPort::Frame frame{};
    frame.front() = ArmSerialPort::FrameHead;
    frame[1] = ArmSerialPort::FrameDataLength;
    frame.back() = ArmSerialPort::FrameTail;
    for (unsigned i = 0; i < rars_arm::kArmMotorCount; ++i) {
        frame[2 + 8*i] = 0x11 + i;
        frame[2 + 8*i + 6] = sequence;
    }
    uint16_t crc = 0xFFFF;
    for (size_t i = 2; i < 2 + ArmSerialPort::FrameDataLength; ++i) {
        crc ^= uint16_t(frame[i]) << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x8005 : 0);
    }
    frame[2 + ArmSerialPort::FrameDataLength] = crc & 0xFF;
    frame[3 + ArmSerialPort::FrameDataLength] = crc >> 8;
    return frame;
}

/**
 * @brief Write a complete CRC-protected feedback fixture frame to the test descriptor.
 * @param[in] fd Fd value in the representation given by `int fd`.
 * @param[in] sequence Producer sequence used to distinguish newly accepted evidence from repeated
 *   snapshots.
 */
void send_packet(int fd, unsigned sequence) {
    auto frame = packet(sequence);
    assert(write(fd, frame.data(), frame.size()) == ssize_t(frame.size()));
}

/**
 * @brief Wait for frame.
 * @param arm Arm exposing `communicationStatus`.
 * @param[in] sequence Producer sequence used to distinguish newly accepted evidence from repeated
 *   snapshots.
 */
void wait_for_frame(rars_arm::RarsArm& arm, uint64_t sequence) {
    const auto deadline = Clock::now() + 2s;
    while (arm.communicationStatus().valid_frames != sequence && Clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
    assert(arm.communicationStatus().valid_frames == sequence);
}

/**
 * @brief Run the assertions and fixtures for feedback snapshot contracts.
 * @return Process exit status: zero for normal completion, otherwise the implemented failure code.
 */
int main() {
    int master = -1, slave = -1;
    char path[128]{};
    assert(openpty(&master, &slave, path, nullptr, nullptr) == 0);
    assert(std::string(path).compare(0, 9, "/dev/pts/") == 0);
    rars_arm::ArmConfiguration cfg;
    cfg.port_name = path;
    rars_arm::RarsArm arm(cfg);
    rars_arm::JointFeedback feedback;
    assert(!arm.tryReadJointFeedback(feedback));
    assert(arm.connect() && !arm.isEnabled());
    assert(!arm.tryReadJointFeedback(feedback));

    const auto first_send = Clock::now();
    std::thread sender([&] {
        for (unsigned n = 1; n <= 200; ++n) {
            send_packet(master, n);
            std::this_thread::sleep_for(1ms);
        }
    });
    rars_arm::FeedbackFrame previous;
    unsigned seen = 0;
    const auto deadline = Clock::now() + 4s;
    while (previous.sequence < 200 && Clock::now() < deadline) {
        if (arm.tryReadJointFeedback(feedback)) {
            assert(feedback.frame.sequence > previous.sequence);
            assert(feedback.frame.received_at >= first_send);
            assert(feedback.frame.received_at > previous.received_at);
            assert(feedback.frame.received_at <= Clock::now());
            for (size_t i = 0; i < rars_arm::kArmMotorCount; ++i) {
                assert(feedback.joints.valid[i]);
                assert(feedback.joints.mos_temperature[i] == float(feedback.frame.sequence));
            }
            previous = feedback.frame;
            ++seen;
        } else {
            assert(feedback.frame.sequence == previous.sequence);
            assert(feedback.frame.received_at == previous.received_at);
        }
        std::this_thread::sleep_for(2ms);
    }
    sender.join();
    assert(previous.sequence == 200 && seen > 0);
    assert(!arm.tryReadJointFeedback(feedback));
    assert(feedback.frame.sequence == previous.sequence);
    assert(feedback.frame.received_at == previous.received_at);

    send_packet(master, 201);
    wait_for_frame(arm, 201);
    rars_arm::JointState joints;
    assert(arm.tryReadJointState(joints) && joints.mos_temperature[6] == 201.F);
    assert(!arm.tryReadJointState(joints) && joints.mos_temperature[6] == 201.F);

    // A reconnect starts a new counter epoch while the receipt clock advances.
    arm.disconnect();
    // openpty's extra slave descriptor keeps LibSerial's exclusive flag alive.
    assert(ioctl(slave, TIOCNXCL) == 0);
    assert(arm.connect());
    send_packet(master, 1);
    wait_for_frame(arm, 1);
    assert(arm.tryReadJointFeedback(feedback));
    assert(feedback.frame.sequence == 1 && feedback.frame.received_at > previous.received_at);
    assert(feedback.joints.mos_temperature[6] == 1.F);
    // The host and the SDK must agree on the start of each new control stream.
    assert(!arm.controlStreamStartedAt());
    for (unsigned session = 0; session < 2; ++session) {
        assert(arm.enable() && !arm.controlStreamStartedAt());
        send_packet(master, 1);
        wait_for_frame(arm, 1);
        assert(arm.tryReadJointFeedback(feedback));
        const auto before = Clock::now();
        assert(arm.sendPositionTargets({}));
        const auto start = arm.controlStreamStartedAt();
        assert(start && *start >= before && *start <= Clock::now());
        assert(feedback.frame.received_at < *start);
        std::this_thread::sleep_for(cfg.feedback_timeout + 40ms);
        assert(!arm.communicationStatus().watchdog_tripped);
        assert(arm.sendPositionTargets({}) && arm.controlStreamStartedAt() == start);
        send_packet(master, 2);
        wait_for_frame(arm, 2);
        assert(arm.tryReadJointFeedback(feedback) && feedback.frame.received_at >= *start);
        std::this_thread::sleep_for(cfg.feedback_timeout + 40ms);
        assert(arm.communicationStatus().watchdog_tripped && !arm.sendPositionTargets({}));
        assert(arm.disable() && !arm.controlStreamStartedAt());
    }
    arm.disconnect();
    close(master);
    close(slave);
    std::cout << "PASS coherent SDK frame metadata, repeated reads, legacy API and reconnect epoch\n";
}
