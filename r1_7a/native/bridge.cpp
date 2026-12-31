// Copyright (c) 2026 Modilify
// SPDX-License-Identifier: AGPL-3.0-only

// Thin C ABI for the SDK's Linux IM6014 library. All units here are motor-side.
// The caller owns calibration, command sequencing, stop and confirmation.
#include "MotorProtocol.h"
#include "SerialPort.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <exception>
#include <stdexcept>

namespace {
using Clock = std::chrono::steady_clock;
constexpr size_t joints = 7;

struct Feedback {
    uint64_t seq;
    double age_s;
    float q, dq, tau_est, voltage;
    uint32_t error_code;
    int32_t mode, timeout, temp_winding, temp_driver, warning_code;
};

struct Command {
    float q, dq, tau, kp, kd;
    int32_t mode;
};

struct Bus {
    std::array<uint8_t, joints> ids;
    std::array<Feedback, joints> states{};
    std::array<Clock::time_point, joints> received{};
    std::mutex mutex;
    std::exception_ptr receive_error;
    MotorProtocol tx, rx;
    // Destroy the serial port and join its thread before destroying callback data.
    SerialPort serial;

    void receive(const std::vector<uint8_t>& packet) noexcept {
        try {
            auto fb = rx.parseFeedbackPacket(packet);
            if (!fb) return;  // Invalid packets cannot refresh a sample.
            auto found = std::find(ids.begin(), ids.end(), fb->motor_id);
            if (found == ids.end()) return;
            const auto i = found - ids.begin();
            std::lock_guard<std::mutex> lock(mutex);
            received[i] = Clock::now();
            states[i] = {states[i].seq + 1, 0, fb->position, fb->speed, fb->torque,
                         fb->voltage, fb->error_code, fb->mode, fb->timeout,
                         fb->temp_winding, fb->temp_driver, fb->warning_code};
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            receive_error = std::current_exception();
        }
    }
};

// No exception crosses the C ABI or the SDK's asynchronous callback boundary.
template<class F>
const char* check(F f) noexcept {
    thread_local char message[512];
    try {
        f();
        return nullptr;
    } catch (const std::exception& e) {
        std::snprintf(message, sizeof(message), "R1-7A: %s", e.what());
        return message;
    } catch (...) {
        return "R1-7A: unknown SDK error";
    }
}
}  // namespace

extern "C" const char* r1_open(const char* port, int baud, const uint8_t* ids,
                                Bus** result) noexcept {
    return check([&] {
        auto bus = std::make_unique<Bus>();
        std::copy_n(ids, joints, bus->ids.begin());
        if (!bus->serial.open(port, baud, 0.05))
            throw std::runtime_error(std::string("cannot open ") + port);
        bus->serial.startAsyncRead([obj = bus.get()](const auto& packet) {
            obj->receive(packet);
        });
        *result = bus.release();
    });
}

extern "C" const char* r1_read(Bus* bus, Feedback* out) noexcept {
    return check([&] {
        std::lock_guard<std::mutex> lock(bus->mutex);
        if (bus->receive_error) std::rethrow_exception(bus->receive_error);
        const auto now = Clock::now();
        for (size_t i = 0; i < joints; ++i) {
            out[i] = bus->states[i];
            out[i].age_s = std::chrono::duration<double>(now - bus->received[i]).count();
        }
    });
}

extern "C" const char* r1_send(Bus* bus, const Command* commands, int op) noexcept {
    return check([&] {
        std::exception_ptr failure;
        for (size_t i = 0; i < joints; ++i) {
            const auto id = bus->ids[i];
            if (failure && commands[i].mode != 0) continue;
            try {
                if (op == 1) {
                    bus->serial.write(bus->tx.buildClearPacket(id));
                } else if (op == 2) {
                    bus->serial.write(bus->tx.buildResetPacket(id));
                } else {
                    const auto& c = commands[i];
                    bus->serial.write(bus->tx.buildControlPacket(
                        id, c.mode, c.mode == 1, c.tau, c.dq, c.q, c.kp, c.kd));
                }
            } catch (...) {
                // Attempt remaining stops even if one write fails; report the error.
                if (op != 0 || commands[i].mode != 0) throw;
                failure = std::current_exception();
            }
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        if (failure) std::rethrow_exception(failure);
    });
}

extern "C" const char* r1_close(Bus* bus) noexcept {
    return check([&] {
        std::unique_ptr<Bus> owner(bus);
        owner->serial.stopAsyncRead();
        owner->serial.close();
    });
}
