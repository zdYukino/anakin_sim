#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

// Optional evidence from the simulator's actual subscriber cache after its
// values have been mapped to ctrl. It does not prove actuator acceptance.
class SimCommandTrace
{
public:
    explicit SimCommandTrace(const char* path = std::getenv("ANAKIN_SIM_COMMAND_TRACE"))
    {
        if (!path || !*path) return;
        stream_.open(path, std::ios::out | std::ios::trunc);
        if (!stream_) throw std::runtime_error(std::string("Cannot open ANAKIN_SIM_COMMAND_TRACE: ") + path);
        stream_.imbue(std::locale::classic());
        enabled_ = true;
        std::clog << "Simulator command receipt trace: " << path << '\n';
    }

    bool enabled() const { return enabled_; }

    template<class Command, class Scalar>
    void record(const Command& command, double sim_time, int count,
                const Scalar* sensors, const Scalar* controls)
    {
        if (!enabled_) return;
        const auto crc = static_cast<uint32_t>(command.crc());
        // Default-constructed cache is not evidence of reception. Identical
        // cached packets are applied repeatedly but only CRC changes are logged.
        if (crc == 0 || crc == last_crc_) return;
        if (count <= 0 || static_cast<size_t>(count) > command.motor_cmd().size() || !sensors || !controls) {
            fail(crc, "invalid_motor_or_sensor_layout");
            return;
        }
        if (!std::isfinite(sim_time)) {
            fail(crc, "non_finite_sim_time");
            return;
        }
        for (int i = 0; i < count; ++i) {
            const auto& motor = command.motor_cmd()[i];
            for (const double value : {double(motor.q()), double(motor.dq()), double(motor.tau()),
                    double(motor.kp()), double(motor.kd()), double(sensors[i]),
                    double(sensors[i + count]), double(controls[i])}) {
                if (!std::isfinite(value)) {
                    fail(crc, "non_finite_command_or_feedback");
                    return;
                }
            }
        }
        std::ostringstream line;
        line.imbue(std::locale::classic());
        line << std::setprecision(std::numeric_limits<double>::max_digits10)
             << "{\"event\":\"sim_lowcmd_applied\",\"source\":\"rt/lowcmd\","
             << "\"receipt\":\"subscriber_cache_to_mj_ctrl\",\"steady_ns\":" << steady_ns()
             << ",\"sim_time\":" << sim_time << ",\"crc\":" << crc
             << ",\"record_seq\":" << records_ + 1 << ",\"num_motors\":" << count;
        const auto array = [&](const char* name, const auto& value) {
            line << ",\"" << name << "\":[";
            for (int i = 0; i < count; ++i) {
                if (i) line << ',';
                line << value(i);
            }
            line << ']';
        };
        array("motor_mode", [&](int i) { return unsigned(command.motor_cmd()[i].mode()); });
        array("q", [&](int i) { return double(command.motor_cmd()[i].q()); });
        array("dq", [&](int i) { return double(command.motor_cmd()[i].dq()); });
        array("tau", [&](int i) { return double(command.motor_cmd()[i].tau()); });
        array("kp", [&](int i) { return double(command.motor_cmd()[i].kp()); });
        array("kd", [&](int i) { return double(command.motor_cmd()[i].kd()); });
        array("measured_q", [&](int i) { return double(sensors[i]); });
        array("measured_dq", [&](int i) { return double(sensors[i + count]); });
        array("applied_ctrl", [&](int i) { return double(controls[i]); });
        line << "}\n";
        stream_ << line.str();
        stream_.flush();  // Keep the short capture usable after signal shutdown.
        if (!stream_) {
            fail(crc, "trace_write_failed");
            return;
        }
        last_crc_ = crc;
        ++records_;
    }

private:
    static int64_t steady_ns()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void fail(uint32_t crc, const char* reason)
    {
        std::cerr << "ANAKIN_SIM_COMMAND_TRACE failed: " << reason << "; trace disabled\n";
        if (stream_) {
            stream_ << "{\"event\":\"sim_command_trace_error\",\"steady_ns\":" << steady_ns()
                    << ",\"crc\":" << crc << ",\"reason\":\"" << reason << "\"}\n";
            stream_.flush();
        }
        enabled_ = false;
        stream_.close();
    }
    std::ofstream stream_;
    uint32_t last_crc_ = 0;
    uint64_t records_ = 0;
    bool enabled_ = false;
};
