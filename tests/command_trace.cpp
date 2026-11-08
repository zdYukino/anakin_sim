// Standard-library diagnostic fixture; no DDS, simulator or hardware is started.
#include "command_trace.h"
#include <array>
#include <fstream>
#include <limits>

struct Motor {
    uint8_t mode() const { return 1; }
    float q() const { return position; }
    float dq() const { return -.25f; }
    float tau() const { return .5f; }
    float kp() const { return 40.f; }
    float kd() const { return 2.f; }
    float position = .125f;
};
struct Command {
    uint32_t crc() const { return checksum; }
    const std::array<Motor, 35>& motor_cmd() const { return motors; }
    std::array<Motor, 35> motors{};
    uint32_t checksum = 0;
};
struct UnreadableCommand : Command {
    uint32_t crc() const { throw std::runtime_error("Disabled trace inspected command data"); }
};
void check(bool condition, const char* reason) {
    if (!condition) throw std::runtime_error(reason);
}
int main(int argc, char** argv) {
    try {
        check(argc == 3, "Usage: command_trace_test OUTPUT_JSONL INVALID_DIRECTORY_PATH");
        std::array<double, 58> sensors{};
        std::array<double, 29> controls{};
        for (int i = 0; i < 29; ++i) {
            sensors[i] = .25 + i;
            sensors[i + 29] = -.5 - i;
            controls[i] = 100.5 + i;
        }
        SimCommandTrace disabled(nullptr);
        check(!disabled.enabled(), "Absent env path should leave trace disabled");
        disabled.record(UnreadableCommand{}, 0., 29, sensors.data(), controls.data());
        bool path_rejected = false;
        try { SimCommandTrace bad(argv[2]); }
        catch (const std::runtime_error& error) {
            path_rejected = std::string(error.what()).find("ANAKIN_SIM_COMMAND_TRACE") != std::string::npos;
        }
        check(path_rejected, "An invalid requested path must give an explicit startup failure");
        SimCommandTrace trace(argv[1]);
        Command command;
        trace.record(command, 1., 29, sensors.data(), controls.data());
        command.checksum = 1234;
        trace.record(command, 1.5, 29, sensors.data(), controls.data());
        // Read while the writer is still alive: shutdown/destructors cannot be
        // the reason a successfully written record became visible.
        std::string flushed;
        std::ifstream first(argv[1]);
        check(bool(std::getline(first, flushed)) && !flushed.empty() && flushed.back() == '}',
              "A complete record must be flushed before signal shutdown");
        trace.record(command, 1.6, 29, sensors.data(), controls.data());
        command.checksum = 2345;
        command.motors[0].position = -.375f;
        trace.record(command, 1.75, 29, sensors.data(), controls.data());
        command.checksum = 0;
        trace.record(command, 1.8, 29, sensors.data(), controls.data());
        command.checksum = 2345;
        trace.record(command, 1.9, 29, sensors.data(), controls.data());
        command.checksum = 3456;
        sensors[2] = std::numeric_limits<double>::quiet_NaN();
        trace.record(command, 2., 29, sensors.data(), controls.data());
        check(!trace.enabled(), "Nonfinite input must fail the trace rather than write invalid JSON");
        trace.record(UnreadableCommand{}, 2.1, 29, sensors.data(), controls.data());
        std::cout << "PASS disabled/no-cache/CRC-change/finite-JSON/flush/failure trace contracts\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
