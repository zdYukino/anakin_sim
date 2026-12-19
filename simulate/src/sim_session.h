#pragma once

#include <SDL.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

namespace anakin_sim {

// The launcher creates a private directory per invocation. Never unlink another
// instance's socket, and never fall back to another transport on bind failure.
class Datagram {
public:
    explicit Datagram(const char* path) {
        if (!path) return;
        sockaddr_un local{};
        local.sun_family = AF_UNIX;
        if (path[0] != '/' || std::strlen(path) >= sizeof(local.sun_path))
            throw std::invalid_argument("Invalid simulator socket path");
        std::strcpy(local.sun_path, path);
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ == -1) throw std::system_error(errno, std::generic_category(), "socket");
        if (bind(fd_, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0) {
            int error = errno;
            close(fd_);
            throw std::system_error(error, std::generic_category(), path);
        }
    }
    Datagram(const Datagram&) = delete;
    Datagram& operator=(const Datagram&) = delete;
    ~Datagram() { if (fd_ >= 0) close(fd_); }

    template <typename Handler>
    void drain(Handler handle) {
        if (fd_ < 0) return;
        for (int i = 0; i < 16; ++i) {
            char data[64];
            sockaddr_un peer{};
            socklen_t length = sizeof(peer);
            auto n = recvfrom(fd_, data, sizeof(data), MSG_TRUNC,
                              reinterpret_cast<sockaddr*>(&peer), &length);
            if (n < 0) break;
            if (size_t(n) > sizeof(data)) continue;
            auto reply = handle(std::string_view(data, n));
            if (!reply.empty() && length > sizeof(sa_family_t) && length <= sizeof(peer))
                sendto(fd_, reply.data(), reply.size(), 0, reinterpret_cast<sockaddr*>(&peer), length);
        }
    }

private:
    int fd_ = -1;
};

class Factory {
public:
    std::string request(std::string_view command) {
        if (command == "CHECK") return silent_ ? "" : mode_;
        if (command == "RELEASE") {
            if (silent_) return "";
            if (deny_) return "error";
            mode_ = "empty";
        }
        // Local acceptance fixtures. No network RPC is used by this server.
        else if (command == "SET 0" || command == "SET 1" || command == "SET 500")
            mode_ = "ai " + std::string(command.substr(4));
        else if (command == "DENY 1" || command == "DENY 0") deny_ = command.back() == '1';
        else if (command == "SILENT 1" || command == "SILENT 0") silent_ = command.back() == '1';
        else return "error";
        return "ok";
    }

private:
    std::string mode_ = "ai 0";
    bool deny_ = false;
    bool silent_ = false;
};

using Packet = std::array<uint8_t, 40>;

struct Remote {
    uint16_t keys = 0;
    std::array<float, 4> axes{}; // lx, ly, rx, ry. Right and up positive.

    bool active(float threshold) const {
        if (keys != 0) return true;
        for (auto axis : axes) if (std::abs(axis) > threshold) return true;
        return false;
    }

    Packet encode() const {
        static_assert(sizeof(float) == 4 && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
        Packet bytes{0x55, 0x51, uint8_t(keys), uint8_t(keys >> 8)};
        constexpr size_t offsets[] = {4, 20, 8, 12};
        for (size_t i = 0; i < axes.size(); ++i)
            std::memcpy(bytes.data() + offsets[i], &axes[i], sizeof(float));
        const auto sum = std::accumulate(bytes.begin() + 2, bytes.begin() + 38, 0);
        bytes[38] = uint8_t(sum >> 8);
        bytes[39] = uint8_t(sum);
        return bytes;
    }
};

class VirtualRemote {
public:
    using Clock = std::chrono::steady_clock;
    void receive(std::string_view message, Clock::time_point now) {
        if (message == "off" || message.empty()) {
            expires_ = {};
            return;
        }
        Remote remote;
        if (message.size() != 18) return;
        std::memcpy(&remote.keys, message.data(), 2);
        std::memcpy(remote.axes.data(), message.data()+2, 16);
        for (float axis : remote.axes)
            if (!std::isfinite(axis) || std::abs(axis) > 1.0f) return;
        // Do not treat a timeout, disconnect or a repeated held value as a
        // release. A fresh all-up / centered datagram must rearm the web.
        if (blocked_) {
            if (remote.active(0.f)) return;
            blocked_ = false;
        }
        packet_ = remote.encode();
        expires_ = now + std::chrono::milliseconds(250);
    }
    Packet sample(Clock::time_point now) const {
        return now < expires_ ? packet_ : Packet{};
    }


    Packet select(const Remote& physical, bool connected, Clock::time_point now) {
        if (!connected) {
            physical_ready_ = false;
            return sample(now);
        }
        if (physical.active(0.04f)) {
            blocked_ = true;
            expires_ = {};
            packet_ = {};
            if (physical_ready_) return physical.encode();

            // A held command on attachment is not a new edge. Retain the
            // default A/B emergency stops and L1+R1+Down disarm chord only.
            Remote stop;
            stop.keys = physical.keys & 0x0300;
            if ((physical.keys & 0x4003) == 0x4003) stop.keys |= 0x4003;
            return stop.encode();
        }
        physical_ready_ = true;
        return now < expires_ ? packet_ : physical.encode();
    }

private:
    bool physical_ready_ = false;
    bool blocked_ = false;
    Packet packet_{};
    Clock::time_point expires_{};
};

class Gamepad {
public:
    explicit Gamepad(int first = 0) : first_(first) {
        SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
        ready_ = SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) == 0;
        if (!ready_) SDL_Log("Gamepad unavailable: %s", SDL_GetError());
    }
    ~Gamepad() {
        if (pad_) SDL_GameControllerClose(pad_);
        if (ready_) SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
    }

    bool read(Remote& sample) {
        if (!ready_) return false;
        SDL_PumpEvents();
        SDL_GameControllerUpdate();
        SDL_FlushEvents(SDL_JOYAXISMOTION, SDL_CONTROLLERDEVICEREMAPPED);
        if (pad_ && !SDL_GameControllerGetAttached(pad_)) {
            SDL_GameControllerClose(pad_);
            pad_ = nullptr;
            return false; // mark replacement as a new attachment
        }
        if (!pad_) {
            for (int i = first_; i < SDL_NumJoysticks() && !pad_; ++i)
                if (SDL_IsGameController(i)) pad_ = SDL_GameControllerOpen(i);
        }
        if (!pad_) return false;
        constexpr SDL_GameControllerButton buttons[] = {
            SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, SDL_CONTROLLER_BUTTON_LEFTSHOULDER,
            SDL_CONTROLLER_BUTTON_START, SDL_CONTROLLER_BUTTON_BACK,
            SDL_CONTROLLER_BUTTON_INVALID, SDL_CONTROLLER_BUTTON_INVALID, // triggers
            SDL_CONTROLLER_BUTTON_LEFTSTICK, SDL_CONTROLLER_BUTTON_RIGHTSTICK, // F1, F3
            SDL_CONTROLLER_BUTTON_A, SDL_CONTROLLER_BUTTON_B,
            SDL_CONTROLLER_BUTTON_X, SDL_CONTROLLER_BUTTON_Y,
            SDL_CONTROLLER_BUTTON_DPAD_UP, SDL_CONTROLLER_BUTTON_DPAD_RIGHT,
            SDL_CONTROLLER_BUTTON_DPAD_DOWN, SDL_CONTROLLER_BUTTON_DPAD_LEFT
        };
        sample = {};
        for (size_t i = 0; i < 16; ++i)
            if (buttons[i] != SDL_CONTROLLER_BUTTON_INVALID && SDL_GameControllerGetButton(pad_, buttons[i]))
                sample.keys |= 1u << i;
        auto axis = [this](SDL_GameControllerAxis id) {
            auto value = SDL_GameControllerGetAxis(pad_, id);
            return value / (value < 0 ? 32768.f : 32767.f);
        };
        if (axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 0.5f) sample.keys |= 0x10;
        if (axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 0.5f) sample.keys |= 0x20;
        sample.axes = {axis(SDL_CONTROLLER_AXIS_LEFTX), -axis(SDL_CONTROLLER_AXIS_LEFTY),
                       axis(SDL_CONTROLLER_AXIS_RIGHTX), -axis(SDL_CONTROLLER_AXIS_RIGHTY)};
        return true;
    }

private:
    int first_;
    bool ready_;
    SDL_GameController* pad_ = nullptr;
};

// SDL and the sockets stay on the bridge management thread, away from the
// 1 kHz motor loop. A physically active gamepad takes precedence over the web.
class Session {
public:
    Session(const char* auth, const char* web) : authority_(auth), web_(web) {}

    void poll() {
        authority_.drain([this](auto command) { return factory_.request(command); });
        Remote physical;
        bool connected = gamepad_.read(physical);
        auto now = VirtualRemote::Clock::now();
        web_.drain([&](auto message) {
            virtual_.receive(message, now);
            return std::string_view{};
        });
        auto next = virtual_.select(physical, connected, now);
        std::lock_guard<std::mutex> lock(mutex_);
        packet_ = next;
        updated_ = now;
    }

    Packet packet() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (VirtualRemote::Clock::now() - updated_ >= std::chrono::milliseconds(250)) return {};
        return packet_;
    }

private:
    Datagram authority_, web_;
    Factory factory_;
    Gamepad gamepad_;
    VirtualRemote virtual_;
    std::mutex mutex_;
    Packet packet_{};
    VirtualRemote::Clock::time_point updated_{};
};

} // namespace anakin_sim
