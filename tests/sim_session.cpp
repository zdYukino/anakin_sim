// Offline test. No DDS participant, hardware or simulator process required.
#include "sim_session.h"

#include <filesystem>
#include <iostream>
#include <limits>

using namespace anakin_sim;
using namespace std::chrono_literals;

static void require(bool pass, const char* what) {
    if (!pass) throw std::runtime_error(what);
}

static void factory() {
    Factory f;
    require(f.request("CHECK") == "ai 0" && f.request("CHECK") == "ai 0", "initial read-only state");
    require(f.request("DENY 1") == "ok" && f.request("RELEASE") == "error" && f.request("CHECK") == "ai 0", "denied");
    require(f.request("DENY 0") == "ok" && f.request("RELEASE") == "ok" && f.request("CHECK") == "empty", "released");
    require(f.request("SET 1") == "ok" && f.request("CHECK") == "ai 1", "damping");
    require(f.request("SILENT 1") == "ok" && f.request("RELEASE").empty() && f.request("CHECK").empty(), "timeout");
    require(f.request("SILENT 0") == "ok" && f.request("CHECK") == "ai 1", "timeout must not release");
    require(f.request("SET 500") == "ok" && f.request("CHECK") == "ai 500", "walking");
    require(f.request("RELEASE!") == "error" && f.request("CHECK") == "ai 500", "malformed RPC");
}

static void web() {
    VirtualRemote remote;
    auto now = VirtualRemote::Clock::now();
    require(remote.sample(now) == Packet{}, "no source");
    std::string input(18, 0);
    const float axes[]{.5f, -.25f, 1.f, -.75f};
    std::memcpy(input.data()+2, axes, 16);
    for (int bit = 0; bit < 16; ++bit) {
        input[0] = char((1 << bit) & 255);
        input[1] = char((1 << bit) >> 8);
        remote.receive(input, now);
        auto p = remote.sample(now + 249ms);
        require(p[0] == 0x55 && p[1] == 0x51 && (p[2] | p[3] << 8) == (1 << bit), "button");
        require(std::memcmp(p.data()+4, axes, 4) == 0 && std::memcmp(p.data()+20, axes+1, 4) == 0 &&
                std::memcmp(p.data()+8, axes+2, 8) == 0, "axis order");
        int checksum = 0;
        for (int i = 2; i < 38; ++i) checksum += p[i];
        require(checksum == (p[38] << 8 | p[39]), "checksum");
    }
    remote.receive(input + "x", now + 100ms);
    auto bad = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(input.data()+2, &bad, 4);
    remote.receive(input, now + 200ms);
    require(remote.sample(now + 250ms) == Packet{}, "invalid packet refreshed heartbeat");
    remote.receive(std::string(18, 0), now);
    require(remote.sample(now) == Remote{}.encode(), "neutral");
    remote.receive("off", now);
    require(remote.sample(now) == Packet{}, "disconnect");
}

static void takeover() {
    VirtualRemote web;
    auto now = VirtualRemote::Clock::now();
    auto send = [&](const Remote& r) {
        std::string input(18, 0);
        std::memcpy(input.data(), &r.keys, 2);
        std::memcpy(input.data() + 2, r.axes.data(), 16);
        web.receive(input, now);
    };
    const Remote neutral{}, align{0x0403}, movement{0, {0.f, .8f}}, stop{0x0100}, disarm{0x4003};
    for (const auto& held : {align, movement}) {
        send(neutral);
        require(web.select(neutral, true, now) == neutral.encode(), "ready");
        send(held);
        require(web.select(neutral, true, now) == held.encode(), "initial web action");
        require(web.select(stop, true, now) == stop.encode(), "physical stop takes priority");
        send(held);
        require(web.select(neutral, true, now) == neutral.encode(), "do not replay web after physical release");
        require(web.select(neutral, false, now) == Packet{}, "unplug with blocked web");
        web.receive("off", now);
        now += 300ms;
        send(held);
        require(web.select(neutral, false, now) == Packet{}, "reconnect is not a neutral edge");
        require(web.select(held, true, now) == neutral.encode(), "ignore held action at attach");
        require(web.select(stop, true, now) == stop.encode(), "emergency stop at attach");
        require(web.select(disarm, true, now) == disarm.encode(), "disarm at attach");
        send(neutral);
        require(web.select(movement, true, now) == neutral.encode(), "web neutral during physical takeover");
        send(held);
        require(web.select(neutral, false, now) == Packet{}, "unplug must not replay held web action");
        send(neutral);
        require(web.select(neutral, false, now) == neutral.encode(), "web neutral rearms");
        send(held);
        require(web.select(neutral, false, now) == held.encode(), "new web edge");
    }
}

static void socket_roundtrip() {
    char directory[] = "/tmp/anakin-session-XXXXXX";
    require(mkdtemp(directory), "create socket directory");
    auto path = std::string(directory) + "/factory";
    Datagram server(path.c_str());
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    require(fd >= 0 && bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(sa_family_t)) == 0, "client autobind");
    std::strcpy(address.sun_path, path.c_str());
    require(connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0, "connect");
    Factory factory;
    auto rpc = [&](const std::string& command) {
        require(send(fd, command.data(), command.size(), 0) == ssize_t(command.size()), "send");
        server.drain([&](auto request) { return factory.request(request); });
        char response[64];
        auto n = recv(fd, response, sizeof(response), 0);
        return n < 0 ? std::string() : std::string(response, n);
    };
    require(rpc("CHECK") == "ai 0", "initial RPC");
    require(rpc("RELEASE") == "ok" && rpc("CHECK") == "empty", "release RPC");
    require(rpc("SET 1") == "ok" && rpc("CHECK") == "ai 1", "loss RPC");
    require(rpc("SILENT 1") == "ok" && rpc("CHECK").empty(), "dropped RPC");
    close(fd);
    std::filesystem::remove_all(directory);
}

static void xbox() {
    require(SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) == 0, "SDL init");
    Remote state;
    int index = SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, SDL_CONTROLLER_AXIS_MAX,
                                          SDL_CONTROLLER_BUTTON_MAX, 0);
    require(index >= 0, SDL_GetError());
    Gamepad gamepad(index);
    auto* device = SDL_JoystickOpen(index);
    require(device, SDL_GetError());
    require(gamepad.read(state), "virtual Xbox missing");
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_LEFTX, 32767);
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_LEFTY, -32768);
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_RIGHTX, -32768);
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_RIGHTY, 32767);
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_TRIGGERLEFT, 32767);
    SDL_JoystickSetVirtualAxis(device, SDL_CONTROLLER_AXIS_TRIGGERRIGHT, 32767);
    SDL_JoystickSetVirtualButton(device, SDL_CONTROLLER_BUTTON_LEFTSTICK, 1);
    SDL_JoystickSetVirtualButton(device, SDL_CONTROLLER_BUTTON_RIGHTSTICK, 1);
    require(gamepad.read(state) && state.keys == 0xf0, "aux keys");
    require(state.axes == std::array<float,4>{1,1,-1,-1}, "Xbox axis sign");
    SDL_JoystickSetVirtualButton(device, SDL_CONTROLLER_BUTTON_X, 1);
    SDL_JoystickSetVirtualButton(device, SDL_CONTROLLER_BUTTON_LEFTSHOULDER, 1);
    SDL_JoystickSetVirtualButton(device, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, 1);
    require(gamepad.read(state) && state.keys == 0x4f3, "Align chord");
    SDL_JoystickClose(device);
    SDL_JoystickDetachVirtual(index);
    require(!gamepad.read(state), "disconnected");
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
}

int main() {
    factory();
    web();
    takeover();
    socket_roundtrip();
    xbox();
    std::cout << "sim_session passed\n";
}
