# Anakin G1 simulation session

The parent launcher sets `ANAKIN_SIM_AUTH_SOCKET` to an absolute Unix datagram path in a fresh private directory. This enables the G1 session on `lo` with a nonzero SDK domain. The launcher owns cleanup. Standalone simulation without this variable keeps the legacy joystick and `rt/sportmodestate` configuration.

The session publishes world-frame pelvis position in metres and velocity in metres per second using SportModeState on `rt/odommodestate`. The launcher can override the name with `ANAKIN_SIM_ODOMETRY_TOPIC`. The Env converts velocity to body axes. Both IMUs and the simulation-time millisecond tick retain their existing sensor sources.

## Motion service

Send one ASCII request per datagram without a newline. Bind a local return address before sending. The initial `CHECK` response is `ai 0` for zero torque. `RELEASE` replies `ok` and subsequent checks return `empty`. The Env must verify this result before granting its local permission. Ending a local session does not restore the factory service.

The same private socket supports offline acceptance fixtures. `SET 0`, `SET 1` and `SET 500` restore factory ownership with zero torque, damping and walking labels. `DENY 1` makes release return `error`. `SILENT 1` drops check and release requests. Use `DENY 0` and `SILENT 0` to reset. These service states model observable RPC behaviour only. They do not simulate factory motion, firmware or a hardware interlock.

## Remote

SDL2 reads the first compatible controller even when the web page is read-only. A physical button or stick deflection over 0.04 takes priority over web input. After takeover, release all web buttons and center both sticks before sending a new action. A newly attached controller must first return to neutral, except for A/B emergency stops and L1+R1+Down disarm. Stick clicks map to F1 and F3. Triggers above half travel map to L2 and R2, bumpers to L1 and R1. Start and Back represent Start and Select.

Only a web-enabled session provides `ANAKIN_SIM_REMOTE_SOCKET`. Each datagram is Python `struct.pack('<Hffff', keys, lx, ly, rx, ry)`, with right and up positive and axes in [-1, 1]. Refresh within 250 ms. Send `off` to disconnect. The simulator writes a checksummed 40-byte `55 51` frame to LowState before the SDK computes its CRC. With neither source connected the frame is all zero.

Run `ctest --test-dir simulate/build --output-on-failure` after building. The session test uses a virtual SDL controller and local datagrams.
