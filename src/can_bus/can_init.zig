const std = @import("std");
const Io = std.Io;
const Timestamp = Io.Clock.Timestamp;

const zig_vesc_can = @import("zig-vesc-can");
const can = zig_vesc_can.can;
const BcmCanSocket = can.BcmCanSocket;
const commands = zig_vesc_can.commands;
const CommandReceiver = commands.CommandReceiver;
const FirmwareVersionInfo = commands.FirmwareVersionInfo;
const IncomingCommand = commands.IncomingCommand;
const McconfData = commands.McconfData;
const Request = commands.Request;
const Response = commands.Response;
const packets = zig_vesc_can.packets;
const Packet = packets.Packet;
const vesc_config = zig_vesc_can.vesc_config;

const can_bus = @import("can_bus.zig");
const controller_id = can_bus.controller_id;
const vesc_firmware_version = can_bus.vesc_firmware_version;
const Motor = can_bus.Motor;
const PerMotor = can_bus.PerMotor;

const logger = std.log.scoped(.can_init);

// Motor initialization process:
// 1. Ping all motors to initially check if devices are present
// 2. Get firmware version info from each device that responds and make sure
//    it's up to date (if not, the config struct might not match)
// 3. If up to date, get the current config from the motor
// 4. Check if the current config matches the expected config; if matches,
//    motor is good, otherwise log warning

const request_retry_count: usize = 3;
const response_timeout_ms: i64 = 250;

pub const InitError = Io.Cancelable || Io.ConcurrentError || error{ CanSetupFailed, CanSendFailed, CanReceiveFailed };

const State = union(enum) {
    ping: Ping,
    wait_to_send_request: WaitToSendRequest,
    wait_for_response: WaitForResponse,
    finished: void,
};
const MotorStates = PerMotor(State);

const Ping = struct {
    retries_left: usize,
    deadline: Timestamp,
};

fn beginPing(io: Io, socket: BcmCanSocket, motor: Motor, max_retries: usize) InitError!State {
    try sendPacketToMotor(io, socket, motor, .{
        .ping = .{
            .sender_id = controller_id,
        },
    });

    return .{ .ping = .{
        .retries_left = max_retries,
        .deadline = timeoutDeadlineStartingNow(io),
    } };
}

fn handlePong(io: Io, socket: BcmCanSocket, states: *MotorStates, pong: packets.Pong) InitError!void {
    const motor = Motor.byId(pong.sender_id) orelse return;
    const state = states.forMotor(motor);

    if (state.* == .ping) {
        logger.info("received ping response from {t}", .{motor});
        state.* = try beginQuery(io, socket, motor, states, .firmware_version, request_retry_count);
    }
}

fn handlePongTimeout(io: Io, socket: BcmCanSocket, motor: Motor, state: *State) InitError!void {
    std.debug.assert(state.* == .ping);
    const ping = state.ping;

    if (ping.retries_left > 0) {
        logger.err("ping timed out for {t}, retrying", .{motor});
        state.* = try beginPing(io, socket, motor, ping.retries_left - 1);
    } else {
        // Give up
        logger.err("no pong responses received from {t}", .{motor});
        state.* = .finished;
    }
}

const Query = enum {
    firmware_version,
    mcconf,
};

const WaitToSendRequest = struct {
    retries_left: usize,
    query: Query,
};

const WaitForResponse = struct {
    retries_left: usize,
    query: Query,
    deadline: Timestamp,
};

fn anyWaitingForResponseExcept(states: *MotorStates, ignored: Motor) bool {
    for (can_bus.motors) |motor| {
        if (motor == ignored) {
            continue;
        }

        const state = states.forMotor(motor);
        if (state.* == .wait_for_response) {
            return true;
        }
    }
    return false;
}

// Only use when no other query is in progress
fn beginQueryRequest(io: Io, socket: BcmCanSocket, motor: Motor, query: Query, max_retries: usize) InitError!State {
    try sendRequestToMotor(io, socket, motor, switch (query) {
        .firmware_version => .get_fw_version,
        .mcconf => .get_mcconf,
    });

    return .{ .wait_for_response = .{
        .retries_left = max_retries,
        .query = query,
        .deadline = timeoutDeadlineStartingNow(io),
    } };
}

fn beginQuery(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, query: Query, max_retries: usize) InitError!State {
    // One command at a time on the bus, since FillRxBuffer packets don't have a sender ID
    if (anyWaitingForResponseExcept(states, motor)) {
        // Need to wait for current command to finish
        return .{ .wait_to_send_request = .{
            .retries_left = max_retries,
            .query = query,
        } };
    } else {
        // Bus is free, can start request now
        return beginQueryRequest(io, socket, motor, query, max_retries);
    }
}

fn handleFirmwareVersion(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, fw_info: FirmwareVersionInfo) InitError!void {
    const state = states.forMotor(motor);

    if (fw_info.firmware_version_major != vesc_firmware_version.major or fw_info.firmware_version_minor != vesc_firmware_version.minor) {
        logger.warn("VESC firmware version {d}.{d} for {t} does not match expected {d}.{d}, can't validate config", .{
            fw_info.firmware_version_major,
            fw_info.firmware_version_minor,
            motor,
            vesc_firmware_version.major,
            vesc_firmware_version.minor,
        });
        state.* = .finished;
        return;
    }

    // Motor has correct firmware, so it should be safe to check config
    state.* = try beginQuery(io, socket, motor, states, .mcconf, request_retry_count);
}

fn handleConfig(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, conf_data: McconfData) InitError!void {
    const state = states.forMotor(motor);
    std.debug.assert(state.* == .wait_for_response);

    if (conf_data.signature != vesc_config.mcconf_signature) {
        logger.err("invalid config data signature from {t}", .{motor});
        try handleResponseFailure(io, socket, motor, state, states);
        return;
    }

    const expected_config = can_bus.getMotorConfig(motor);
    if (std.meta.eql(conf_data.config, expected_config)) {
        logger.info("config is up to date for {t}", .{motor});
    } else {
        logger.warn("config on {t} does not match expected config", .{motor});
    }
    state.* = .finished;
}

// Only use when no query is in progress
fn startAnyWaitingMotor(io: Io, socket: BcmCanSocket, states: *MotorStates) InitError!void {
    for (can_bus.motors) |motor| {
        const state = states.forMotor(motor);
        switch (state.*) {
            .wait_to_send_request => |wait| {
                state.* = try beginQueryRequest(io, socket, motor, wait.query, wait.retries_left);
                return; // Limit to 1 motor
            },
            else => {},
        }
    }
}

fn handleResponse(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, response: Response) InitError!void {
    const state = states.forMotor(motor);
    switch (state.*) {
        .wait_for_response => |wait| switch (wait.query) {
            .firmware_version => if (response == .fw_version) {
                try handleFirmwareVersion(io, socket, motor, states, response.fw_version);
            },
            .mcconf => if (response == .mcconf) {
                try handleConfig(io, socket, motor, states, response.mcconf);
            },
        },
        else => {},
    }
}

fn handleResponseFailure(io: Io, socket: BcmCanSocket, motor: Motor, state: *State, states: *MotorStates) InitError!void {
    std.debug.assert(state.* == .wait_for_response);
    const wait = state.wait_for_response;

    if (wait.retries_left > 0) {
        logger.err("retrying {t} query for {t}", .{ wait.query, motor });
        state.* = try beginQueryRequest(io, socket, motor, wait.query, wait.retries_left - 1);
    } else {
        logger.err("no response to query {t} received from {t}", .{ wait.query, motor });
        state.* = .finished;

        // Bus is now open for another query
        try startAnyWaitingMotor(io, socket, states);
    }
}

fn timeoutDeadlineStartingNow(io: Io) Timestamp {
    const now = Timestamp.now(io, .awake);
    return now.addDuration(.{
        .raw = .fromMilliseconds(response_timeout_ms),
        .clock = .awake,
    });
}

fn sendPacketToMotor(io: Io, socket: BcmCanSocket, motor: Motor, packet: Packet) InitError!void {
    // TODO: Maybe use error diag and log it here?
    can.sendOnce(io, socket, motor.id(), packet, null) catch return error.CanSendFailed;
}

fn sendRequestToMotor(io: Io, socket: BcmCanSocket, motor: Motor, request: Request) InitError!void {
    commands.sendRequest(io, socket, .{
        .sender_id = controller_id,
        .receiver_id = motor.id(),
        .body = request,
    }, null) catch return error.CanSendFailed;
}

fn allFinished(states: []const State) bool {
    for (states) |state| {
        switch (state) {
            .finished => {},
            else => return false,
        }
    }
    return true;
}

fn handlePacket(io: Io, socket: BcmCanSocket, states: *MotorStates, packet: Packet) InitError!void {
    switch (packet) {
        .pong => |pong| try handlePong(io, socket, states, pong),
        else => {},
    }
}

fn handleCommand(io: Io, socket: BcmCanSocket, states: *MotorStates, command: IncomingCommand) InitError!void {
    switch (command) {
        .response => |response| if (Motor.byId(response.sender_id)) |motor| {
            try handleResponse(io, socket, motor, states, response.body);
        },
        else => {},
    }
}

fn handleCommandFailure(io: Io, socket: BcmCanSocket, states: *MotorStates) InitError!void {
    for (can_bus.motors) |motor| {
        const state = states.forMotor(motor);
        switch (state.*) {
            .ping => {},
            .wait_to_send_request => {},
            .wait_for_response => {
                try handleResponseFailure(io, socket, motor, state, states);
            },
            .finished => {},
        }
    }
}

fn handleTimeout(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates) InitError!void {
    const state = states.forMotor(motor);
    switch (state.*) {
        .ping => {
            try handlePongTimeout(io, socket, motor, state);
        },
        .wait_to_send_request => unreachable,
        .wait_for_response => {
            logger.err("query response timed out for {t}", .{motor});
            try handleResponseFailure(io, socket, motor, state, states);
        },
        .finished => unreachable,
    }
}

fn getTimeoutDeadline(state: State) ?Timestamp {
    return switch (state) {
        .ping => |ping| ping.deadline,
        .wait_to_send_request => null,
        .wait_for_response => |wait| wait.deadline,
        .finished => null,
    };
}

fn receiveCanEvent(io: Io, socket: BcmCanSocket, read_buffer: *can.ReadBuffer) can.ReadError!can.VescEvent {
    return can_bus.readNextEventOrLogFailure(io, socket, read_buffer, logger);
}

fn waitUntilDeadline(io: Io, deadline: Timestamp) void {
    deadline.wait(io) catch {};
}

fn getNextTimeoutDeadline(states: *MotorStates) ?struct { Motor, Timestamp } {
    var earliest: ?struct { Motor, Timestamp } = null;
    for (can_bus.motors) |motor| {
        const state = states.forMotor(motor);
        if (getTimeoutDeadline(state.*)) |deadline| {
            if (earliest) |e| {
                if (Timestamp.compare(deadline, .lt, e[1])) {
                    earliest = .{ motor, deadline };
                }
            } else {
                earliest = .{ motor, deadline };
            }
        }
    }
    return earliest;
}

pub fn initMotors(io: Io, socket: BcmCanSocket) InitError!void {
    const pong_rx_handle = can.setupReceive(io, socket, .{
        .vesc_id = controller_id,
        .packet_type = .pong,
        .ignore_duplicates = false,
        .timeout = null,
        .rate_limit = null,
    }, null) catch return error.CanSetupFailed;
    defer can.deleteRxTask(io, socket, pong_rx_handle, null) catch {};

    var command_receiver = CommandReceiver.init(io, socket, controller_id) catch return error.CanSetupFailed;
    defer command_receiver.deinit(io);

    var motor_states: MotorStates = undefined;
    for (can_bus.motors) |motor| {
        motor_states.forMotor(motor).* = try beginPing(io, socket, motor, request_retry_count);
    }

    while (!allFinished(&motor_states.values)) {
        const Outcome = union(enum) {
            can_event: can.ReadError!can.VescEvent,
            timeout: void,
        };

        // At least one motor should always be awaiting a response
        const timeout_motor, const timeout_deadline = getNextTimeoutDeadline(&motor_states) orelse unreachable;

        var read_buffer: can.ReadBuffer = undefined;
        var slots: [2]Outcome = undefined;
        var select: Io.Select(Outcome) = .init(io, &slots);
        defer select.cancelDiscard();

        try select.concurrent(.can_event, receiveCanEvent, .{ io, socket, &read_buffer });
        try select.concurrent(.timeout, waitUntilDeadline, .{ io, timeout_deadline });
        switch (try select.await()) {
            .can_event => |event_or_err| if (event_or_err) |event| {
                switch (event.data) {
                    .packet_received => |packet| {
                        try handlePacket(io, socket, &motor_states, packet);

                        if (command_receiver.processPacket(packet)) |maybe_command| {
                            if (maybe_command) |command| {
                                try handleCommand(io, socket, &motor_states, command);
                            }
                        } else |err| {
                            logger.err("command receive failed: {t}", .{err});
                            try handleCommandFailure(io, socket, &motor_states);
                        }
                    },
                    .packet_timeout => {}, // Timeout is not set on any receivers
                }
            } else |_| {
                return error.CanReceiveFailed;
            },
            .timeout => {
                try handleTimeout(io, socket, timeout_motor, &motor_states);
            },
        }
    }
}
