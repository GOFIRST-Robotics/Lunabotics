const std = @import("std");
const Io = std.Io;
const Duration = Io.Clock.Duration;
const Timestamp = Io.Clock.Timestamp;

const zig_vesc_can = @import("zig-vesc-can");
const can = zig_vesc_can.can;
const BcmCanSocket = can.BcmCanSocket;
const commands = zig_vesc_can.commands;
const CommandReceiver = commands.CommandReceiver;
const IncomingCommand = commands.IncomingCommand;
const packets = zig_vesc_can.packets;
const Packet = packets.Packet;

const can_bus = @import("can_bus.zig");
const controller_id = can_bus.controller_id;
const Motor = can_bus.Motor;
const PerMotor = can_bus.PerMotor;

const logger = std.log.scoped(.can_init);

const retry_count: usize = 3;
const response_timeout_ms: i64 = 250;

const MotorInitState = union(enum) {
    pinging: struct {
        retries_left: usize,
        deadline: Timestamp,
    },
    getting_firmware_info: struct {
        retries_left: usize,
        step: union(enum) {
            waiting_to_request: void,
            awaiting_response: struct { deadline: Timestamp },
        },
    },
    finished: void,
};

const MotorStates = PerMotor(MotorInitState);

fn allFinished(states: MotorStates) bool {
    for (states.values) |state| {
        switch (state) {
            .finished => {},
            else => return false,
        }
    }
    return true;
}

fn getTimeoutStartingNow(io: Io) Timestamp {
    const now = Timestamp.now(io, .awake);
    return now.addDuration(.{
        .raw = .fromMilliseconds(response_timeout_ms),
        .clock = .awake,
    });
}

fn getTimeoutDeadline(state: MotorInitState) ?Timestamp {
    return switch (state) {
        .pinging => |pinging| pinging.deadline,
        .getting_firmware_info => |get| switch (get.step) {
            .waiting_to_request => null,
            .awaiting_response => |await| await.deadline,
        },
        .finished => null,
    };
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

fn startPing(io: Io, socket: BcmCanSocket, motor: Motor, retries_left: usize) InitError!MotorInitState {
    can.sendOnce(io, socket, motor.id(), .{
        .ping = .{
            .sender_id = controller_id,
        },
    }, null) catch return error.CanSendFailed;

    return .{ .pinging = .{
        .retries_left = retries_left,
        .deadline = getTimeoutStartingNow(io),
    } };
}

fn anyAwaitingCommand(states: *MotorStates) bool {
    for (states.values) |state| {
        switch (state) {
            .getting_firmware_info => |get| {
                if (get.step == .awaiting_response) {
                    return true;
                }
            },
            else => {},
        }
    }
    return false;
}

fn findWaitingMotor(states: *MotorStates) ?struct { Motor, *MotorInitState } {
    for (can_bus.motors) |motor| {
        const state = states.forMotor(motor);
        if (state.* == .getting_firmware_info) {
            if (state.getting_firmware_info.step == .waiting_to_request) {
                return .{ motor, state };
            }
        }
    }
    return null;
}

fn startAwaitingFirmwareInfo(io: Io, socket: BcmCanSocket, motor: Motor, retries_left: usize) InitError!MotorInitState {
    commands.sendRequest(io, socket, .{
        .sender_id = controller_id,
        .receiver_id = motor.id(),
        .body = .get_fw_version,
    }, null) catch return error.CanSendFailed;

    return .{ .getting_firmware_info = .{
        .retries_left = retries_left,
        .step = .{
            .awaiting_response = .{ .deadline = getTimeoutStartingNow(io) },
        },
    } };
}

fn handlePacket(io: Io, socket: BcmCanSocket, states: *MotorStates, packet: Packet) InitError!void {
    if (packet == .pong) {
        const motor = Motor.byId(packet.pong.sender_id) orelse return;
        const state = states.forMotor(motor);

        if (state.* == .pinging) {
            logger.info("received ping response from {t}", .{motor});

            // One command at a time
            if (anyAwaitingCommand(states)) {
                state.* = .{
                    .getting_firmware_info = .{
                        .retries_left = retry_count,
                        .step = .waiting_to_request,
                    },
                };
            } else {
                state.* = try startAwaitingFirmwareInfo(io, socket, motor, retry_count);
            }
        }
    }
}

fn handleCommand(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, command: IncomingCommand) InitError!void {
    const state = states.forMotor(motor);
    switch (state.*) {
        .getting_firmware_info => |get| {
            if (get.step != .awaiting_response) return;
            const response = if (command == .response) command.response else return;
            const fw_info = if (response.body == .fw_version) response.body.fw_version else return;

            logger.info("received firmware info from {t}: {any}", .{ motor, fw_info });
            state.* = .finished;

            // This motor is done awaiting command, let another motor start
            if (findWaitingMotor(states)) |waiting| {
                const waiting_motor, const waiting_state = waiting;
                waiting_state.* = try startAwaitingFirmwareInfo(io, socket, waiting_motor, retry_count);
            }
        },
        else => {},
    }
}

fn handleGetFirmwareInfoFailure(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates, retries_left: usize) InitError!void {
    const state = states.forMotor(motor);
    if (retries_left > 0) {
        logger.err("retrying firmware info for {t}", .{motor});
        state.* = try startAwaitingFirmwareInfo(io, socket, motor, retries_left - 1);
    } else {
        logger.err("no firmware info received from {t}", .{motor});
        state.* = .finished;

        if (findWaitingMotor(states)) |waiting| {
            const waiting_motor, const waiting_state = waiting;
            waiting_state.* = try startAwaitingFirmwareInfo(io, socket, waiting_motor, retry_count);
        }
    }
}

fn handleCommandFailure(io: Io, socket: BcmCanSocket, states: *MotorStates) InitError!void {
    for (can_bus.motors) |motor| {
        const state = states.forMotor(motor);
        switch (state.*) {
            .getting_firmware_info => |get| {
                if (get.step != .awaiting_response) return;
                try handleGetFirmwareInfoFailure(io, socket, motor, states, get.retries_left);
            },
            else => {},
        }
    }
}

fn handleTimeout(io: Io, socket: BcmCanSocket, motor: Motor, states: *MotorStates) InitError!void {
    const state = states.forMotor(motor);
    switch (state.*) {
        .pinging => |pinging| {
            if (pinging.retries_left > 0) {
                // Try again
                logger.err("ping timed out for {t}, retrying", .{motor});
                state.* = try startPing(io, socket, motor, pinging.retries_left - 1);
            } else {
                // Give up
                logger.err("no pong responses received from {t}", .{motor});
                state.* = .finished;
            }
        },
        .getting_firmware_info => |get| {
            if (get.step != .awaiting_response) return;
            logger.err("firmware info response timed out for {t}", .{motor});
            try handleGetFirmwareInfoFailure(io, socket, motor, states, get.retries_left);
        },
        else => {},
    }
}

fn receiveCanEvent(io: Io, socket: BcmCanSocket, read_buf: *can.ReadBuffer) can.ReadError!can.VescEvent {
    return can_bus.readNextEventOrLogFailure(io, socket, read_buf, logger);
}

fn waitUntilDeadline(io: Io, deadline: Timestamp) void {
    deadline.wait(io) catch {};
}

pub const InitError = Io.Cancelable || Io.ConcurrentError || error{ CanSetupFailed, CanSendFailed, CanReceiveFailed };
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

    var motor_states: PerMotor(MotorInitState) = undefined;
    for (can_bus.motors) |motor| {
        motor_states.forMotor(motor).* = try startPing(io, socket, motor, retry_count);
    }

    while (!allFinished(motor_states)) {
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
                                if (Motor.byId(command.getSenderId())) |motor| {
                                    try handleCommand(io, socket, motor, &motor_states, command);
                                }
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
