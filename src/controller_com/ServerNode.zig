const std = @import("std");
const protocol = @import("protocol.zig");
const Io = std.Io;
const net = Io.net;
const TeleopStateMachineNode = @import("../teleop_state_machine/TeleopStateMachineNode.zig");
const creation = @import("../MFR/creation.zig");

const ServerNode = @This();
pub const NodeName: []const u8 = "ServerNode";

const logger = std.log.scoped(.server);

const server_address: net.IpAddress = .{
    .ip4 = .{
        .port = protocol.port,
        .bytes = .{ 0, 0, 0, 0 },
    },
};

const connection_timeout = Io.Duration.fromMilliseconds(500); // How long to wait before timeout

const ConnectedEnum = enum(u8) { lost, connected };

const ControllerState = union(ConnectedEnum) {
    lost: void,
    connected: struct {
        last_time: Io.Timestamp,
        data: protocol.ControllerData,
    },
};

const StreamDeckState = union(ConnectedEnum) {
    lost: void,
    connected: struct {
        last_time: Io.Timestamp,
        data: protocol.StreamDeckData,
    },
};

/// returns null if neither the controller nor the stream deck are connected
pub fn mostRecentMessageTime(self: *const @This()) ?Io.Timestamp {
    if (self.controller_state == .lost and self.stream_deck_state == .lost) {
        return null;
    } else if (self.controller_state == .connected and self.stream_deck_state == .lost) {
        return self.controller_state.connected.last_time;
    } else if (self.controller_state == .lost and self.stream_deck_state == .connected) {
        return self.controller_state.connected.last_time;
    } else if (self.controller_state == .connected and self.stream_deck_state == .connected) {
        if (self.controller_state.connected.last_time.compare(.gt, self.stream_deck_state.connected.last_time)) {
            return self.controller_state.connected.last_time;
        } else {
            return self.stream_deck_state.connected.last_time;
        }
    } else {
        unreachable;
    }
}

io: Io,
socket: net.Socket,
loops: u64,

controller_state: ControllerState,
stream_deck_state: StreamDeckState,

pub const inputType = struct {};

pub const outputConfigs = [_]creation.OutputConfig{
    .{
        .output_node = TeleopStateMachineNode,
        .output_field = &.{.{
            .field = .controller_info,
            .buffering_type = .double_buffered,
        }},
    },
};
pub const outputType = creation.CreateOutputType(&outputConfigs);

pub fn init(self: *@This(), io: Io) void {
    self.io = io;
    self.loops = 0;

    self.controller_state = .lost;
    self.stream_deck_state = .lost;

    self.socket = server_address.bind(io, .{ .protocol = .udp, .mode = .dgram }) catch @panic("Failed to open UDP controller connection");
    logger.info("Successfully bound server to port {d}", .{protocol.port});
}

pub fn deinit(self: *@This()) void {
    self.socket.close(self.io);
}

pub fn update(self: *@This(), input: *inputType, output: *outputType) void {
    _ = input;

    var dgram_buf: [1024]u8 = undefined;

    const receive_timeout: Io.Timeout = t: {
        if (mostRecentMessageTime(self)) |most_recent| {
            break :t .{ .deadline = .{ .raw = most_recent.addDuration(.fromMilliseconds(20)), .clock = .awake } };
        } else {
            break :t .{ .duration = .{ .raw = .fromMilliseconds(20), .clock = .awake } };
        }
    };

    // if timeout then controller values are invalid
    const receive_result = self.socket.receiveTimeout(self.io, &dgram_buf, receive_timeout) catch |err| {
        switch (err) {
            error.Canceled => return,
            error.Timeout => {
                logger.warn("Connection to client timed out!", .{});
                self.controller_state = .lost;
                self.stream_deck_state = .lost;
            },
            else => {
                logger.warn("Got unexpected error while receiving message from client: {t}", .{err});
            },
        }
        return;
    };
    errdefer comptime unreachable;

    const current_time = Io.Timestamp.now(self.io, .awake);
    // Io.Timestamp.now gives back zero when getting the time fails
    if (current_time.nanoseconds == 0) {
        logger.warn("Failed to get current time from the awake clock", .{});
        return;
    }

    defer {
        switch (self.controller_state) {
            .connected => |con| {
                if (con.last_time.durationTo(current_time).toMilliseconds() > 30) {
                    self.controller_state = .lost;
                    output.TeleopStateMachine.controller_info.*.controller_state = null;
                } else {
                    output.TeleopStateMachine.controller_info.*.controller_state = con.data;
                }
            },
            .lost => {
                output.TeleopStateMachine.controller_info.*.controller_state = null;
            },
        }
        switch (self.stream_deck_state) {
            .connected => |sd| {
                if (sd.last_time.durationTo(current_time).toMilliseconds() > 30) {
                    self.stream_deck_state = .lost;
                    output.TeleopStateMachine.controller_info.*.stream_deck_state = null;
                } else {
                    output.TeleopStateMachine.controller_info.*.stream_deck_state = sd.data;
                }
            },
            .lost => {
                output.TeleopStateMachine.controller_info.*.stream_deck_state = null;
            },
        }
    }

    const message = protocol.parseDgram(receive_result.data) catch |err| {
        logger.warn("Dropped dgram of {d} bytes; {s}", .{ receive_result.data.len, @errorName(err) });
        return;
    };
    const message_time = message.timestamp;

    const message_age = message_time.durationTo(current_time);
    if (message_age.nanoseconds > Io.Duration.fromSeconds(1).nanoseconds) {
        logger.info("Got stale data, {f} old\ncurrent time: {d}ns\nmessage time: {d}ns", .{
            message_age,
            current_time,
            message_time,
        });
        return;
    }

    switch (message.payload) {
        .controller => |controller_data| {
            switch (self.controller_state) {
                .lost => {
                    self.controller_state = .{ .connected = .{
                        .last_time = message_time,
                        .data = controller_data,
                    } };
                },
                .connected => |*con| {
                    // if this is true then this dgram is either old data or a duplicate
                    if (message_time.nanoseconds < con.last_time.nanoseconds) {
                        return;
                    }
                    con.* = .{
                        .last_time = message_time,
                        .data = controller_data,
                    };
                },
            }
        },
        .controller_down => {
            self.controller_state = .lost;
        },
        .stream_deck => |stream_deck_data| {
            switch (self.stream_deck_state) {
                .lost => {
                    self.stream_deck_state = .{ .connected = .{
                        .last_time = message_time,
                        .data = stream_deck_data,
                    } };
                },
                .connected => |*deck| {
                    // if this is true then this dgram is either old data or a duplicate
                    if (message_time.nanoseconds < deck.last_time.nanoseconds) {
                        return;
                    }
                    deck.* = .{
                        .last_time = message_time,
                        .data = stream_deck_data,
                    };
                },
            }
        },
        .stream_deck_down => {
            self.stream_deck_state = .lost;
        },
        .ending_connection => {
            self.stream_deck_state = .lost;
            self.controller_state = .lost;
        },
    }
}
