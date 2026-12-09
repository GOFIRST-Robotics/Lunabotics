const std = @import("std");
const Io = std.Io;
const linux = std.os.linux;

const config = @import("config");
const on_jetson = config.on_jetson;
const zig_vesc_can = @import("zig-vesc-can");
const can = zig_vesc_can.can;
const packets = zig_vesc_can.packets;
const can_bus = @import("can_bus.zig");
const Motor = can_bus.Motor;
const PerMotor = can_bus.PerMotor;

const creation = @import("../MFR/creation.zig");

const CANOutNode = @This();
pub const NodeName: []const u8 = "CANOutNode";

const logger = std.log.scoped(.can_out);

io: Io,
socket: can.BcmCanSocket,

pub const MotorRequest = union(enum) {
    set_duty: packets.SetDuty,
    set_current: packets.SetCurrent,
    set_current_brake: packets.SetCurrentBrake,
    set_rpm: packets.SetRPM,
    set_pos: packets.SetPos,
};

pub const AllMotorRequests = struct {
    all: PerMotor(MotorRequest) = .init(.{ .set_duty = .{ .duty = 0 } }),

    pub fn forMotor(self: *@This(), motor: Motor) *MotorRequest {
        return self.all.forMotor(motor);
    }
};

pub const inputType = struct {
    motor_requests: *AllMotorRequests,
};

pub const outputConfigs: [0]creation.OutputConfig = .{};
pub const outputType = creation.CreateOutputType(&outputConfigs);

pub fn init(self: *CANOutNode, io: Io, socket: can.BcmCanSocket) void {
    self.io = io;
    self.socket = socket;
}

pub fn deinit(self: *@This()) void {
    _ = self;
}

pub fn update(self: *@This(), input: *const inputType, output: *outputType) void {
    _ = output;

    for (std.enums.values(Motor)) |motor| {
        const packet: packets.Packet = switch (input.motor_requests.forMotor(motor).*) {
            .set_duty => |request| .{ .set_duty = request },
            .set_current => |request| .{ .set_current = request },
            .set_current_brake => |request| .{ .set_current_brake = request },
            .set_rpm => |request| .{ .set_rpm = request },
            .set_pos => |request| .{ .set_pos = request },
        };

        can.sendOnce(self.io, self.socket, 1, packet, null) catch |err| {
            logger.err("failed to send CAN packet: {t}\n", .{err});
        };
    }
}
