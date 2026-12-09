const std = @import("std");
const Io = std.Io;

const zig_vesc_can = @import("zig-vesc-can");
const can = zig_vesc_can.can;
const TxTaskHandle = can.TxTaskHandle;
const commands = zig_vesc_can.commands;
const config_xml = zig_vesc_can.config_xml;
const packets = zig_vesc_can.packets;
const vesc_config = zig_vesc_can.vesc_config;
const MotorControllerConfig = vesc_config.MotorControllerConfig;

const logger = std.log.scoped(.can_bus);

pub const CANInNode = @import("CANInNode.zig");
pub const CANOutNode = @import("CANOutNode.zig");
pub const can_init = @import("can_init.zig");

// CAN ID of the Jetson
pub const controller_id: u8 = 0;

// Expected firmware version for each VESC
// TODO: Figure out what this value actually should be
pub const vesc_firmware_version = struct {
    pub const major: u8 = 255;
    pub const minor: u8 = 255;
};

// VESC IDs of each motor on the bus
pub const Motor = enum(u8) {
    // Eventually, the actual motors in the robot should be put here
    TestMotor = 1,
    DriveFLMotor = 2,
    DriveFRMotor = 3,
    DriveBLMotor = 4,
    DriveBRMotor = 5,
    AugerTiltMotor = 6,
    AugerSpinMotor = 7,
    AuxiliaryMotor = 8,
    DumperMotor = 9,

    pub fn byId(motor_id: u8) ?@This() {
        return std.enums.fromInt(@This(), motor_id);
    }

    pub fn id(self: @This()) u8 {
        return @backingInt(self);
    }
};
pub const motors = std.enums.values(Motor);

const test_motor_config = load_config: {
    @setEvalBranchQuota(1000000);
    const xml = @embedFile("configs/test_config.xml");
    break :load_config config_xml.parseMotorControllerConfigXml(xml);
};

pub fn getMotorConfig(motor: Motor) MotorControllerConfig {
    return switch (motor) {
        .TestMotor => test_motor_config,
    };
}

pub fn PerMotor(inner: type) type {
    return struct {
        values: [motors.len]inner,

        pub fn init(default_value: inner) @This() {
            return .{ .values = @splat(default_value) };
        }

        pub fn forMotor(self: *@This(), motor: Motor) *inner {
            inline for (motors, 0..) |m, i| {
                if (m == motor) return &self.values[i];
            }
            unreachable;
        }
    };
}

pub fn readNextEventOrLogFailure(io: Io, socket: can.BcmCanSocket, read_buf: *can.ReadBuffer, fail_logger: type) can.ReadError!can.VescEvent {
    var read_diag: can.ReadDiagnostic = .{};
    return can.readNextEvent(io, socket, read_buf, &read_diag) catch |err| {
        if (err == error.Canceled) {
            return error.Canceled;
        }

        fail_logger.err("failed to read CAN event: {s}\n", .{read_diag.message});
        if (read_diag.data) |data| switch (data) {
            .bcm_read_err => |e| fail_logger.err("  BCM read error: {t}\n", .{e}),
            .bad_frame => |f| {
                fail_logger.err("  frame: {any}\n", .{f.frame.*});
                if (f.parse_diag) |p| {
                    fail_logger.err("  decode error: {s} at byte {d}\n", .{ p.message, p.byte_position });
                }
            },
            .bad_id => |i| fail_logger.err("  ID: {any}\n", .{i}),
        };

        return err;
    };
}
