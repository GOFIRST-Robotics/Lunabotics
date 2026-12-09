const std = @import("std");
const Io = std.Io;

const can_bus = @import("../can_bus/can_bus.zig");
const Motor = can_bus.Motor;
const CANInNode = @import("../can_bus/CANInNode.zig");
const AllMotorStatuses = CANInNode.AllMotorStatuses;
const CANOutNode = @import("../can_bus/CANOutNode.zig");
const AllMotorRequests = CANOutNode.AllMotorRequests;
const protocol = @import("../controller_com/protocol.zig");
const ControllerData = protocol.ControllerData;
const StreamDeckData = protocol.StreamDeckData;
const creation = @import("../MFR/creation.zig");

const TeleopStateMachine = @This();
pub const NodeName: []const u8 = "TeleopStateMachine";

const logger = std.log.scoped(.teleop_state_machine);

const JOYSTICK_DEADBAND = 0.05;
const TILT_CURRENT_THRESHOLD = 0.01;

const RobotState = union(enum) {
    Driving: void,
    TiltAugerDown: struct { avg_current: f32 = 0 },
    BeginDig: void,
    Digging: DiggingState,
    Auto: void,
    Idle: void,
    Disable: void,
};
const DiggingState = enum { Plunging, DiggingBottom };

io: Io,
// If null then the devices are either not plugged in or data is stale
last_controller_state: ?ControllerData,
last_stream_deck_state: ?StreamDeckData,
state: RobotState,
prev_timestamp: Io.Timestamp,

pub const ControllerInfo = struct {
    controller_state: ?ControllerData = null,
    stream_deck_state: ?StreamDeckData = null,
};

pub const inputType = struct {
    controller_info: *ControllerInfo,
    motor_status: *AllMotorStatuses,
};

pub const outputConfigs = [_]creation.OutputConfig{
    .{
        .output_node = CANOutNode,
        .output_field = &.{.{
            .field = .motor_requests,
            .buffering_type = .double_buffered,
        }},
    },
};

pub const outputType = creation.CreateOutputType(&outputConfigs);

pub fn init(self: *@This(), io: Io) void {
    self.io = io;
    self.state = .Idle;
    self.last_controller_state = null;
    self.last_stream_deck_state = null;
}

pub fn update(self: *@This(), input: *inputType, output: *outputType) void {
    defer self.last_controller_state = input.controller_info.controller_state;
    defer self.last_stream_deck_state = input.controller_info.stream_deck_state;

    const motor_requests = output.CANOutNode.motor_requests;
    const controller = input.controller_info.controller_state orelse {
        self.state = .Idle;
        disable(motor_requests);
        return;
    };
    var tilt_motor_current: f32 = 0;
    var auger_speed: f32 = 0;
    var aux_speed: f32 = 0;
    if (input.motor_status.forMotor(Motor.AugerTiltMotor).status_1) |status| {
        tilt_motor_current = status.current;
    }
    if (input.motor_status.forMotor(Motor.AugerSpinMotor).status_1) |status| {
        auger_speed = status.erpm;
    }
    if (input.motor_status.forMotor(Motor.AuxiliaryMotor).status_1) |status| {
        aux_speed = status.erpm;
    }
    switch (self.state) {
        .Driving => driving(controller.right_stick.x, controller.right_stick.y, motor_requests),
        .TiltAugerDown => |*s| tiltAugerDown(self, &s.avg_current, tilt_motor_current, motor_requests),
        .BeginDig => beginDig(self, auger_speed, aux_speed, motor_requests),
        .Idle => idle(self, controller, motor_requests),
        else => {},
    }
}

fn driving(x: f32, y: f32, motor_requests: *AllMotorRequests) void {
    _ = x;
    _ = y;
    const req_FL = motor_requests.forMotor(Motor.DriveFLMotor);
    const req_FR = motor_requests.forMotor(Motor.DriveFRMotor);
    const req_BL = motor_requests.forMotor(Motor.DriveBLMotor);
    const req_BR = motor_requests.forMotor(Motor.DriveBRMotor);
    req_FL.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    req_FR.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    req_BL.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    req_BR.* = .{ .set_duty = .{ .duty = 0 } }; // Update
}

fn tiltAugerDown(self: *TeleopStateMachine, avg_current: *f32, tilt_current: f32, motor_requests: *AllMotorRequests) void {
    const dt: f32 = @floatFromInt(Io.Timestamp.now(self.io, .awake).nanoseconds - self.prev_timestamp.nanoseconds);
    const req = motor_requests.forMotor(Motor.AugerTiltMotor);
    req.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    avg_current.* += (tilt_current * dt);
    if (@abs(avg_current.*) < TILT_CURRENT_THRESHOLD) {
        self.state = .BeginDig;
    }
}

fn beginDig(self: *TeleopStateMachine, auger_speed: f32, aux_speed: f32, motor_requests: *AllMotorRequests) void {
    const auger_threshold = 1;
    const aux_threshold = 1;
    const req_spin = motor_requests.forMotor(Motor.AugerSpinMotor);
    const req_aux = motor_requests.forMotor(Motor.AuxiliaryMotor);
    req_spin.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    req_aux.* = .{ .set_duty = .{ .duty = 0 } }; // Update
    if (auger_speed > auger_threshold and aux_speed > aux_threshold) {
        self.state = .{ .Digging = .Plunging };
    }
}

fn idle(self: *TeleopStateMachine, controller: ControllerData, motor_requests: *AllMotorRequests) void {
    disable(motor_requests);
    if (controller.buttons.north) {
        self.state = .{ .TiltAugerDown = .{} };
    } else if (@abs(controller.right_stick.x) > JOYSTICK_DEADBAND or @abs(controller.right_stick.y) > JOYSTICK_DEADBAND) {
        self.state = .Driving;
    }
}

fn disable(motor_requests: *AllMotorRequests) void {
    motor_requests.* = .{};
}
