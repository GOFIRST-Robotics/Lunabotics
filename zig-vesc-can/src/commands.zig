const std = @import("std");
const Io = std.Io;

const can = @import("can.zig");
const BcmCanSocket = can.BcmCanSocket;
const WriteDiagnostic = can.WriteDiagnostic;
const WriteError = can.WriteError;
const codecs = @import("codecs.zig");
const packets = @import("packets.zig");
const PacketType = packets.PacketType;
const vesc_config = @import("vesc_config.zig");
const MotorControllerConfig = vesc_config.MotorControllerConfig;

// Requests

pub const RequestType = enum(u8) {
    get_fw_version = 0,
    get_mcconf = 14,
};

pub const Request = union(RequestType) {
    get_fw_version,
    get_mcconf,

    pub const Codec = codecs.PrefixedUnion(@This(), codecs.IntEnum(RequestType), .{
        .get_fw_version = codecs.Empty,
        .get_mcconf = codecs.Empty,
    });
};

// Responses

pub const ResponseType = enum(u8) {
    fw_version = 0,
    mcconf = 14,

    pub const Codec = codecs.IntEnum(@This());
};

pub const Response = union(ResponseType) {
    fw_version: FirmwareVersionInfo,
    mcconf: McconfData,

    pub const Codec = codecs.PrefixedUnion(@This(), ResponseType.Codec, .{
        .fw_version = FirmwareVersionInfo.Codec,
        .mcconf = McconfData.Codec,
    });
};

pub const QmlUIMode = enum(u8) {
    none = 0,
    not_fullscreen = 1,
    fullscreen = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FirmwareVersionInfo = struct {
    firmware_version_major: u8,
    firmware_version_minor: u8,
    hardware_name: []const u8,
    stm32_uid: [12]u8,
    pairing_done: bool,
    firmware_test_version_number: u8,
    hardware_type: packets.HardwareType,
    has_custom_config: bool,
    has_phase_filters: bool,
    qmlui_hardware_mode: QmlUIMode,
    qmlui_app_mode: QmlUIMode,
    qml_code_flags: u8,
    nrf_flags: u8,
    firmware_name: []const u8,
    hardware_crc: u32,

    pub const Codec = codecs.Struct(@This(), .{
        .firmware_version_major = codecs.Int(u8),
        .firmware_version_minor = codecs.Int(u8),
        .hardware_name = codecs.NullTerminatedBytes,
        .stm32_uid = codecs.Array(12, codecs.Int(u8)),
        .pairing_done = codecs.Boolean,
        .firmware_test_version_number = codecs.Int(u8),
        .hardware_type = packets.HardwareType.Codec,
        .has_custom_config = codecs.Boolean,
        .has_phase_filters = codecs.Boolean,
        .qmlui_hardware_mode = QmlUIMode.Codec,
        .qmlui_app_mode = QmlUIMode.Codec,
        .qml_code_flags = codecs.Int(u8),
        .nrf_flags = codecs.Int(u8),
        .firmware_name = codecs.NullTerminatedBytes,
        .hardware_crc = codecs.Int(u32),
    });
};

pub const McconfData = struct {
    _signature: u32 = vesc_config.mcconf_signature, // Do not change
    config: MotorControllerConfig,

    pub const Codec = codecs.Struct(@This(), .{
        ._signature = codecs.Int(u32),
        .config = MotorControllerConfig.Codec,
    });
};

// IO

pub const max_length: usize = 512;

pub const DesiredResponse = enum {
    send_reply, // Default
    dont_reply,
    reply_as_request,
};

pub const IncomingCommand = union(enum) {
    request: struct {
        sender_id: u8,
        desired_response: DesiredResponse,
        body: Request,
    },
    response: struct {
        sender_id: u8,
        body: Response,
    },

    pub fn getSenderId(self: @This()) u8 {
        return switch (self) {
            .request => |req| req.sender_id,
            .response => |res| res.sender_id,
        };
    }
};

pub const CommandReceiver = struct {
    pub const ProcessError = codecs.DecodeError || error{ BufferIndexOutOfBounds, CrcMismatch };

    const packet_types = [_]packets.PacketType{
        .process_short_buffer,
        .fill_rx_buffer,
        .fill_rx_buffer_long,
        .process_rx_buffer,
    };

    socket: can.BcmCanSocket,
    controller_id: u8,
    rx_handles: [packet_types.len]can.RxTaskHandle,
    rx_buffer: [max_length]u8,

    pub fn init(io: Io, socket: can.BcmCanSocket, controller_id: u8) can.WriteError!@This() {
        var rx_handles: [packet_types.len]can.RxTaskHandle = undefined;
        for (packet_types, 0..) |packet_type, i| {
            rx_handles[i] = try can.setupReceive(io, socket, .{
                .vesc_id = controller_id,
                .packet_type = packet_type,
                .ignore_duplicates = false,
                .timeout = null,
                .rate_limit = null,
            }, null);
        }

        return .{
            .socket = socket,
            .controller_id = controller_id,
            .rx_handles = rx_handles,
            .rx_buffer = @splat(0),
        };
    }

    pub fn deinit(self: @This(), io: Io) void {
        for (self.rx_handles) |handle| {
            can.deleteRxTask(io, self.socket, handle, null) catch {};
        }
    }

    fn fillBuffer(self: *@This(), base_index: usize, data: []const u8) ProcessError!void {
        const end_index = base_index + data.len;
        if (end_index <= max_length) {
            @memcpy(self.rx_buffer[base_index..end_index], data);
        } else {
            return error.BufferIndexOutOfBounds;
        }
    }

    fn processBuffer(sender_id: u8, send_mode: packets.BufferSendMode, buffer: []const u8) ProcessError!IncomingCommand {
        if (send_mode == .response) {
            var reader = codecs.BufReader.from(buffer);
            const response = try Response.Codec.decode(&reader, null);

            return .{ .response = .{ .sender_id = sender_id, .body = response } };
        } else {
            // Request
            var reader = codecs.BufReader.from(buffer);
            const request = try Request.Codec.decode(&reader, null);

            return .{ .request = .{
                .sender_id = sender_id,
                .desired_response = switch (send_mode) {
                    .request => .send_reply,
                    .request_dont_reply => .dont_reply,
                    .request_reply_as_request => .reply_as_request,
                    .response => unreachable,
                },
                .body = request,
            } };
        }
    }

    pub fn processPacket(self: *@This(), packet: packets.Packet) ProcessError!?IncomingCommand {
        switch (packet) {
            .process_short_buffer => |p| return try processBuffer(p.sender_id, p.send_mode, p.data),
            .fill_rx_buffer => |p| try self.fillBuffer(p.base_index, p.data),
            .fill_rx_buffer_long => |p| try self.fillBuffer(p.base_index, p.data),
            .process_rx_buffer => |p| {
                if (p.length > max_length) {
                    return error.BufferIndexOutOfBounds;
                }

                const buffer = self.rx_buffer[0..p.length];
                const buffer_crc = calculateCrc(buffer);
                if (buffer_crc != p.crc) {
                    return error.CrcMismatch;
                }

                return try processBuffer(p.sender_id, p.send_mode, buffer);
            },
            else => {},
        }
        return null;
    }
};

pub const SendError = can.SendError || error{CommandTooLarge};

pub const OutgoingRequest = struct {
    sender_id: u8,
    receiver_id: u8,
    desired_response: DesiredResponse = .send_reply,
    body: Request,
};

pub fn sendRequest(io: Io, socket: BcmCanSocket, request: OutgoingRequest, diag: ?*WriteDiagnostic) SendError!void {
    const send_mode: packets.BufferSendMode = switch (request.desired_response) {
        .send_reply => .request,
        .dont_reply => .request_dont_reply,
        .reply_as_request => .request_reply_as_request,
    };

    var buffer: [max_length]u8 = undefined;
    var writer = codecs.BufWriter.into(&buffer);
    Request.Codec.encode(request.body, &writer) catch |err| {
        switch (err) {
            error.BufferTooSmall => return error.CommandTooLarge,
        }
    };

    try sendCommandBuffer(io, socket, request.sender_id, request.receiver_id, send_mode, writer.writtenData(), diag);
}

pub const OutgoingResponse = struct {
    sender_id: u8,
    receiver_id: u8,
    body: Response,
};

pub fn sendResponse(io: Io, socket: BcmCanSocket, response: OutgoingResponse, diag: ?*WriteDiagnostic) SendError!void {
    var buffer: [max_length]u8 = undefined;
    var writer = codecs.BufWriter.into(&buffer);
    Response.Codec.encode(response.body, &writer) catch |err| {
        switch (err) {
            error.BufferTooSmall => return error.CommandTooLarge,
        }
    };

    try sendCommandBuffer(io, socket, response.sender_id, response.receiver_id, .response, writer.writtenData(), diag);
}

fn sendCommandBuffer(
    io: Io,
    socket: BcmCanSocket,
    sender_id: u8,
    receiver_id: u8,
    send_mode: packets.BufferSendMode,
    data: []const u8,
    diag: ?*WriteDiagnostic,
) can.SendError!void {
    if (data.len <= 6) {
        // Data fits in single packet
        try can.sendOnce(io, socket, receiver_id, .{ .process_short_buffer = .{
            .sender_id = sender_id,
            .send_mode = send_mode,
            .data = data,
        } }, diag);
        return;
    }

    // Split into several packets
    var position: usize = 0;
    while (position < data.len and position < 256) {
        const fragment_len = @min(data.len - position, 7);
        try can.sendOnce(io, socket, receiver_id, .{ .fill_rx_buffer = .{
            .base_index = @intCast(position),
            .data = data[position..][0..fragment_len],
        } }, diag);
        position += 7;
    }
    while (position < data.len) {
        const fragment_len = @min(data.len - position, 6);
        try can.sendOnce(io, socket, receiver_id, .{ .fill_rx_buffer_long = .{
            .base_index = @intCast(position),
            .data = data[position..][0..fragment_len],
        } }, diag);
        position += 6;
    }

    try can.sendOnce(io, socket, receiver_id, .{ .process_rx_buffer = .{
        .sender_id = sender_id,
        .send_mode = send_mode,
        .length = @intCast(data.len),
        .crc = calculateCrc(data),
    } }, diag);
}

pub const OutgoingCommand = union(enum) {
    request: struct {
        sender_id: u8,
        receiver_id: u8,
        desired_response: DesiredResponse = .send_reply,
        body: Request,
    },
    response: struct {
        sender_id: u8,
        receiver_id: u8,
        body: Response,
    },
};

// CRC

// TODO: Maybe generate at comptime instead of hardcoding? Although I have no idea how this was created
const crc_lookup = [_]u16{
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7, 0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6, 0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485, 0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4, 0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
    0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823, 0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
    0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12, 0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
    0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41, 0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
    0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70, 0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
    0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f, 0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e, 0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d, 0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c, 0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab, 0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
    0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a, 0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
    0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9, 0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
    0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8, 0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0,
};

fn calculateCrc(data: []const u8) u16 {
    var crc: u16 = 0;
    for (data) |byte| {
        crc = crc_lookup[(crc >> 8) ^ byte] ^ (crc << 8);
    }
    return crc;
}
