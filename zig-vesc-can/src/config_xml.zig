// Comptime parsing for the XML config files exported by VESC Tool
// This is not a full XML parser, just the bare minimum required

const std = @import("std");

const codecs = @import("codecs.zig");
const vesc_config = @import("vesc_config.zig");
const MotorControllerConfig = vesc_config.MotorControllerConfig;

const XmlReader = struct {
    remaining: []const u8,

    pub fn init(xml: []const u8) @This() {
        return .{ .remaining = xml };
    }

    pub fn hasNext(self: @This()) bool {
        return self.remaining.len > 0;
    }

    pub fn peekAhead(self: @This(), ahead: usize) u8 {
        std.debug.assert(ahead < self.remaining.len);
        return self.remaining[ahead];
    }

    pub fn advance(self: *@This(), count: usize) []const u8 {
        std.debug.assert(count <= self.remaining.len);
        defer self.remaining = self.remaining[count..];
        return self.remaining[0..count];
    }

    pub fn peek(self: @This()) u8 {
        return self.peekAhead(0);
    }

    pub fn next(self: *@This()) u8 {
        return self.advance(1)[0];
    }
};

const TagKind = enum {
    open,
    close,
};

const XmlTag = struct {
    name: []const u8,
    kind: TagKind,
};

fn skipWhitespace(reader: *XmlReader) void {
    while (reader.hasNext()) {
        switch (reader.peek()) {
            ' ', '\t', '\r', '\n' => _ = reader.next(),
            else => break,
        }
    }
}

// Reads up to, but does not consume, end_char
fn readStringUntil(reader: *XmlReader, end_char: u8) []const u8 {
    var len: usize = 0;
    while (reader.peekAhead(len) != end_char) {
        len += 1;
    }
    return reader.advance(len);
}

fn skipQuestionTag(reader: *XmlReader) void {
    while (true) {
        _ = readStringUntil(reader, '?');
        _ = reader.next(); // Skip ?
        if (reader.next() == '>') {
            break;
        }
    }
}

fn nextTag(reader: *XmlReader) XmlTag {
    while (true) {
        skipWhitespace(reader);
        std.debug.assert(reader.next() == '<');

        var kind: TagKind = .open;
        switch (reader.peek()) {
            '?' => {
                _ = reader.next();
                skipQuestionTag(reader);
                continue;
            },
            '/' => {
                kind = .close;
                _ = reader.next();
            },
            else => {},
        }
        const name = readStringUntil(reader, '>');
        _ = reader.next(); // Skip >

        return .{ .name = name, .kind = kind };
    }
}

fn nextText(reader: *XmlReader) []const u8 {
    return readStringUntil(reader, '<');
}

fn parseValue(T: type, text: []const u8) T {
    switch (@typeInfo(T)) {
        .int => return std.fmt.parseInt(T, text, 10) catch @compileError("invalid integer"),
        .float => return std.fmt.parseFloat(T, text) catch @compileError("invalid float"),
        .bool => {
            const int_val = std.fmt.parseInt(u8, text, 10) catch @compileError("invalid boolean");
            switch (int_val) {
                0 => return false,
                1 => return true,
                else => @compileError("invalid boolean"),
            }
        },
        .@"struct" => |s| {
            const BackingInt = s.backing_integer orelse @compileError("only bit-packed structs are supported");
            const backing_val = std.fmt.parseInt(BackingInt, text, 10) catch @compileError("invalid backing integer");
            return @bitCast(backing_val);
        },
        .@"enum" => |e| {
            const tag = std.fmt.parseInt(e.tag_type, text, 10) catch @compileError("invalid enum tag");
            return std.enums.fromInt(T, tag) orelse @compileError("invalid enum tag");
        },
        else => @compileError("unsupported type"),
    }
}

fn parseField(T: type, target: *T, field_path: []const u8, text: []const u8) void {
    //@compileLog(std.fmt.comptimePrint("parsing field: {s}", .{field_path}));

    const Separator = enum { dot, underscores };

    const maybe_dot_index = std.mem.findScalar(u8, field_path, '.');
    const maybe_underscores_index = std.mem.find(u8, field_path, "__");

    var maybe_first_separator: ?struct { Separator, usize } = null;
    if (maybe_dot_index) |dot_index| {
        maybe_first_separator = .{ .dot, dot_index };
    }
    if (maybe_underscores_index) |underscores_index| {
        if (maybe_first_separator == null or underscores_index < maybe_first_separator[1]) {
            maybe_first_separator = .{ .underscores, underscores_index };
        }
    }

    if (maybe_first_separator) |first_separator| {
        const separator, const separator_index = first_separator;
        const field_name = field_path[0..separator_index];
        if (!@hasField(T, field_name)) {
            return;
        }

        const FieldT = @FieldType(T, field_name);
        switch (separator) {
            .dot => {
                // Struct field
                const child_path = field_path[(separator_index + 1)..];
                parseField(FieldT, &@field(target, field_name), child_path, text);
            },
            .underscores => {
                // Array element
                const index_str = field_path[(separator_index + 2)..];
                const index = std.fmt.parseInt(usize, index_str, 10) catch {
                    @compileError("invalid array index");
                };

                const ElemT = @typeInfo(FieldT).array.child;
                @field(target, field_name)[index] = parseValue(ElemT, text);
            },
        }
    } else {
        // Regular field
        if (@hasField(T, field_path)) {
            @field(target, field_path) = parseValue(@FieldType(T, field_path), text);
        }
    }
}

pub fn parseMotorControllerConfigXml(comptime xml: []const u8) MotorControllerConfig {
    var reader: XmlReader = .init(xml);
    const open_tag = nextTag(&reader);
    std.debug.assert(std.mem.eql(u8, open_tag.name, "MCConfiguration"));
    std.debug.assert(open_tag.kind == .open);

    var config = std.mem.zeroes(MotorControllerConfig);

    while (true) {
        const tag = nextTag(&reader);
        if (tag.kind == .close) {
            std.debug.assert(std.mem.eql(u8, tag.name, "MCConfiguration"));
            break;
        }

        const value_str = nextText(&reader);
        if (std.mem.eql(u8, tag.name, "ConfigVersion")) {
            std.debug.assert(std.mem.eql(u8, value_str, "4"));
        } else {
            parseField(MotorControllerConfig, &config, tag.name, value_str);
        }

        const close_tag = nextTag(&reader);
        std.debug.assert(std.mem.eql(u8, close_tag.name, tag.name));
        std.debug.assert(close_tag.kind == .close);
    }

    skipWhitespace(&reader);
    std.debug.assert(!reader.hasNext());

    // Round-trip encode to ensure received config will be exactly equal to parsed config
    const buffer_len = MotorControllerConfig.Codec.encodedLength(config);
    var buffer: [buffer_len]u8 = undefined;
    var writer: codecs.BufWriter = .into(&buffer);
    MotorControllerConfig.Codec.encode(config, &writer) catch unreachable;

    var buf_reader: codecs.BufReader = .from(&buffer);
    return MotorControllerConfig.Codec.decode(&buf_reader, null) catch unreachable;
}

test "parse example config works at comptime" {
    comptime {
        @setEvalBranchQuota(1000000); // This is a big number, TODO: reduce?
        const xml = @embedFile("test_config.xml");
        _ = parseMotorControllerConfigXml(xml);
    }
}
