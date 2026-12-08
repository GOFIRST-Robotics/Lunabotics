// The names of all struct fields here must match the VESC tool XML output exactly
// Enums and bitfields can be different though, they are stored as ints in XML

const std = @import("std");
const codecs = @import("codecs.zig");

pub const mcconf_signature: u32 = 471314414;

pub const PwmMode = enum(u8) {
    nonsynchronous_hisw = 0,
    synchronous = 1,
    bipolar = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const CommMode = enum(u8) {
    integrate = 0,
    delay = 1,

    pub const Codec = codecs.IntEnum(@This());
};

pub const MotorType = enum(u8) {
    bldc = 0,
    dc = 1,
    foc = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const SensorMode = enum(u8) {
    sensorless = 0,
    sensored = 1,
    hybrid = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const AdditionalFaults = packed struct(u8) {
    encoder_slip: bool,
    overspeed: bool,
    underspeed: bool,
    absolute_overspeed: bool,
    _unused: u4,

    pub const Codec = codecs.BitCast(@This(), codecs.Int(u8));
};

pub const FocSensorMode = enum(u8) {
    sensorless = 0,
    encoder = 1,
    hall = 2,
    hfi = 3,
    hfi_start = 4,
    hfi_v2 = 5,
    hfi_v3 = 6,
    hfi_v4 = 7,
    hfi_v5 = 8,
    encoder_ab = 9,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocControlSampleMode = enum(u8) {
    v0 = 0,
    v0_v7 = 1,
    v0_v7_interpol = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocCurrentSampleMode = enum(u8) {
    longest_zero = 0,
    all_sensors = 1,
    high_current = 2,
    best_sensor = 3,

    pub const Codec = codecs.IntEnum(@This());
};

pub const SatCompMode = enum(u8) {
    disabled = 0,
    factor = 1,
    lambda = 2,
    lambda_and_factor = 3,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocCcDecouplingMode = enum(u8) {
    disabled = 0,
    cross = 1,
    bemf = 2,
    cross_bemf = 3,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocObserverType = enum(u8) {
    ortega_original = 0,
    mxlemming = 1,
    ortega_lambda_comp = 2,
    mxlemming_lambda_comp = 3,
    mxv = 4,
    mxv_lambda_comp = 5,
    mxv_lambda_comp_lin = 6,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocHfiAmbMode = enum(u8) {
    six_vector = 0,
    d_single_pulse = 1,
    d_double_pulse = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocHfiSamples = enum(u8) {
    n_8 = 0,
    n_16 = 1,
    n_32 = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocOffsetsCalMode = packed struct(u8) {
    calibrate_on_boot: bool,
    write_enabled: bool,
    auto_calibrate: bool,
    _unused: u5,

    pub const Codec = codecs.BitCast(@This(), codecs.Int(u8));
};

pub const FocMtpaMode = enum(u8) {
    off = 0,
    iq_target = 1,
    iq_measured = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const FocSpeedSrc = enum(u8) {
    corrected = 0,
    observer = 1,

    pub const Codec = codecs.IntEnum(@This());
};

pub const PidRate = enum(u8) {
    hz_25 = 0,
    hz_50 = 1,
    hz_100 = 2,
    hz_250 = 3,
    hz_500 = 4,
    hz_1000 = 5,
    hz_2500 = 6,
    hz_5000 = 7,
    hz_10000 = 8,

    pub const Codec = codecs.IntEnum(@This());
};

pub const SPidSpeedSrc = enum(u8) {
    pll = 0,
    fast = 1,
    faster = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const SensorPortMode = enum(u8) {
    hall = 0,
    abi = 1,
    as5047_spi = 2,
    ad2s1205 = 3,
    sincos = 4,
    ts5700n8501 = 5,
    ts5700n8501_multiturn = 6,
    mt6816_spi_hw = 7,
    as5x47u_spi = 8,
    bissc = 9,
    tle5012_ssc_sw = 10,
    tle5012_ssc_hw = 11,
    custom_encoder = 12,
    pwm = 13,
    pwm_abi = 14,
    ma782 = 15,
    amt22 = 16,
    mt6835_spi_hw = 17,
    pwm_abi_inverted = 18,

    pub const Codec = codecs.IntEnum(@This());
};

pub const Drv8301OcMode = enum(u8) {
    oc_limit = 0,
    oc_latch_shutdown = 1,
    oc_report_only = 2,
    oc_disabled = 3,

    pub const Codec = codecs.IntEnum(@This());
};

pub const OutAuxMode = enum(u8) {
    off = 0,
    on_after_2s = 1,
    on_after_5s = 2,
    on_after_10s = 3,
    unused = 4,
    on_when_running = 5,
    on_when_not_running = 6,
    motor_50 = 7,
    mosfet_50 = 8,
    motor_70 = 9,
    mosfet_70 = 10,
    motor_mosfet_50 = 11,
    motor_mosfet_70 = 12,

    pub const Codec = codecs.IntEnum(@This());
};

pub const TempSensorType = enum(u8) {
    ntc_10k_25c = 0,
    ptc_1k_100c = 1,
    kty83_122 = 2,
    ntc_100k_25c = 3,
    kty84_130 = 4,
    ntcx = 5,
    ptcx = 6,
    pt1000 = 7,
    disabled = 8,

    pub const Codec = codecs.IntEnum(@This());
};

pub const BatteryType = enum(u8) {
    liion_3_0__4_2 = 0,
    liiron_2_6__3_6 = 1,
    lead_acid = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const BmsType = enum(u8) {
    none = 0,
    vesc = 1,

    pub const Codec = codecs.IntEnum(@This());
};

pub const LimitMode = packed struct(u8) {
    overtemp: bool,
    soc: bool,
    vcell_min: bool,
    vcell_max: bool,
    _unused: u4,

    pub const Codec = codecs.BitCast(@This(), codecs.Int(u8));
};

pub const BmsFwdCanMode = enum(u8) {
    disabled = 0,
    usb = 1,
    any = 2,

    pub const Codec = codecs.IntEnum(@This());
};

pub const BmsConfig = struct {
    type: BmsType,
    limit_mode: LimitMode,
    t_limit_start: u8,
    t_limit_end: u8,
    soc_limit_start: f32,
    soc_limit_end: f32,
    vmin_limit_start: f32,
    vmin_limit_end: f32,
    vmax_limit_start: f32,
    vmax_limit_end: f32,
    fwd_can_mode: BmsFwdCanMode,

    pub const Codec = codecs.Struct(@This(), .{
        .type = BmsType.Codec,
        .limit_mode = LimitMode.Codec,
        .t_limit_start = codecs.Int(u8),
        .t_limit_end = codecs.Int(u8),
        .soc_limit_start = codecs.Float16(1000),
        .soc_limit_end = codecs.Float16(1000),
        .vmin_limit_start = codecs.Float16(1000),
        .vmin_limit_end = codecs.Float16(1000),
        .vmax_limit_start = codecs.Float16(1000),
        .vmax_limit_end = codecs.Float16(1000),
        .fwd_can_mode = BmsFwdCanMode.Codec,
    });
};

pub const MotorControllerConfig = struct {
    pwm_mode: PwmMode,
    comm_mode: CommMode,
    motor_type: MotorType,
    sensor_mode: SensorMode,
    l_current_max: f32,
    l_current_min: f32,
    l_in_current_max: f32,
    l_in_current_min: f32,
    l_in_current_map_start: f32,
    l_in_current_map_filter: f32,
    l_abs_current_max: f32,
    l_min_erpm: f32,
    l_max_erpm: f32,
    l_erpm_abs_overspeed: f32,
    l_erpm_start: f32,
    l_max_erpm_fbrake: f32,
    l_max_erpm_fbrake_cc: f32,
    l_min_vin: f32,
    l_max_vin: f32,
    l_battery_cut_start: f32,
    l_battery_cut_end: f32,
    l_battery_regen_cut_start: f32,
    l_battery_regen_cut_end: f32,
    l_slow_abs_current: bool,
    l_temp_fet_start: u8,
    l_temp_fet_end: u8,
    l_temp_motor_start: u8,
    l_temp_motor_end: u8,
    l_temp_accel_dec: f32,
    l_min_duty: f32,
    l_max_duty: f32,
    l_watt_max: f32,
    l_watt_min: f32,
    l_current_max_scale: f32,
    l_current_min_scale: f32,
    l_in_current_max_scale: f32,
    l_in_current_min_scale: f32,
    l_duty_start: f32,
    l_additional_faults: AdditionalFaults,
    sl_min_erpm: f32,
    sl_min_erpm_cycle_int_limit: f32,
    sl_max_fullbreak_current_dir_change: f32,
    sl_cycle_int_limit: f32,
    sl_phase_advance_at_br: f32,
    sl_cycle_int_rpm_br: f32,
    sl_bemf_coupling_k: f32,
    hall_table: [8]i8,
    hall_sl_erpm: f32,
    foc_current_kp: f32,
    foc_current_ki: f32,
    foc_f_zv: f32,
    foc_dt_us: f32,
    foc_encoder_inverted: bool,
    foc_encoder_offset: f32,
    foc_encoder_ratio: f32,
    foc_sensor_mode: FocSensorMode,
    foc_pll_kp: f32,
    foc_pll_ki: f32,
    foc_motor_l: f32,
    foc_motor_ld_lq_diff: f32,
    foc_motor_r: f32,
    foc_motor_flux_linkage: f32,
    foc_observer_gain: f32,
    foc_observer_gain_slow: f32,
    foc_observer_offset: f32,
    foc_duty_dowmramp_kp: f32, // yes, these are spelled wrong
    foc_duty_dowmramp_ki: f32,
    foc_start_curr_dec: f32,
    foc_start_curr_dec_rpm: f32,
    foc_openloop_rpm: f32,
    foc_openloop_rpm_low: f32,
    foc_sl_openloop_hyst: f32,
    foc_sl_openloop_time_lock: f32,
    foc_sl_openloop_time_ramp: f32,
    foc_sl_openloop_time: f32,
    foc_sl_openloop_boost_q: f32,
    foc_sl_openloop_max_q: f32,
    foc_hall_table: [8]u8,
    foc_hall_interp_erpm: f32,
    foc_sl_erpm_start: f32,
    foc_sl_erpm: f32,
    foc_control_sample_mode: FocControlSampleMode,
    foc_current_sample_mode: FocCurrentSampleMode,
    foc_sat_comp_mode: SatCompMode,
    foc_sat_comp: f32,
    foc_temp_comp: bool,
    foc_temp_comp_base_temp: f32,
    foc_current_filter_const: f32,
    foc_cc_decoupling: FocCcDecouplingMode,
    foc_observer_type: FocObserverType,
    foc_hfi_amb_mode: FocHfiAmbMode,
    foc_hfi_amb_current: f32,
    foc_hfi_amb_tres: u8,
    foc_hfi_voltage_start: f32,
    foc_hfi_voltage_run: f32,
    foc_hfi_voltage_max: f32,
    foc_hfi_gain: f32,
    foc_hfi_max_err: f32,
    foc_hfi_hyst: f32,
    foc_sl_erpm_hfi: f32,
    foc_hfi_reset_erpm: f32,
    foc_hfi_start_samples: u16,
    foc_hfi_obs_ovr_sec: f32,
    foc_hfi_samples: FocHfiSamples,
    foc_offsets_cal_mode: FocOffsetsCalMode,
    foc_offsets_current: [3]f32,
    foc_offsets_voltage: [3]f32,
    foc_offsets_voltage_undriven: [3]f32,
    foc_phase_filter_enable: bool,
    foc_phase_filter_disable_fault: bool,
    foc_phase_filter_max_erpm: f32,
    foc_mtpa_mode: FocMtpaMode,
    foc_fw_current_max: f32,
    foc_fw_duty_start: f32,
    foc_fw_ramp_time: f32,
    foc_fw_q_current_factor: f32,
    foc_fw_backoff: f32,
    foc_speed_soure: FocSpeedSrc, // this is also spelled wrong
    foc_short_ls_on_zero_duty: bool,
    foc_overmod_factor: f32,
    foc_mag_vd_max: f32,
    sp_pid_loop_rate: PidRate,
    s_pid_kp: f32,
    s_pid_ki: f32,
    s_pid_kd: f32,
    s_pid_kd_filter: f32,
    s_pid_min_erpm: f32,
    s_pid_allow_braking: bool,
    s_pid_ramp_erpms_s: f32,
    s_pid_speed_source: SPidSpeedSrc,
    p_pid_kp: f32,
    p_pid_ki: f32,
    p_pid_kd: f32,
    p_pid_kd_proc: f32,
    p_pid_kd_filter: f32,
    p_pid_ang_div: f32,
    p_pid_gain_dec_angle: f32,
    p_pid_offset: f32,
    cc_startup_boost_duty: f32,
    cc_min_current: f32,
    cc_gain: f32,
    cc_ramp_step_max: f32,
    m_fault_stop_time_ms: i32,
    m_duty_ramp_step: f32,
    m_current_backoff_gain: f32,
    m_encoder_counts: u32,
    m_encoder_sin_amp: f32,
    m_encoder_cos_amp: f32,
    m_encoder_sin_offset: f32,
    m_encoder_cos_offset: f32,
    m_encoder_sincos_filter_constant: f32,
    m_encoder_sincos_phase_correction: f32,
    m_sensor_port_mode: SensorPortMode,
    m_invert_direction: bool,
    m_drv8301_oc_mode: Drv8301OcMode,
    m_drv8301_oc_adj: u8,
    m_bldc_f_sw_min: f32,
    m_bldc_f_sw_max: f32,
    m_dc_f_sw: f32,
    m_ntc_motor_beta: f32,
    m_out_aux_mode: OutAuxMode,
    m_motor_temp_sens_type: TempSensorType,
    m_ptc_motor_coeff: f32,
    m_ntcx_ptcx_res: f32,
    m_ntcx_ptcx_temp_base: f32,
    m_hall_extra_samples: u8,
    m_batt_filter_const: u8,
    si_motor_poles: u8,
    si_gear_ratio: f32,
    si_wheel_diameter: f32,
    si_battery_type: BatteryType,
    si_battery_cells: u8,
    si_battery_ah: f32,
    si_motor_nl_current: f32,
    bms: BmsConfig,

    pub const Codec = codecs.Struct(@This(), .{
        .pwm_mode = PwmMode.Codec,
        .comm_mode = CommMode.Codec,
        .motor_type = MotorType.Codec,
        .sensor_mode = SensorMode.Codec,
        .l_current_max = codecs.Float32Auto,
        .l_current_min = codecs.Float32Auto,
        .l_in_current_max = codecs.Float32Auto,
        .l_in_current_min = codecs.Float32Auto,
        .l_in_current_map_start = codecs.Float16(10_000),
        .l_in_current_map_filter = codecs.Float16(10_000),
        .l_abs_current_max = codecs.Float32Auto,
        .l_min_erpm = codecs.Float32Auto,
        .l_max_erpm = codecs.Float32Auto,
        .l_erpm_abs_overspeed = codecs.Float32Auto,
        .l_erpm_start = codecs.Float16(10_000),
        .l_max_erpm_fbrake = codecs.Float16(0.1),
        .l_max_erpm_fbrake_cc = codecs.Float16(0.1),
        .l_min_vin = codecs.Float16(10),
        .l_max_vin = codecs.Float16(10),
        .l_battery_cut_start = codecs.Float16(10),
        .l_battery_cut_end = codecs.Float16(10),
        .l_battery_regen_cut_start = codecs.Float16(10),
        .l_battery_regen_cut_end = codecs.Float16(10),
        .l_slow_abs_current = codecs.Boolean,
        .l_temp_fet_start = codecs.Int(u8),
        .l_temp_fet_end = codecs.Int(u8),
        .l_temp_motor_start = codecs.Int(u8),
        .l_temp_motor_end = codecs.Int(u8),
        .l_temp_accel_dec = codecs.Float16(10_000),
        .l_min_duty = codecs.Float16(10_000),
        .l_max_duty = codecs.Float16(10_000),
        .l_watt_max = codecs.Float32Auto,
        .l_watt_min = codecs.Float32Auto,
        .l_current_max_scale = codecs.Float16(10_000),
        .l_current_min_scale = codecs.Float16(10_000),
        .l_in_current_max_scale = codecs.Float16(10_000),
        .l_in_current_min_scale = codecs.Float16(10_000),
        .l_duty_start = codecs.Float16(10_000),
        .l_additional_faults = AdditionalFaults.Codec,
        .sl_min_erpm = codecs.Float32Auto,
        .sl_min_erpm_cycle_int_limit = codecs.Float32Auto,
        .sl_max_fullbreak_current_dir_change = codecs.Float32Auto,
        .sl_cycle_int_limit = codecs.Float16(10),
        .sl_phase_advance_at_br = codecs.Float16(10_000),
        .sl_cycle_int_rpm_br = codecs.Float32Auto,
        .sl_bemf_coupling_k = codecs.Float32Auto,
        .hall_table = codecs.Array(8, codecs.Int(i8)),
        .hall_sl_erpm = codecs.Float32Auto,
        .foc_current_kp = codecs.Float32Auto,
        .foc_current_ki = codecs.Float32Auto,
        .foc_f_zv = codecs.Float32Auto,
        .foc_dt_us = codecs.Float32Auto,
        .foc_encoder_inverted = codecs.Boolean,
        .foc_encoder_offset = codecs.Float32Auto,
        .foc_encoder_ratio = codecs.Float32Auto,
        .foc_sensor_mode = FocSensorMode.Codec,
        .foc_pll_kp = codecs.Float32Auto,
        .foc_pll_ki = codecs.Float32Auto,
        .foc_motor_l = codecs.Float32Auto,
        .foc_motor_ld_lq_diff = codecs.Float32Auto,
        .foc_motor_r = codecs.Float32Auto,
        .foc_motor_flux_linkage = codecs.Float32Auto,
        .foc_observer_gain = codecs.Float32Auto,
        .foc_observer_gain_slow = codecs.Float32Auto,
        .foc_observer_offset = codecs.Float16(1_000),
        .foc_duty_dowmramp_kp = codecs.Float32Auto,
        .foc_duty_dowmramp_ki = codecs.Float32Auto,
        .foc_start_curr_dec = codecs.Float16(10_000),
        .foc_start_curr_dec_rpm = codecs.Float32Auto,
        .foc_openloop_rpm = codecs.Float32Auto,
        .foc_openloop_rpm_low = codecs.Float16(1_000),
        .foc_sl_openloop_hyst = codecs.Float16(100),
        .foc_sl_openloop_time_lock = codecs.Float16(100),
        .foc_sl_openloop_time_ramp = codecs.Float16(100),
        .foc_sl_openloop_time = codecs.Float16(100),
        .foc_sl_openloop_boost_q = codecs.Float16(100),
        .foc_sl_openloop_max_q = codecs.Float16(100),
        .foc_hall_table = codecs.Array(8, codecs.Int(u8)),
        .foc_hall_interp_erpm = codecs.Float32Auto,
        .foc_sl_erpm_start = codecs.Float32Auto,
        .foc_sl_erpm = codecs.Float32Auto,
        .foc_control_sample_mode = FocControlSampleMode.Codec,
        .foc_current_sample_mode = FocCurrentSampleMode.Codec,
        .foc_sat_comp_mode = SatCompMode.Codec,
        .foc_sat_comp = codecs.Float16(1_000),
        .foc_temp_comp = codecs.Boolean,
        .foc_temp_comp_base_temp = codecs.Float16(100),
        .foc_current_filter_const = codecs.Float16(10_000),
        .foc_cc_decoupling = FocCcDecouplingMode.Codec,
        .foc_observer_type = FocObserverType.Codec,
        .foc_hfi_amb_mode = FocHfiAmbMode.Codec,
        .foc_hfi_amb_current = codecs.Float16(10),
        .foc_hfi_amb_tres = codecs.Int(u8),
        .foc_hfi_voltage_start = codecs.Float16(10),
        .foc_hfi_voltage_run = codecs.Float16(10),
        .foc_hfi_voltage_max = codecs.Float16(10),
        .foc_hfi_gain = codecs.Float16(1_000),
        .foc_hfi_max_err = codecs.Float16(1_000),
        .foc_hfi_hyst = codecs.Float16(100),
        .foc_sl_erpm_hfi = codecs.Float32Auto,
        .foc_hfi_reset_erpm = codecs.Float32Auto,
        .foc_hfi_start_samples = codecs.Int(u16),
        .foc_hfi_obs_ovr_sec = codecs.Float32Auto,
        .foc_hfi_samples = FocHfiSamples.Codec,
        .foc_offsets_cal_mode = FocOffsetsCalMode.Codec,
        .foc_offsets_current = codecs.Array(3, codecs.Float32Auto),
        .foc_offsets_voltage = codecs.Array(3, codecs.Float16(10_000)),
        .foc_offsets_voltage_undriven = codecs.Array(3, codecs.Float16(10_000)),
        .foc_phase_filter_enable = codecs.Boolean,
        .foc_phase_filter_disable_fault = codecs.Boolean,
        .foc_phase_filter_max_erpm = codecs.Float32Auto,
        .foc_mtpa_mode = FocMtpaMode.Codec,
        .foc_fw_current_max = codecs.Float32Auto,
        .foc_fw_duty_start = codecs.Float16(10_000),
        .foc_fw_ramp_time = codecs.Float16(1_000),
        .foc_fw_q_current_factor = codecs.Float16(10_000),
        .foc_fw_backoff = codecs.Float16(1_000),
        .foc_speed_soure = FocSpeedSrc.Codec,
        .foc_short_ls_on_zero_duty = codecs.Boolean,
        .foc_overmod_factor = codecs.Float16(10_000),
        .foc_mag_vd_max = codecs.Float16(10_000),
        .sp_pid_loop_rate = PidRate.Codec,
        .s_pid_kp = codecs.Float32Auto,
        .s_pid_ki = codecs.Float32Auto,
        .s_pid_kd = codecs.Float32Auto,
        .s_pid_kd_filter = codecs.Float16(10_000),
        .s_pid_min_erpm = codecs.Float32Auto,
        .s_pid_allow_braking = codecs.Boolean,
        .s_pid_ramp_erpms_s = codecs.Float32Auto,
        .s_pid_speed_source = SPidSpeedSrc.Codec,
        .p_pid_kp = codecs.Float32Auto,
        .p_pid_ki = codecs.Float32Auto,
        .p_pid_kd = codecs.Float32Auto,
        .p_pid_kd_proc = codecs.Float32Auto,
        .p_pid_kd_filter = codecs.Float16(10_000),
        .p_pid_ang_div = codecs.Float32Auto,
        .p_pid_gain_dec_angle = codecs.Float16(10),
        .p_pid_offset = codecs.Float32Auto,
        .cc_startup_boost_duty = codecs.Float16(10_000),
        .cc_min_current = codecs.Float32Auto,
        .cc_gain = codecs.Float32Auto,
        .cc_ramp_step_max = codecs.Float16(10_000),
        .m_fault_stop_time_ms = codecs.Int(i32),
        .m_duty_ramp_step = codecs.Float16(10_000),
        .m_current_backoff_gain = codecs.Float32Auto,
        .m_encoder_counts = codecs.Int(u32),
        .m_encoder_sin_amp = codecs.Float16(1_000),
        .m_encoder_cos_amp = codecs.Float16(1_000),
        .m_encoder_sin_offset = codecs.Float16(1_000),
        .m_encoder_cos_offset = codecs.Float16(1_000),
        .m_encoder_sincos_filter_constant = codecs.Float16(1_000),
        .m_encoder_sincos_phase_correction = codecs.Float16(1_000),
        .m_sensor_port_mode = SensorPortMode.Codec,
        .m_invert_direction = codecs.Boolean,
        .m_drv8301_oc_mode = Drv8301OcMode.Codec,
        .m_drv8301_oc_adj = codecs.Int(u8),
        .m_bldc_f_sw_min = codecs.Float32Auto,
        .m_bldc_f_sw_max = codecs.Float32Auto,
        .m_dc_f_sw = codecs.Float32Auto,
        .m_ntc_motor_beta = codecs.Float32Auto,
        .m_out_aux_mode = OutAuxMode.Codec,
        .m_motor_temp_sens_type = TempSensorType.Codec,
        .m_ptc_motor_coeff = codecs.Float32Auto,
        .m_ntcx_ptcx_res = codecs.Float16(0.1),
        .m_ntcx_ptcx_temp_base = codecs.Float16(10),
        .m_hall_extra_samples = codecs.Int(u8),
        .m_batt_filter_const = codecs.Int(u8),
        .si_motor_poles = codecs.Int(u8),
        .si_gear_ratio = codecs.Float32Auto,
        .si_wheel_diameter = codecs.Float32Auto,
        .si_battery_type = BatteryType.Codec,
        .si_battery_cells = codecs.Int(u8),
        .si_battery_ah = codecs.Float32Auto,
        .si_motor_nl_current = codecs.Float32Auto,
        .bms = BmsConfig.Codec,
    });
};
