//! A model of the TPS546D24A for emulators and tests: the device as its PMBus, its EN/UVLO and
//! PGOOD pins, its input and its output see it.
//!
//! [`Tps546`] answers the bus through [`I2cTarget`], on the PMBus interface of
//! [`pmbus_adapter::model`]: PEC, the status registers, SMBALERT# and SMBALERT_MASK, CLEAR_FAULTS
//! and the communication faults. Behind it, the device's commands: the operating memory and the
//! user store of the NVM (STORE_USER_ALL, RESTORE_USER_ALL, NVM_CHECKSUM), the values detected
//! on the pins that PIN_DETECT_OVERRIDE selects ([`Straps`]), WRITE_PROTECT, the data each command
//! accepts, VOUT_MODE's relative and absolute formats and its exponent, the commands read only
//! while converting and the ones whose hardware only takes a new value while not converting.
//!
//! Time goes on with [`Tps546::advance`]: the start (TON_DELAY, then TON_RISE), the transitions
//! at VOUT_TRANSITION_RATE, the soft stop (TOFF_DELAY, then TOFF_FALL) or the immediate one, as
//! OPERATION, ON_OFF_CONFIG, the EN/UVLO pin and VIN_ON/VIN_OFF command; the output voltage from
//! VOUT_COMMAND or the margins, VOUT_TRIM, the VOUT_MIN/VOUT_MAX window and the range of the
//! internal divider VOUT_SCALE_LOOP selects; the faults (output overvoltage and undervoltage,
//! overcurrent, overtemperature, input overvoltage, TON_MAX) with their responses, delays, hiccup
//! periods and restart attempts; the warnings; SIMULATE_FAULT; PGOOD; the telemetry.
//!
//! The board sets what the device sees ([`Tps546::set_input_voltage`],
//! [`Tps546::set_load_current`], [`Tps546::set_temperature`], [`Tps546::set_control`]), reads
//! its output and pins ([`Tps546::output_voltage`], [`Tps546::power_good`],
//! [`Tps546::smbalert`]) and passes it what the bus sends to the Alert Response Address
//! ([`Tps546::alert_response`]). SLAVE_ADDRESS takes effect at once: the board reads the
//! device's address with [`Tps546::address`].
//!
//! What the model assumes where the datasheet gives no figure or disagrees with itself:
//!
//! - The output follows its reference exactly: its voltage is the DAC's reference divided by
//!   the internal divider, so the overvoltage and undervoltage comparators only trip through
//!   SIMULATE_FAULT, and a VOUT_SCALE_LOOP that differs from the divider moves the output away
//!   from VOUT_COMMAND while READ_VOUT still reads VOUT_COMMAND.
//! - The reference ramps linearly: from 0 V over TON_RISE (at least 0.5 ms), down to 0 V over
//!   TOFF_FALL (at least 0.5 ms), and between targets at VOUT_TRANSITION_RATE. An immediate stop,
//!   a fault shutdown and RESTORE_USER_ALL bring the output to 0 V at once.
//! - A restart after a hiccup period goes through TON_DELAY and TON_RISE. A restart attempt
//!   succeeds, and the attempts are counted from 0 again, once the output has regulated for
//!   TON_RISE after its rise.
//! - The delay of a delayed shutdown: 1, 3 or 7 switching cycles for an overcurrent, an output
//!   undervoltage and an input overvoltage (DELAY 0-1, 2-4, 5-7), at the switching frequency
//!   FREQUENCY_SWITCH selects; 10 ms times DELAY (10 ms for 0) for an overtemperature; DELAY
//!   milliseconds (1 ms for 0) for TON_MAX. The hiccup period is TON_RISE times DELAY (TON_RISE
//!   for 0).
//! - A fault's status bit is latched whenever its condition is present; its response acts while
//!   the converter is enabled. TON_MAX trips when the output is below 85 % of its target
//!   TON_MAX_FAULT_LIMIT after the end of TON_DELAY.
//! - The overcurrent limits are per device: in a stack (STACK_CONFIG), with PHASE at FFh, the
//!   load is shared equally and the limits written are divided by the number of phases.
//! - Turning the output on through OPERATION or the EN/UVLO pin, after it was commanded off,
//!   clears the status registers and a fault's latch-off. With PU set and neither CMD nor CP,
//!   the output is on whenever the input allows it.
//! - When OPERATION and the EN/UVLO pin turn the output off together, the stop is soft only if
//!   both ask for a soft stop.
//! - FIRST_TO_ALERT is latched whenever the device asserts SMBALERT#: the device is taken to be
//!   alone on the line. LOW_VIN never asserts SMBALERT#.
//! - The SMBALERT_MASK bits of the user store are all clear, but FIRST_TO_ALERT's, which reads
//!   1.
//! - READ_VIN and READ_IOUT use the smallest exponent their mantissa fits in, READ_TEMPERATURE_1
//!   exponent 0. The telemetry is the present value: the priorities and the averaging of
//!   TELEMETRY_CONFIG are not modelled, but a disabled channel reads 0000h. READ_IOUT is the
//!   current times IOUT_CAL_GAIN plus IOUT_CAL_OFFSET; the overcurrent limits compare the current
//!   itself.
//! - Data the datasheet gives no range for are accepted: VOUT_COMMAND, VOUT_TRIM, VOUT_MAX,
//!   VOUT_MIN, the margins, FREQUENCY_SWITCH, IOUT_CAL_OFFSET, MISC_OPTIONS, PIN_DETECT_OVERRIDE,
//!   COMPENSATION_CONFIG. VOUT_SCALE_LOOP is accepted above 0 and up to 1, IOUT_CAL_GAIN above 0
//!   and below 2. The output voltage limits are checked as ratios of VOUT_COMMAND: up to 140 %
//!   for VOUT_OV_FAULT_LIMIT, 116 % for VOUT_OV_WARN_LIMIT, down to 84 % for VOUT_UV_WARN_LIMIT
//!   and 60 % for VOUT_UV_FAULT_LIMIT. The output voltage commands written outside the window
//!   latch VOUT_MIN_MAX whether or not the converter is enabled; while it is, so does any change
//!   that leaves its target outside.
//! - A VOUT_MODE written while converting, a STACK_CONFIG written while converting and an
//!   INTERLEAVE written in a stack are refused as invalid data. A write to a read only command
//!   flags an invalid command, but to CAPABILITY invalid data. Writes to STATUS_PHASE are
//!   accepted and change nothing.
//! - The NVM rounds on restore: VIN_ON and VIN_OFF down to 0.25 V, VIN_OV_FAULT_LIMIT to the
//!   nearest 0.25 V, TON_DELAY, TOFF_DELAY and TON_MAX_FAULT_LIMIT to 0.5 ms, TON_RISE and
//!   TOFF_FALL to 0.25 ms, the overcurrent limits to 0.25 A, the temperature limits to 1 °C,
//!   IOUT_CAL_GAIN to 1/64 (at most 1 63/64), VOUT_TRIM to 0.244 mV within ±31.25 mV.
//!   NVM_CHECKSUM is a CRC-16 (polynomial 8005h) of the model's own image of the user store,
//!   offset so that the image of a new device reads E9E0h.
//! - IC_DEVICE_ID reads `54 49 54 6D 24 41`, where the datasheet's table gives `6B` for the
//!   fourth byte; IC_DEVICE_REV reads `40 00`. VIN_OV_FAULT_LIMIT powers up at 0015h, 21 V.
//! - The EN/UVLO pin starts high, the input at 12 V, the load at 0 A, the die at 25 °C.
//!
//! Not modelled: a stack's other devices and the back-channel, PHASE beyond its accepted values,
//! SYNC, INTERLEAVE and the compensation beyond their values, the thermal shutdown, the pre-biased
//! output and its overvoltage protection, the negative overcurrent, VDD5, the PGD/RESET_B pin as
//! RESET#, the NVM's time and clock stretching, WRITE_PROTECT for CLEAR_FAULTS, SMBALERT_MASK
//! and the status writes (which the interface carries out), the ADC's resolution, the fault
//! counter's mode.
//!
//! ```
//! use embedded_hal::i2c::I2c;
//! use i2c_target::Controller;
//! use tps546::model::Tps546;
//!
//! let mut device = Tps546::new();
//! device.set_control(false);
//! {
//!     let mut bus = Controller::new(0x24, &mut device);
//!     // ON_OFF_CONFIG: OPERATION alone turns the output on.
//!     bus.write(0x24, &[0x02, 0x18]).unwrap();
//!     // VOUT_COMMAND: 1.2 V with VOUT_MODE's exponent of -9.
//!     bus.write(0x24, &[0x21, 0x66, 0x02]).unwrap();
//!     // OPERATION: on.
//!     bus.write(0x24, &[0x01, 0x80]).unwrap();
//! }
//! // TON_DELAY is 0 ms, TON_RISE 3 ms.
//! device.advance(3_000_000);
//! assert!(device.power_good());
//! assert!((device.output_voltage() - 1.2).abs() < 0.002);
//! ```

use i2c_target::I2cTarget;
use pmbus_adapter::model::{
    Command, Data, Device, Format, Interface, Refused, Status, StatusRegister, Transfer, standard,
};

use crate::DEFAULT_ADDR;

const OPERATION: u8 = 0x01;
const ON_OFF_CONFIG: u8 = 0x02;
const PHASE: u8 = 0x04;
const WRITE_PROTECT: u8 = 0x10;
const STORE_USER_ALL: u8 = 0x15;
const RESTORE_USER_ALL: u8 = 0x16;
const CAPABILITY: u8 = 0x19;
const VOUT_MODE: u8 = 0x20;
const VOUT_COMMAND: u8 = 0x21;
const VOUT_TRIM: u8 = 0x22;
const VOUT_MAX: u8 = 0x24;
const VOUT_MARGIN_HIGH: u8 = 0x25;
const VOUT_MARGIN_LOW: u8 = 0x26;
const VOUT_TRANSITION_RATE: u8 = 0x27;
const VOUT_SCALE_LOOP: u8 = 0x29;
const VOUT_MIN: u8 = 0x2B;
const FREQUENCY_SWITCH: u8 = 0x33;
const VIN_ON: u8 = 0x35;
const VIN_OFF: u8 = 0x36;
const INTERLEAVE: u8 = 0x37;
const IOUT_CAL_GAIN: u8 = 0x38;
const IOUT_CAL_OFFSET: u8 = 0x39;
const VOUT_OV_FAULT_LIMIT: u8 = 0x40;
const VOUT_OV_FAULT_RESPONSE: u8 = 0x41;
const VOUT_OV_WARN_LIMIT: u8 = 0x42;
const VOUT_UV_WARN_LIMIT: u8 = 0x43;
const VOUT_UV_FAULT_LIMIT: u8 = 0x44;
const VOUT_UV_FAULT_RESPONSE: u8 = 0x45;
const IOUT_OC_FAULT_LIMIT: u8 = 0x46;
const IOUT_OC_FAULT_RESPONSE: u8 = 0x47;
const IOUT_OC_WARN_LIMIT: u8 = 0x4A;
const OT_FAULT_LIMIT: u8 = 0x4F;
const OT_FAULT_RESPONSE: u8 = 0x50;
const OT_WARN_LIMIT: u8 = 0x51;
const VIN_OV_FAULT_LIMIT: u8 = 0x55;
const VIN_OV_FAULT_RESPONSE: u8 = 0x56;
const VIN_UV_WARN_LIMIT: u8 = 0x58;
const TON_DELAY: u8 = 0x60;
const TON_RISE: u8 = 0x61;
const TON_MAX_FAULT_LIMIT: u8 = 0x62;
const TON_MAX_FAULT_RESPONSE: u8 = 0x63;
const TOFF_DELAY: u8 = 0x64;
const TOFF_FALL: u8 = 0x65;
const READ_VIN: u8 = 0x88;
const READ_VOUT: u8 = 0x8B;
const READ_IOUT: u8 = 0x8C;
const READ_TEMPERATURE_1: u8 = 0x8D;
const PMBUS_REVISION: u8 = 0x98;
const MFR_ID: u8 = 0x99;
const MFR_MODEL: u8 = 0x9A;
const MFR_REVISION: u8 = 0x9B;
const MFR_SERIAL: u8 = 0x9E;
const IC_DEVICE_ID: u8 = 0xAD;
const IC_DEVICE_REV: u8 = 0xAE;
const COMPENSATION_CONFIG: u8 = 0xB1;
const POWER_STAGE_CONFIG: u8 = 0xB5;
const TELEMETRY_CONFIG: u8 = 0xD0;
const READ_ALL: u8 = 0xDA;
const STATUS_ALL: u8 = 0xDB;
const STATUS_PHASE: u8 = 0xDC;
const SYNC_CONFIG: u8 = 0xE4;
const STACK_CONFIG: u8 = 0xEC;
const MISC_OPTIONS: u8 = 0xED;
const PIN_DETECT_OVERRIDE: u8 = 0xEE;
const SLAVE_ADDRESS: u8 = 0xEF;
const NVM_CHECKSUM: u8 = 0xF0;
const SIMULATE_FAULT: u8 = 0xF1;
const FUSION_ID0: u8 = 0xFC;
const FUSION_ID1: u8 = 0xFD;

/// The byte and word commands the user store keeps.
const NVM_CODES: [u8; 44] = [
    ON_OFF_CONFIG,
    WRITE_PROTECT,
    VOUT_MODE,
    VOUT_COMMAND,
    VOUT_TRIM,
    VOUT_MAX,
    VOUT_MARGIN_HIGH,
    VOUT_MARGIN_LOW,
    VOUT_TRANSITION_RATE,
    VOUT_SCALE_LOOP,
    VOUT_MIN,
    FREQUENCY_SWITCH,
    VIN_ON,
    VIN_OFF,
    INTERLEAVE,
    IOUT_CAL_GAIN,
    IOUT_CAL_OFFSET,
    VOUT_OV_FAULT_LIMIT,
    VOUT_OV_FAULT_RESPONSE,
    VOUT_OV_WARN_LIMIT,
    VOUT_UV_WARN_LIMIT,
    VOUT_UV_FAULT_LIMIT,
    VOUT_UV_FAULT_RESPONSE,
    IOUT_OC_FAULT_LIMIT,
    IOUT_OC_FAULT_RESPONSE,
    IOUT_OC_WARN_LIMIT,
    OT_FAULT_LIMIT,
    OT_FAULT_RESPONSE,
    OT_WARN_LIMIT,
    VIN_OV_FAULT_LIMIT,
    VIN_OV_FAULT_RESPONSE,
    VIN_UV_WARN_LIMIT,
    TON_DELAY,
    TON_RISE,
    TON_MAX_FAULT_LIMIT,
    TON_MAX_FAULT_RESPONSE,
    TOFF_DELAY,
    TOFF_FALL,
    POWER_STAGE_CONFIG,
    SYNC_CONFIG,
    STACK_CONFIG,
    MISC_OPTIONS,
    PIN_DETECT_OVERRIDE,
    SLAVE_ADDRESS,
];

/// The byte and word commands of a new device, and those outside the user store at power-up.
const POWER_UP: [(u8, u16); 47] = [
    (OPERATION, 0x04),
    (ON_OFF_CONFIG, 0x17),
    (PHASE, 0xFF),
    (WRITE_PROTECT, 0x00),
    (VOUT_MODE, 0x97),
    (VOUT_COMMAND, 0x019A),
    (VOUT_TRIM, 0x0000),
    (VOUT_MAX, 0x0C00),
    (VOUT_MARGIN_HIGH, 0x021A),
    (VOUT_MARGIN_LOW, 0x01E6),
    (VOUT_TRANSITION_RATE, 0xE010),
    (VOUT_SCALE_LOOP, 0xC840),
    (VOUT_MIN, 0x0100),
    (FREQUENCY_SWITCH, 0x01C2),
    (VIN_ON, 0xF00B),
    (VIN_OFF, 0xF00A),
    (INTERLEAVE, 0x0020),
    (IOUT_CAL_GAIN, 0xC880),
    (IOUT_CAL_OFFSET, 0xE000),
    (VOUT_OV_FAULT_LIMIT, 0x024D),
    (VOUT_OV_FAULT_RESPONSE, 0xBD),
    (VOUT_OV_WARN_LIMIT, 0x022E),
    (VOUT_UV_WARN_LIMIT, 0x01CC),
    (VOUT_UV_FAULT_LIMIT, 0x01B2),
    (VOUT_UV_FAULT_RESPONSE, 0xBE),
    (IOUT_OC_FAULT_LIMIT, 0xF0D0),
    (IOUT_OC_FAULT_RESPONSE, 0xFF),
    (IOUT_OC_WARN_LIMIT, 0xF0A0),
    (OT_FAULT_LIMIT, 0x0096),
    (OT_FAULT_RESPONSE, 0xBC),
    (OT_WARN_LIMIT, 0x007D),
    (VIN_OV_FAULT_LIMIT, 0x0015),
    (VIN_OV_FAULT_RESPONSE, 0x3C),
    (VIN_UV_WARN_LIMIT, 0xF00A),
    (TON_DELAY, 0xF800),
    (TON_RISE, 0xF00C),
    (TON_MAX_FAULT_LIMIT, 0xF800),
    (TON_MAX_FAULT_RESPONSE, 0x3B),
    (TOFF_DELAY, 0xF800),
    (TOFF_FALL, 0xF002),
    (POWER_STAGE_CONFIG, 0x70),
    (SYNC_CONFIG, 0xF0),
    (STACK_CONFIG, 0x0000),
    (MISC_OPTIONS, 0x0000),
    (PIN_DETECT_OVERRIDE, 0x1F2F),
    (SLAVE_ADDRESS, DEFAULT_ADDR as u16),
    (SIMULATE_FAULT, 0x0000),
];

const IC_DEVICE_ID_VALUE: [u8; 6] = [0x54, 0x49, 0x54, 0x6D, 0x24, 0x41];
const IC_DEVICE_REV_VALUE: [u8; 2] = [0x40, 0x00];
const FUSION_ID0_VALUE: u16 = 0x02D0;
const FUSION_ID1_VALUE: [u8; 6] = *b"TILOCK";
const CAPABILITY_VALUE: u8 = 0xD0;
const PMBUS_REVISION_VALUE: u8 = 0x33;
/// NVM_CHECKSUM of a new device.
const NEW_CHECKSUM: u16 = 0xE9E0;

// OPERATION.
const ON: u8 = 0x80;
const SOFT_OFF: u8 = 0x40;
// ON_OFF_CONFIG.
const PU: u8 = 0x10;
const CMD: u8 = 0x08;
const CP: u8 = 0x04;
const POLARITY: u8 = 0x02;
const DELAY: u8 = 0x01;
// MISC_OPTIONS.
const PEC_REQUIRED: u16 = 0x8000;
const RESET_CNT: u16 = 0x4000;
const RESET_FLT: u16 = 0x2000;
// PIN_DETECT_OVERRIDE.
const DETECT_VOUT: u16 = 1 << 0;
const DETECT_FREQ: u16 = 1 << 1;
const DETECT_IOUT_OC: u16 = 1 << 2;
const DETECT_TON_RISE: u16 = 1 << 3;
const DETECT_INTERLEAVE: u16 = 1 << 5;
const DETECT_ADDRESS: u16 = 1 << 8;
const DETECT_COMP: u16 = 1 << 9;
const DETECT_SYNC: u16 = 1 << 11;
const DETECT_STACK: u16 = 1 << 12;
// SIMULATE_FAULT.
const FAULT_PERSIST: u16 = 1 << 15;
const SIM_TEMP_OTF: u16 = 1 << 14;
const SIM_IOUT_OCF: u16 = 1 << 12;
const SIM_VIN_OFF: u16 = 1 << 11;
const SIM_VIN_OVF: u16 = 1 << 10;
const SIM_VOUT_UVF: u16 = 1 << 9;
const SIM_VOUT_OVF: u16 = 1 << 8;
const WARN_PERSIST: u16 = 1 << 7;
const SIM_IOUT_OCW: u16 = 1 << 4;
const SIM_VIN_UVW: u16 = 1 << 3;
const SIM_VOUT_UVW: u16 = 1 << 1;
const SIM_VOUT_OVW: u16 = 1 << 0;

// Status bits.
const VOUT_OVW: u8 = 0x40;
const VOUT_UVW: u8 = 0x20;
const VOUT_MIN_MAX: u8 = 0x08;
const IOUT_OCW: u8 = 0x20;
const VIN_UVW: u8 = 0x20;
const LOW_VIN: u8 = 0x08;
const OTW: u8 = 0x40;
const CML_IVC: u8 = 0x80;
const CML_IVD: u8 = 0x40;
const FIRST_TO_ALERT: u8 = 0x01;

/// The status registers below STATUS_WORD, their SMBALERT_MASK bits that can be written, and
/// those that always read 1.
const MASKS: [(StatusRegister, u8, u8); 7] = [
    (StatusRegister::Vout, 0xFC, 0x00),
    (StatusRegister::Iout, 0xB7, 0x00),
    (StatusRegister::Input, 0x08, 0x00),
    (StatusRegister::Temperature, 0xC0, 0x00),
    (StatusRegister::Cml, 0xF2, 0x00),
    (StatusRegister::Other, 0x00, 0x01),
    (StatusRegister::MfrSpecific, 0xCE, 0x00),
];

const NS_PER_MS: u64 = 1_000_000;
/// The reference DAC's range, but with the 0.125 divider.
const DAC_MAX: f32 = 0.7;
/// The reference DAC's range with the 0.125 divider.
const DAC_MAX_EIGHTH: f32 = 0.75;
/// The highest overcurrent limit of a device.
const OC_LIMIT_MAX: f32 = 62.0;

/// The values the device detects on its pins, which replace those of the user store at
/// power-up and at RESTORE_USER_ALL for the commands PIN_DETECT_OVERRIDE selects.
///
/// The output voltage values are in the format of the user store's VOUT_MODE. The default is
/// what the device reads at power-up from a new user store.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Straps {
    /// SLAVE_ADDRESS, from ADRSEL.
    pub address: u8,
    /// VOUT_COMMAND, from VSEL.
    pub vout_command: u16,
    /// VOUT_SCALE_LOOP, from VSEL.
    pub vout_scale_loop: u16,
    /// VOUT_MAX, from VSEL.
    pub vout_max: u16,
    /// VOUT_MIN, from VSEL.
    pub vout_min: u16,
    /// FREQUENCY_SWITCH, from MSEL1.
    pub frequency_switch: u16,
    /// IOUT_OC_FAULT_LIMIT.
    pub iout_oc_fault_limit: u16,
    /// IOUT_OC_WARN_LIMIT.
    pub iout_oc_warn_limit: u16,
    /// TON_RISE.
    pub ton_rise: u16,
    /// INTERLEAVE.
    pub interleave: u16,
    /// COMPENSATION_CONFIG.
    pub compensation: [u8; 5],
    /// SYNC_CONFIG, from ADRSEL.
    pub sync_config: u8,
    /// STACK_CONFIG, from MSEL2.
    pub stack_config: u16,
}

impl Default for Straps {
    fn default() -> Self {
        Self {
            address: DEFAULT_ADDR,
            vout_command: 0x019A,
            vout_scale_loop: 0xC840,
            vout_max: 0x0C00,
            vout_min: 0x0100,
            frequency_switch: 0x01C2,
            iout_oc_fault_limit: 0xF0D0,
            iout_oc_warn_limit: 0xF0A0,
            ton_rise: 0xF00C,
            interleave: 0x0020,
            compensation: COMPENSATION_DEFAULT,
            sync_config: 0xF0,
            stack_config: 0x0000,
        }
    }
}

const COMPENSATION_DEFAULT: [u8; 5] = [0x22, 0x18, 0xC2, 0x1D, 0x06];
const TELEMETRY_DEFAULT: [u8; 6] = [0x03, 0x03, 0x03, 0x03, 0x03, 0x00];

/// The commands' values: the operating memory, or the user store.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Memory {
    /// The byte and word commands, by code.
    words: [u16; 256],
    /// SMBALERT_MASK of STATUS_VOUT to STATUS_MFR_SPECIFIC.
    masks: [u8; 7],
    /// MFR_ID, MFR_MODEL, MFR_REVISION, MFR_SERIAL.
    mfr: [[u8; 3]; 4],
    compensation: [u8; 5],
    telemetry: [u8; 6],
}

impl Memory {
    fn new() -> Self {
        let mut words = [0; 256];
        for (code, value) in POWER_UP {
            words[usize::from(code)] = value;
        }
        let mut masks = [0; 7];
        for (mask, (_, _, fixed)) in masks.iter_mut().zip(MASKS) {
            *mask = fixed;
        }
        Self {
            words,
            masks,
            mfr: [[0; 3]; 4],
            compensation: COMPENSATION_DEFAULT,
            telemetry: TELEMETRY_DEFAULT,
        }
    }

    fn word(&self, code: u8) -> u16 {
        self.words[usize::from(code)]
    }

    fn byte(&self, code: u8) -> u8 {
        self.words[usize::from(code)] as u8
    }

    fn set(&mut self, code: u8, value: u16) {
        self.words[usize::from(code)] = value;
    }

    /// The CRC-16 of the user store's image.
    fn crc(&self) -> u16 {
        let mut crc = 0;
        for code in NVM_CODES {
            let [low, high] = self.word(code).to_le_bytes();
            crc = crc16(crc, low);
            if !is_byte(code) {
                crc = crc16(crc, high);
            }
        }
        let blocks = self.mfr.iter().flatten();
        let rest = self.masks.iter().chain(blocks);
        for &byte in rest.chain(&self.compensation).chain(&self.telemetry) {
            crc = crc16(crc, byte);
        }
        crc
    }
}

fn crc16(crc: u16, byte: u8) -> u16 {
    let mut crc = crc ^ (u16::from(byte) << 8);
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 {
            (crc << 1) ^ 0x8005
        } else {
            crc << 1
        };
    }
    crc
}

/// A byte command of the user store.
fn is_byte(code: u8) -> bool {
    matches!(
        code,
        ON_OFF_CONFIG
            | WRITE_PROTECT
            | VOUT_MODE
            | VOUT_OV_FAULT_RESPONSE
            | VOUT_UV_FAULT_RESPONSE
            | IOUT_OC_FAULT_RESPONSE
            | OT_FAULT_RESPONSE
            | VIN_OV_FAULT_RESPONSE
            | TON_MAX_FAULT_RESPONSE
            | POWER_STAGE_CONFIG
            | SYNC_CONFIG
            | SLAVE_ADDRESS
    )
}

/// 2 to the power `e`, for `e` in -126..=127.
fn pow2(e: i32) -> f32 {
    f32::from_bits(((127 + e) as u32) << 23)
}

fn round(x: f32) -> i32 {
    if x >= 0.0 {
        (x + 0.5) as i32
    } else {
        (x - 0.5) as i32
    }
}

fn floor(x: f32) -> i32 {
    let i = x as i32;
    if i as f32 > x { i - 1 } else { i }
}

fn ceil(x: f32) -> i32 {
    let i = x as i32;
    if (i as f32) < x { i + 1 } else { i }
}

/// A LINEAR11 value.
fn linear11(raw: u16) -> f32 {
    let exponent = i32::from((raw as i16) >> 11);
    let mantissa = i32::from(((raw << 5) as i16) >> 5);
    mantissa as f32 * pow2(exponent)
}

/// `value` in LINEAR11 with an exponent.
fn to_linear11(value: f32, exponent: i32) -> u16 {
    let mantissa = round(value * pow2(-exponent)).clamp(-1024, 1023);
    ((exponent as u16 & 0x1F) << 11) | (mantissa as u16 & 0x7FF)
}

/// `value` in LINEAR11 with the smallest exponent its mantissa fits in.
fn to_linear11_fit(value: f32) -> u16 {
    for exponent in -16..=15 {
        let mantissa = round(value * pow2(-exponent));
        if (-1024..=1023).contains(&mantissa) {
            if mantissa == 0 {
                return 0;
            }
            return to_linear11(value, exponent);
        }
    }
    to_linear11(value, 15)
}

/// VOUT_MODE's exponent.
fn vout_exponent(mode: u8) -> i32 {
    i32::from(((mode << 3) as i8) >> 3)
}

/// A ULINEAR16 output voltage value, in volts or as a ratio.
fn ulinear16(raw: u16, exponent: i32) -> f32 {
    f32::from(raw) * pow2(exponent)
}

fn to_ulinear16(value: f32, exponent: i32) -> u16 {
    round(value * pow2(-exponent)).clamp(0, 0xFFFF) as u16
}

/// A SLINEAR16 output voltage value, in volts.
fn slinear16(raw: u16, exponent: i32) -> f32 {
    f32::from(raw as i16) * pow2(exponent)
}

fn to_slinear16(value: f32, exponent: i32) -> u16 {
    round(value * pow2(-exponent)).clamp(-0x8000, 0x7FFF) as i16 as u16
}

/// What the output does.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Stage {
    /// Not converting.
    Off,
    /// TON_DELAY: enabled, not yet switching.
    Delay { left: u64 },
    /// TON_RISE: the reference ramps up to its target.
    Rise { elapsed: u64, length: u64 },
    /// Regulating.
    On,
    /// TOFF_DELAY: still regulating before the soft stop.
    OffDelay { left: u64 },
    /// TOFF_FALL: the reference ramps down to 0 V.
    Fall {
        elapsed: u64,
        length: u64,
        from: f32,
    },
    /// Shut down by a fault, waiting to restart; `cool` waits for the temperature to fall below
    /// the overtemperature hysteresis too.
    Hiccup { left: u64, cool: bool },
}

/// A fault with a programmable response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fault {
    VoutOv,
    VoutUv,
    IoutOc,
    Ot,
    VinOv,
    TonMax,
}

const FAULTS: [Fault; 6] = [
    Fault::VoutOv,
    Fault::VoutUv,
    Fault::IoutOc,
    Fault::Ot,
    Fault::VinOv,
    Fault::TonMax,
];

impl Fault {
    /// Its response command, status register and bit, and SIMULATE_FAULT bit.
    fn info(self) -> (u8, StatusRegister, u8, u16) {
        match self {
            Fault::VoutOv => (
                VOUT_OV_FAULT_RESPONSE,
                StatusRegister::Vout,
                0x80,
                SIM_VOUT_OVF,
            ),
            Fault::VoutUv => (
                VOUT_UV_FAULT_RESPONSE,
                StatusRegister::Vout,
                0x10,
                SIM_VOUT_UVF,
            ),
            Fault::IoutOc => (
                IOUT_OC_FAULT_RESPONSE,
                StatusRegister::Iout,
                0x80,
                SIM_IOUT_OCF,
            ),
            Fault::Ot => (
                OT_FAULT_RESPONSE,
                StatusRegister::Temperature,
                0x80,
                SIM_TEMP_OTF,
            ),
            Fault::VinOv => (
                VIN_OV_FAULT_RESPONSE,
                StatusRegister::Input,
                0x80,
                SIM_VIN_OVF,
            ),
            Fault::TonMax => (TON_MAX_FAULT_RESPONSE, StatusRegister::Vout, 0x04, 0),
        }
    }

    fn index(self) -> usize {
        self as usize
    }
}

/// What a fault's response does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    Ignore,
    /// Shut down once the condition has lasted this long.
    After(u64),
    Now,
    /// Shut down, and restart only once the temperature has fallen below the hysteresis.
    UntilCool,
}

/// The device behind the bus.
#[derive(Debug, Clone)]
struct Chip {
    status: Status,
    mem: Memory,
    user: Memory,
    straps: Straps,
    new_crc: u16,
    checksum: u16,
    address: u8,
    /// VOUT_COMMAND at power-up or RESTORE_USER_ALL.
    vboot: u16,
    /// STACK_CONFIG at power-up: INTERLEAVE is read only in a stack.
    stacked: bool,
    /// The internal divider VOUT_SCALE_LOOP selected when the hardware last took it.
    divider: f32,
    /// The switching frequency, in kHz, when the hardware last took FREQUENCY_SWITCH.
    frequency: u32,
    vin: f32,
    load: f32,
    temperature: f32,
    control: bool,
    stage: Stage,
    /// The output voltage.
    vout: f32,
    /// PVIN allows conversion: above VIN_ON, until below VIN_OFF.
    vin_ok: bool,
    /// PVIN has been above VIN_ON since power-up.
    vin_seen: bool,
    /// The output is commanded on.
    commanded: bool,
    /// Latched off by a fault.
    latched: bool,
    /// Restart attempts since the last successful start.
    attempts: u8,
    /// Time regulating since the rise.
    good: u64,
    /// Each fault's condition is present, and since when.
    present: [bool; 6],
    timers: [u64; 6],
    alerted: bool,
    now: u64,
}

impl Chip {
    fn new(straps: Straps) -> Self {
        let user = Memory::new();
        let new_crc = user.crc();
        let mut chip = Self {
            status: Status::new(),
            mem: user.clone(),
            user,
            straps,
            new_crc,
            checksum: NEW_CHECKSUM,
            address: DEFAULT_ADDR,
            vboot: 0,
            stacked: false,
            divider: 0.5,
            frequency: 450,
            vin: 12.0,
            load: 0.0,
            temperature: 25.0,
            control: true,
            stage: Stage::Off,
            vout: 0.0,
            vin_ok: false,
            vin_seen: false,
            commanded: false,
            latched: false,
            attempts: 0,
            good: 0,
            present: [false; 6],
            timers: [0; 6],
            alerted: false,
            now: 0,
        };
        chip.power_on_reset();
        chip
    }

    fn power_on_reset(&mut self) {
        self.mem = Memory::new();
        self.status = Status::new();
        self.load_user();
        self.stacked = self.mem.word(STACK_CONFIG) & 0x0F != 0;
        self.stage = Stage::Off;
        self.vout = 0.0;
        self.vin_ok = false;
        self.vin_seen = false;
        self.commanded = false;
        self.latched = false;
        self.attempts = 0;
        self.present = [false; 6];
        self.timers = [0; 6];
        self.alerted = false;
        self.update();
    }

    /// Copies the user store into the operating memory, then the values detected on the pins.
    fn load_user(&mut self) {
        let exponent = vout_exponent(self.user.byte(VOUT_MODE));
        for code in NVM_CODES {
            let value = nvm_round(code, self.user.word(code), exponent);
            self.mem.set(code, value);
        }
        self.mem.masks = self.user.masks;
        self.mem.mfr = self.user.mfr;
        self.mem.compensation = self.user.compensation;
        self.mem.telemetry = self.user.telemetry;
        let detect = self.mem.word(PIN_DETECT_OVERRIDE);
        let straps = self.straps.clone();
        if detect & DETECT_VOUT != 0 {
            self.mem.set(VOUT_COMMAND, straps.vout_command);
            self.mem.set(VOUT_SCALE_LOOP, straps.vout_scale_loop);
            self.mem.set(VOUT_MAX, straps.vout_max);
            self.mem.set(VOUT_MIN, straps.vout_min);
        }
        if detect & DETECT_FREQ != 0 {
            self.mem.set(FREQUENCY_SWITCH, straps.frequency_switch);
        }
        if detect & DETECT_IOUT_OC != 0 {
            self.mem
                .set(IOUT_OC_FAULT_LIMIT, straps.iout_oc_fault_limit);
            self.mem.set(IOUT_OC_WARN_LIMIT, straps.iout_oc_warn_limit);
        }
        if detect & DETECT_TON_RISE != 0 {
            self.mem.set(TON_RISE, straps.ton_rise);
        }
        if detect & DETECT_INTERLEAVE != 0 {
            self.mem.set(INTERLEAVE, straps.interleave);
        }
        if detect & DETECT_ADDRESS != 0 {
            self.mem.set(SLAVE_ADDRESS, u16::from(straps.address));
        }
        if detect & DETECT_COMP != 0 {
            self.mem.compensation = straps.compensation;
        }
        if detect & DETECT_SYNC != 0 {
            self.mem.set(SYNC_CONFIG, u16::from(straps.sync_config));
        }
        if detect & DETECT_STACK != 0 {
            self.mem.set(STACK_CONFIG, straps.stack_config);
        }
        for (i, (register, writable, fixed)) in MASKS.into_iter().enumerate() {
            let mask = (self.mem.masks[i] & writable) | fixed;
            self.mem.masks[i] = mask;
            self.status.set_mask(register, mask);
        }
        self.address = self.mem.byte(SLAVE_ADDRESS);
        self.vboot = self.mem.word(VOUT_COMMAND);
        self.take_hardware();
        self.checksum = self.user.crc() ^ self.new_crc ^ NEW_CHECKSUM;
    }

    /// The internal divider and the switching frequency take VOUT_SCALE_LOOP and
    /// FREQUENCY_SWITCH, which they do while not converting.
    fn take_hardware(&mut self) {
        self.divider = divider(self.scale_loop());
        self.frequency = effective_frequency(linear11(self.mem.word(FREQUENCY_SWITCH)));
    }

    fn store(&mut self) {
        for (i, (register, _, _)) in MASKS.into_iter().enumerate() {
            self.mem.masks[i] = self.status.mask(register);
        }
        for code in NVM_CODES {
            self.user.set(code, self.mem.word(code));
        }
        self.user.masks = self.mem.masks;
        self.user.mfr = self.mem.mfr;
        self.user.compensation = self.mem.compensation;
        self.user.telemetry = self.mem.telemetry;
        self.checksum = self.user.crc() ^ self.new_crc ^ NEW_CHECKSUM;
    }

    fn restore(&mut self) {
        self.shut_down();
        self.load_user();
    }

    fn ns(ms: f32) -> u64 {
        if ms <= 0.0 {
            0
        } else {
            (ms * NS_PER_MS as f32) as u64
        }
    }

    fn ms(&self, code: u8) -> f32 {
        linear11(self.mem.word(code))
    }

    fn ton_delay(&self) -> u64 {
        Self::ns(self.ms(TON_DELAY))
    }

    fn ton_rise(&self) -> u64 {
        Self::ns(self.ms(TON_RISE).max(0.5))
    }

    fn toff_delay(&self) -> u64 {
        Self::ns(self.ms(TOFF_DELAY))
    }

    fn toff_fall(&self) -> u64 {
        Self::ns(self.ms(TOFF_FALL).max(0.5))
    }

    fn ton_max(&self) -> u64 {
        Self::ns(self.ms(TON_MAX_FAULT_LIMIT))
    }

    fn mode(&self) -> (bool, i32) {
        let mode = self.mem.byte(VOUT_MODE);
        (mode & 0x80 != 0, vout_exponent(mode))
    }

    /// An absolute output voltage command, in volts.
    fn volts(&self, code: u8) -> f32 {
        let (_, exponent) = self.mode();
        if code == VOUT_TRIM {
            slinear16(self.mem.word(code), exponent)
        } else {
            ulinear16(self.mem.word(code), exponent)
        }
    }

    /// A margin or an output voltage limit, in volts.
    fn relative_volts(&self, code: u8) -> f32 {
        let (relative, exponent) = self.mode();
        let value = ulinear16(self.mem.word(code), exponent);
        if relative {
            value * self.volts(VOUT_COMMAND)
        } else {
            value
        }
    }

    fn scale_loop(&self) -> f32 {
        linear11(self.mem.word(VOUT_SCALE_LOOP))
    }

    /// OPERATION's margin: `Some(true)` high, `Some(false)` low, with whether the output
    /// voltage faults are ignored.
    fn margin(&self) -> (Option<bool>, bool) {
        match (self.mem.byte(OPERATION) >> 2) & 0x0F {
            0b0101 => (Some(false), true),
            0b0110 => (Some(false), false),
            0b1001 => (Some(true), true),
            0b1010 => (Some(true), false),
            _ => (None, false),
        }
    }

    /// The output voltage asked for, before the VOUT_MIN/VOUT_MAX window.
    fn requested(&self) -> f32 {
        let base = match self.margin().0 {
            Some(true) => self.relative_volts(VOUT_MARGIN_HIGH),
            Some(false) => self.relative_volts(VOUT_MARGIN_LOW),
            None => self.volts(VOUT_COMMAND),
        };
        base + self.volts(VOUT_TRIM)
    }

    fn outside_window(&self) -> bool {
        let requested = self.requested();
        requested > self.volts(VOUT_MAX) || requested < self.volts(VOUT_MIN)
    }

    /// The output voltage the reference aims at.
    fn target(&self) -> f32 {
        let requested = self.requested();
        let clamped = requested
            .min(self.volts(VOUT_MAX))
            .max(self.volts(VOUT_MIN));
        let dac_max = if self.divider <= 0.125 {
            DAC_MAX_EIGHTH
        } else {
            DAC_MAX
        };
        (clamped * self.scale_loop()).clamp(0.0, dac_max) / self.divider
    }

    fn phases(&self) -> f32 {
        f32::from(self.mem.word(STACK_CONFIG) & 0x0F) + 1.0
    }

    /// An overcurrent limit of one device, as the hardware has it.
    fn oc_limit(&self, code: u8) -> f32 {
        let mut limit = linear11(self.mem.word(code));
        if self.mem.byte(PHASE) == 0xFF {
            limit /= self.phases();
        }
        (ceil(limit / 2.0) as f32 * 2.0).clamp(8.0, OC_LIMIT_MAX)
    }

    fn vin_on(&self) -> f32 {
        floor(linear11(self.mem.word(VIN_ON)) * 4.0) as f32 / 4.0
    }

    fn vin_off(&self) -> f32 {
        floor(linear11(self.mem.word(VIN_OFF)) * 4.0) as f32 / 4.0
    }

    /// A temperature limit, `None` when disabled.
    fn temperature_limit(&self, code: u8) -> Option<f32> {
        let limit = linear11(self.mem.word(code));
        (limit < 255.0).then_some(limit)
    }

    /// The temperature below which an overtemperature fault is released.
    fn hysteresis(&self) -> f32 {
        let fault = self.temperature_limit(OT_FAULT_LIMIT).unwrap_or(255.0);
        match self.temperature_limit(OT_WARN_LIMIT) {
            Some(warn) if warn <= fault => warn,
            _ => fault - 20.0,
        }
    }

    /// The converter is enabled: from TON_DELAY to the end of TOFF_FALL.
    fn enabled(&self) -> bool {
        !matches!(self.stage, Stage::Off | Stage::Hiccup { .. })
    }

    /// The power stage switches.
    fn converting(&self) -> bool {
        matches!(
            self.stage,
            Stage::Rise { .. } | Stage::On | Stage::OffDelay { .. } | Stage::Fall { .. }
        )
    }

    fn regulating(&self) -> bool {
        matches!(self.stage, Stage::On | Stage::OffDelay { .. })
    }

    fn control_on(&self) -> bool {
        self.control == (self.mem.byte(ON_OFF_CONFIG) & POLARITY != 0)
    }

    fn commanded_on(&self) -> bool {
        let config = self.mem.byte(ON_OFF_CONFIG);
        if config & PU == 0 {
            return true;
        }
        let command = config & CMD == 0 || self.mem.byte(OPERATION) & ON != 0;
        let pin = config & CP == 0 || self.control_on();
        command && pin
    }

    /// The stop OPERATION and the EN/UVLO pin ask for is soft.
    fn soft_stop(&self) -> bool {
        let config = self.mem.byte(ON_OFF_CONFIG);
        let operation = self.mem.byte(OPERATION);
        let by_command = config & CMD != 0 && operation & ON == 0;
        let by_pin = config & CP != 0 && !self.control_on();
        (!by_command || operation & SOFT_OFF != 0) && (!by_pin || config & DELAY == 0)
    }

    fn simulated(&self, bit: u16) -> bool {
        self.mem.word(SIMULATE_FAULT) & bit != 0
    }

    /// A simulated fault or warning has had its response.
    fn simulation_done(&mut self, bit: u16) {
        let simulate = self.mem.word(SIMULATE_FAULT);
        let persist = if bit >= 1 << 8 {
            FAULT_PERSIST
        } else {
            WARN_PERSIST
        };
        if simulate & persist == 0 {
            self.mem.set(SIMULATE_FAULT, simulate & !bit);
        }
    }

    fn action(&self, fault: Fault) -> Action {
        let (code, ..) = fault.info();
        let response = self.mem.byte(code);
        let delay = u64::from(response & 0x07);
        let cycles = match delay {
            0 | 1 => 1,
            2..=4 => 3,
            _ => 7,
        };
        let pwm = cycles * 1_000_000 / u64::from(self.frequency.max(1));
        match (fault, response >> 6) {
            (Fault::VoutOv, 0) => Action::Ignore,
            (Fault::VoutOv, _) => Action::Now,
            (Fault::VoutUv | Fault::VinOv, 0) => Action::Ignore,
            (Fault::VoutUv | Fault::VinOv, 1) => Action::After(pwm),
            (Fault::VoutUv | Fault::VinOv, _) => Action::Now,
            (Fault::IoutOc, 0 | 1) => Action::Ignore,
            (Fault::IoutOc, 2) => Action::After(pwm),
            (Fault::IoutOc, _) => Action::Now,
            (Fault::Ot, 0) => Action::Ignore,
            (Fault::Ot, 1) => Action::After(10 * NS_PER_MS * delay.max(1)),
            (Fault::Ot, 2) => Action::Now,
            (Fault::Ot, _) => Action::UntilCool,
            (Fault::TonMax, 0) => Action::Ignore,
            (Fault::TonMax, 1) => Action::After(NS_PER_MS * delay.max(1)),
            (Fault::TonMax, _) => Action::Now,
        }
    }

    /// A fault's condition, `simulated` set when SIMULATE_FAULT makes it.
    fn condition(&self, fault: Fault) -> bool {
        let (.., sim) = fault.info();
        let enabled = self.enabled();
        match fault {
            Fault::VoutOv => self.simulated(sim),
            Fault::VoutUv => self.regulating() && self.simulated(sim),
            Fault::IoutOc => {
                self.converting()
                    && (self.simulated(sim)
                        || self.load / self.phases() > self.oc_limit(IOUT_OC_FAULT_LIMIT))
            }
            Fault::Ot => {
                (enabled && self.simulated(sim))
                    || self
                        .temperature_limit(OT_FAULT_LIMIT)
                        .is_some_and(|limit| self.temperature > limit)
            }
            Fault::VinOv => {
                (enabled && self.simulated(sim))
                    || self.vin > linear11(self.mem.word(VIN_OV_FAULT_LIMIT))
            }
            Fault::TonMax => match self.stage {
                Stage::Rise { elapsed, length } => {
                    let limit = self.ton_max();
                    limit > 0 && elapsed > limit && (elapsed as f32) < 0.85 * length as f32
                }
                _ => false,
            },
        }
    }

    /// Shuts the output down at once.
    fn shut_down(&mut self) {
        self.stage = Stage::Off;
        self.vout = 0.0;
        self.timers = [0; 6];
    }

    /// A fault's response shuts the output down.
    fn fault_shutdown(&mut self, fault: Fault, cool: bool) {
        self.shut_down();
        let (code, ..) = fault.info();
        let response = self.mem.byte(code);
        let retry = (response >> 3) & 0x07;
        if retry == 0 || (retry < 7 && self.attempts >= retry) {
            self.latched = true;
        } else {
            let left = u64::from((response & 0x07).max(1)) * self.ton_rise();
            self.stage = Stage::Hiccup { left, cool };
        }
    }

    /// Starts the turn-on sequence.
    fn start(&mut self) {
        self.stage = Stage::Delay {
            left: self.ton_delay(),
        };
    }

    /// Moves through the stages whose time is over, and those the commands and the input ask
    /// for.
    fn transitions(&mut self) {
        // The input.
        if self.simulated(SIM_VIN_OFF) {
            self.vin_ok = false;
        } else if self.vin >= self.vin_on() {
            self.vin_ok = true;
            self.vin_seen = true;
        } else if self.vin < self.vin_off() {
            self.vin_ok = false;
        }
        // OPERATION and the EN/UVLO pin.
        let commanded = self.commanded_on();
        if commanded != self.commanded {
            self.commanded = commanded;
            if commanded {
                self.latched = false;
                self.attempts = 0;
                self.status.clear_faults();
            } else {
                if self.mem.word(MISC_OPTIONS) & RESET_CNT != 0 {
                    self.mem.set(VOUT_COMMAND, self.vboot);
                }
                let soft = self.soft_stop();
                match self.stage {
                    Stage::Rise { .. } | Stage::On if soft => {
                        self.stage = Stage::OffDelay {
                            left: self.toff_delay(),
                        };
                    }
                    Stage::OffDelay { .. } | Stage::Fall { .. } if soft => {}
                    _ => self.shut_down(),
                }
            }
        }
        if !self.vin_ok && self.enabled() {
            self.shut_down();
        }
        if self.simulated(SIM_VIN_OFF) {
            self.simulation_done(SIM_VIN_OFF);
        }
        for _ in 0..8 {
            let target = self.target();
            match self.stage {
                Stage::Off if commanded && self.vin_ok && !self.latched => self.start(),
                Stage::Delay { left: 0 } => {
                    self.take_hardware();
                    self.stage = Stage::Rise {
                        elapsed: 0,
                        length: self.ton_rise(),
                    };
                }
                Stage::Rise { elapsed, length } if elapsed >= length => {
                    self.stage = Stage::On;
                    self.vout = target;
                    self.good = 0;
                }
                Stage::OffDelay { .. } if commanded => self.stage = Stage::On,
                Stage::OffDelay { left: 0 } => {
                    self.stage = Stage::Fall {
                        elapsed: 0,
                        length: self.toff_fall(),
                        from: self.vout,
                    };
                }
                Stage::Fall {
                    elapsed, length, ..
                } if elapsed >= length => self.shut_down(),
                Stage::Hiccup { left: 0, cool }
                    if !cool || self.temperature < self.hysteresis() =>
                {
                    self.attempts = self.attempts.saturating_add(1);
                    if self.mem.word(MISC_OPTIONS) & RESET_FLT != 0 {
                        self.mem.set(VOUT_COMMAND, self.vboot);
                    }
                    if commanded && self.vin_ok {
                        self.start();
                    } else {
                        self.stage = Stage::Off;
                    }
                }
                _ => break,
            }
        }
    }

    /// Latches the faults present and carries out their responses; true when one shut the
    /// output down.
    fn faults(&mut self) -> bool {
        let ignore_vout = self.margin().1;
        for fault in FAULTS {
            let i = fault.index();
            let present = self.condition(fault);
            self.present[i] = present;
            if !present {
                self.timers[i] = 0;
                continue;
            }
            let (_, register, bit, sim) = fault.info();
            if matches!(fault, Fault::VoutOv | Fault::VoutUv) && ignore_vout {
                continue;
            }
            self.status.latch(register, bit);
            let action = self.action(fault);
            let shut = match action {
                Action::Ignore => false,
                Action::After(delay) => self.timers[i] >= delay,
                Action::Now | Action::UntilCool => true,
            };
            let acts = !matches!(action, Action::Ignore) && self.enabled();
            if sim != 0 && self.simulated(sim) && (!acts || shut) {
                self.simulation_done(sim);
            }
            if acts && shut {
                self.fault_shutdown(fault, action == Action::UntilCool);
                return true;
            }
        }
        false
    }

    /// Latches the warnings present.
    fn warnings(&mut self) {
        let enabled = self.enabled();
        let ignore_vout = self.margin().1;
        let warnings = [
            (
                SIM_VOUT_OVW,
                StatusRegister::Vout,
                VOUT_OVW,
                !ignore_vout && enabled && self.simulated(SIM_VOUT_OVW),
            ),
            (
                SIM_VOUT_UVW,
                StatusRegister::Vout,
                VOUT_UVW,
                !ignore_vout && self.regulating() && self.simulated(SIM_VOUT_UVW),
            ),
            (
                SIM_IOUT_OCW,
                StatusRegister::Iout,
                IOUT_OCW,
                self.converting()
                    && (self.simulated(SIM_IOUT_OCW)
                        || self.load / self.phases() > self.oc_limit(IOUT_OC_WARN_LIMIT)),
            ),
            (
                SIM_VIN_UVW,
                StatusRegister::Input,
                VIN_UVW,
                (enabled && self.simulated(SIM_VIN_UVW))
                    || (self.vin_seen && self.vin < linear11(self.mem.word(VIN_UV_WARN_LIMIT))),
            ),
            (
                0,
                StatusRegister::Temperature,
                OTW,
                self.temperature_limit(OT_WARN_LIMIT)
                    .is_some_and(|limit| self.temperature > limit),
            ),
            (
                0,
                StatusRegister::Vout,
                VOUT_MIN_MAX,
                enabled && self.outside_window(),
            ),
        ];
        for (sim, register, bit, present) in warnings {
            if present {
                self.status.latch(register, bit);
                if sim != 0 && self.simulated(sim) {
                    self.simulation_done(sim);
                }
            }
        }
    }

    /// The live status bits and the pins.
    fn live(&mut self) {
        self.status.set_off(!self.converting());
        self.status.set_power_good_negated(!self.power_good());
        let input = StatusRegister::Input;
        if self.vin_ok {
            self.status.clear(input, LOW_VIN);
        } else {
            // LOW_VIN never asserts SMBALERT#.
            let mask = self.status.mask(input);
            self.status.set_mask(input, mask | LOW_VIN);
            self.status.latch(input, LOW_VIN);
            self.status.set_mask(input, mask);
        }
        let alert = self.status.alert();
        if alert && !self.alerted {
            self.status.latch(StatusRegister::Other, FIRST_TO_ALERT);
        }
        self.alerted = alert;
    }

    fn power_good(&self) -> bool {
        let simulated = self.simulated(SIM_VOUT_OVF | SIM_VOUT_UVF | SIM_VOUT_OVW | SIM_VOUT_UVW);
        self.regulating() && !simulated
    }

    /// Brings the state up to date with the commands, the inputs and the time.
    fn update(&mut self) {
        for _ in 0..8 {
            self.transitions();
            self.warnings();
            if !self.faults() {
                break;
            }
        }
        self.live();
    }

    /// The time to the next event, `None` when nothing happens until a command or an input
    /// changes.
    fn next_event(&self) -> Option<u64> {
        let mut next: Option<u64> = None;
        let mut at = |ns: u64| next = Some(next.map_or(ns, |n| n.min(ns)).max(1));
        match self.stage {
            Stage::Delay { left } | Stage::OffDelay { left } | Stage::Hiccup { left, .. }
                if left > 0 =>
            {
                at(left)
            }
            Stage::Rise { elapsed, length } => {
                at(length.saturating_sub(elapsed));
                let limit = self.ton_max();
                if limit > 0 && elapsed <= limit {
                    at(limit - elapsed + 1);
                }
            }
            Stage::Fall {
                elapsed, length, ..
            } => at(length.saturating_sub(elapsed)),
            _ => {}
        }
        if self.regulating() {
            let gap = (self.target() - self.vout).abs();
            if gap > 0.0 {
                at((gap / self.slew_rate()) as u64 + 1);
            }
        }
        if self.stage == Stage::On && self.attempts > 0 && self.good < self.ton_rise() {
            at(self.ton_rise() - self.good);
        }
        for fault in FAULTS {
            let i = fault.index();
            if let (true, Action::After(delay)) = (self.present[i], self.action(fault)) {
                if self.timers[i] < delay {
                    at(delay - self.timers[i]);
                }
            }
        }
        next
    }

    /// VOUT_TRANSITION_RATE, in volts a nanosecond.
    fn slew_rate(&self) -> f32 {
        linear11(self.mem.word(VOUT_TRANSITION_RATE)).max(0.001) * 1e-6
    }

    /// Lets `ns` go by without an event.
    fn step(&mut self, ns: u64) {
        let target = self.target();
        match &mut self.stage {
            Stage::Delay { left } | Stage::OffDelay { left } | Stage::Hiccup { left, .. } => {
                *left = left.saturating_sub(ns);
            }
            Stage::Rise { elapsed, length } => {
                *elapsed += ns;
                let done = if *length == 0 {
                    1.0
                } else {
                    (*elapsed as f32 / *length as f32).min(1.0)
                };
                self.vout = target * done;
            }
            Stage::Fall {
                elapsed,
                length,
                from,
            } => {
                *elapsed += ns;
                let done = (*elapsed as f32 / *length as f32).min(1.0);
                self.vout = *from * (1.0 - done);
            }
            Stage::On | Stage::Off => {}
        }
        if self.regulating() {
            let change = self.slew_rate() * ns as f32;
            self.vout = if self.vout < target {
                (self.vout + change).min(target)
            } else {
                (self.vout - change).max(target)
            };
        }
        if self.stage == Stage::On {
            self.good = self.good.saturating_add(ns);
            if self.good >= self.ton_rise() {
                self.attempts = 0;
            }
        }
        for i in 0..FAULTS.len() {
            if self.present[i] {
                self.timers[i] = self.timers[i].saturating_add(ns);
            }
        }
        self.now += ns;
    }

    fn advance(&mut self, ns: u64) {
        let mut left = ns;
        while left > 0 {
            let step = self.next_event().map_or(left, |next| next.min(left));
            self.step(step);
            left -= step;
            self.update();
        }
    }

    /// The current READ_IOUT gives.
    fn output_current(&self) -> f32 {
        if self.converting() { self.load } else { 0.0 }
    }

    /// A telemetry channel of TELEMETRY_CONFIG is disabled.
    fn disabled(&self, channel: usize) -> bool {
        self.mem.telemetry[channel] >> 6 == 3
    }

    fn read_vin(&self) -> u16 {
        if self.disabled(3) {
            0
        } else {
            to_linear11_fit(self.vin)
        }
    }

    fn read_vout(&self) -> u16 {
        if self.disabled(0) {
            return 0;
        }
        let (_, exponent) = self.mode();
        let scale = self.scale_loop();
        let sensed = if scale > 0.0 {
            self.vout * self.divider / scale
        } else {
            0.0
        };
        to_ulinear16(sensed, exponent)
    }

    fn read_iout(&self) -> u16 {
        if self.disabled(1) {
            return 0;
        }
        let gain = linear11(self.mem.word(IOUT_CAL_GAIN));
        let offset = linear11(self.mem.word(IOUT_CAL_OFFSET));
        to_linear11_fit(self.output_current() * gain + offset)
    }

    fn read_temperature(&self) -> u16 {
        to_linear11(self.temperature, 0)
    }

    fn status_phase(&self) -> u16 {
        let registers = [
            StatusRegister::Vout,
            StatusRegister::Iout,
            StatusRegister::Input,
            StatusRegister::Temperature,
            StatusRegister::Cml,
            StatusRegister::Other,
            StatusRegister::MfrSpecific,
        ];
        let fault = registers
            .into_iter()
            .any(|register| self.status.register(register) & !self.live_bits(register) != 0);
        u16::from(fault)
    }

    /// The bits of a status register that are not latched.
    fn live_bits(&self, register: StatusRegister) -> u8 {
        match register {
            StatusRegister::Input => LOW_VIN,
            StatusRegister::Other => FIRST_TO_ALERT,
            _ => 0,
        }
    }

    fn write_allowed(&self, code: u8) -> bool {
        match self.mem.byte(WRITE_PROTECT) {
            0x80 => matches!(code, WRITE_PROTECT | STORE_USER_ALL),
            0x40 => matches!(code, WRITE_PROTECT | OPERATION | STORE_USER_ALL),
            0x20 => matches!(
                code,
                WRITE_PROTECT | OPERATION | ON_OFF_CONFIG | STORE_USER_ALL | VOUT_COMMAND
            ),
            _ => true,
        }
    }

    /// An output voltage limit as a ratio of VOUT_COMMAND.
    fn ratio(&self, value: u16) -> Option<f32> {
        let (relative, exponent) = self.mode();
        let value = ulinear16(value, exponent);
        if relative {
            return Some(value);
        }
        let command = self.volts(VOUT_COMMAND);
        (command > 0.0).then(|| value / command)
    }

    /// The data a byte or word command accepts.
    fn valid(&self, code: u8, value: u16) -> bool {
        let byte = value as u8;
        let linear = linear11(value);
        let in_range = |low: f32, high: f32| (low..=high).contains(&linear);
        let ratio = |check: fn(f32) -> bool| self.ratio(value).is_none_or(check);
        match code {
            OPERATION => {
                byte & 0x03 == 0 && matches!((byte >> 2) & 0x0F, 0 | 1 | 2 | 5 | 6 | 9 | 10)
            }
            ON_OFF_CONFIG => byte & 0xE0 == 0,
            PHASE => byte == 0xFF || u16::from(byte) <= self.mem.word(STACK_CONFIG) & 0x0F,
            WRITE_PROTECT => matches!(byte, 0x00 | 0x20 | 0x40 | 0x80),
            VOUT_MODE => {
                let exponent = vout_exponent(byte);
                !self.enabled() && byte & 0x60 == 0 && (-12..=-4).contains(&exponent)
            }
            VOUT_TRANSITION_RATE => in_range(0.067, 15.933),
            VOUT_SCALE_LOOP => linear > 0.0 && linear <= 1.0,
            VIN_ON => in_range(2.5, 18.25),
            VIN_OFF => in_range(2.25, 18.25),
            INTERLEAVE => {
                let group = (value >> 4) & 0x0F;
                !self.stacked
                    && value & 0xF000 == 0
                    && (1..=4).contains(&group)
                    && value & 0x0F < group
            }
            IOUT_CAL_GAIN => linear > 0.0 && linear < 2.0,
            VOUT_OV_FAULT_LIMIT => ratio(|r| r <= 1.40),
            VOUT_OV_WARN_LIMIT => ratio(|r| r <= 1.16),
            VOUT_UV_WARN_LIMIT => ratio(|r| r >= 0.84),
            VOUT_UV_FAULT_LIMIT => ratio(|r| r >= 0.60),
            VOUT_OV_FAULT_RESPONSE
            | VOUT_UV_FAULT_RESPONSE
            | VIN_OV_FAULT_RESPONSE
            | TON_MAX_FAULT_RESPONSE => byte >> 6 != 3,
            IOUT_OC_FAULT_LIMIT | IOUT_OC_WARN_LIMIT => {
                let phases = if self.mem.byte(PHASE) == 0xFF {
                    self.phases()
                } else {
                    1.0
                };
                in_range(0.0, OC_LIMIT_MAX * phases)
            }
            OT_FAULT_LIMIT | OT_WARN_LIMIT => in_range(0.0, 160.0) || linear == 255.0,
            VIN_OV_FAULT_LIMIT => in_range(4.0, 20.0),
            VIN_UV_WARN_LIMIT => in_range(2.5, 15.5),
            TON_DELAY | TOFF_DELAY => in_range(0.0, 127.5),
            TON_RISE | TOFF_FALL => in_range(0.0, 31.75),
            TON_MAX_FAULT_LIMIT => in_range(0.0, 127.0),
            SYNC_CONFIG => byte & 0x1F == 0x10,
            STACK_CONFIG => !self.enabled() && value <= 3,
            SLAVE_ADDRESS => byte < 0x80 && !matches!(byte, 0x0C | 0x28 | 0x37 | 0x61),
            _ => true,
        }
    }

    /// Writes a byte or word command.
    fn write_value(&mut self, code: u8, value: u16) -> Result<(), Refused> {
        if !self.valid(code, value) {
            return Err(Refused);
        }
        match code {
            STATUS_PHASE | FUSION_ID0 => return Ok(()),
            VOUT_MODE => self.change_mode(value as u8),
            _ => self.mem.set(code, value),
        }
        match code {
            VOUT_SCALE_LOOP | FREQUENCY_SWITCH if !self.converting() => self.take_hardware(),
            SLAVE_ADDRESS => self.address = value as u8,
            VOUT_COMMAND | VOUT_TRIM => self.check_window(),
            VOUT_MARGIN_HIGH | VOUT_MARGIN_LOW if self.margin().0.is_some() => {
                self.check_window();
            }
            _ => {}
        }
        Ok(())
    }

    fn check_window(&mut self) {
        if self.outside_window() {
            self.status.latch(StatusRegister::Vout, VOUT_MIN_MAX);
        }
    }

    /// Writes VOUT_MODE, converting the output voltage commands to its format.
    fn change_mode(&mut self, mode: u8) {
        let (was_relative, was) = self.mode();
        let relative = mode & 0x80 != 0;
        let exponent = vout_exponent(mode);
        let command = self.volts(VOUT_COMMAND);
        for code in [VOUT_COMMAND, VOUT_MAX, VOUT_MIN] {
            let volts = ulinear16(self.mem.word(code), was);
            self.mem.set(code, to_ulinear16(volts, exponent));
        }
        let trim = slinear16(self.mem.word(VOUT_TRIM), was);
        self.mem.set(VOUT_TRIM, to_slinear16(trim, exponent));
        for code in [
            VOUT_MARGIN_HIGH,
            VOUT_MARGIN_LOW,
            VOUT_OV_FAULT_LIMIT,
            VOUT_OV_WARN_LIMIT,
            VOUT_UV_WARN_LIMIT,
            VOUT_UV_FAULT_LIMIT,
        ] {
            let mut value = ulinear16(self.mem.word(code), was);
            if was_relative && !relative {
                value *= command;
            } else if !was_relative && relative && command > 0.0 {
                value /= command;
            }
            self.mem.set(code, to_ulinear16(value, exponent));
        }
        self.mem.set(VOUT_MODE, u16::from(mode));
    }

    fn mfr_index(code: u8) -> usize {
        match code {
            MFR_ID => 0,
            MFR_MODEL => 1,
            MFR_REVISION => 2,
            _ => 3,
        }
    }
}

/// The internal divider a VOUT_SCALE_LOOP selects.
fn divider(scale_loop: f32) -> f32 {
    if scale_loop <= 0.125 {
        0.125
    } else if scale_loop <= 0.25 {
        0.25
    } else if scale_loop <= 0.5 {
        0.5
    } else {
        1.0
    }
}

/// The switching frequency, in kHz, a FREQUENCY_SWITCH selects.
fn effective_frequency(khz: f32) -> u32 {
    const STEPS: [(f32, u32); 11] = [
        (251.0, 225),
        (301.0, 275),
        (351.0, 325),
        (411.0, 375),
        (501.0, 450),
        (601.0, 550),
        (701.0, 650),
        (821.0, 750),
        (1001.0, 900),
        (1201.0, 1100),
        (1401.0, 1300),
    ];
    STEPS
        .into_iter()
        .find(|&(below, _)| khz < below)
        .map_or(1500, |(_, effective)| effective)
}

/// A value of the user store as the NVM gives it back.
fn nvm_round(code: u8, raw: u16, vout_exponent: i32) -> u16 {
    let value = linear11(raw);
    let nearest = |step: f32| round(value / step) as f32 * step;
    match code {
        VIN_ON | VIN_OFF => to_linear11(floor(value * 4.0) as f32 / 4.0, -2),
        VIN_OV_FAULT_LIMIT => to_linear11(nearest(0.25), -2),
        TON_DELAY | TOFF_DELAY | TON_MAX_FAULT_LIMIT => to_linear11(nearest(0.5), -1),
        TON_RISE | TOFF_FALL => to_linear11(nearest(0.25), -2),
        IOUT_OC_FAULT_LIMIT | IOUT_OC_WARN_LIMIT => to_linear11(nearest(0.25), -2),
        OT_FAULT_LIMIT | OT_WARN_LIMIT => to_linear11(nearest(1.0), 0),
        IOUT_CAL_GAIN => to_linear11(nearest(1.0 / 64.0).min(127.0 / 64.0), -7),
        VOUT_TRIM => {
            let volts = slinear16(raw, vout_exponent);
            let step = pow2(-12);
            let trim = round(volts / step).clamp(-128, 127) as f32 * step;
            to_slinear16(trim, vout_exponent)
        }
        _ => raw,
    }
}

impl Device for Chip {
    fn command(&self, code: u8) -> Option<Command> {
        let custom = |read: Option<Transfer>, write: Option<Transfer>| {
            Some(Command {
                read,
                write,
                format: Format::NotNumeric,
            })
        };
        use Transfer::{Block, Byte, Word};
        match code {
            0x01..=0x04
            | 0x10
            | 0x15
            | 0x16
            | 0x19
            | 0x1B
            | 0x20..=0x22
            | 0x24..=0x27
            | 0x29
            | 0x2B
            | 0x33
            | 0x35..=0x39
            | 0x40..=0x47
            | 0x4A
            | 0x4F..=0x51
            | 0x55
            | 0x56
            | 0x58
            | 0x60..=0x65
            | 0x78..=0x80
            | 0x88
            | 0x8B..=0x8D
            | 0x98..=0x9B
            | 0x9E
            | 0xAD
            | 0xAE
            | 0xB1
            | 0xB5 => standard(code),
            TELEMETRY_CONFIG | FUSION_ID1 => custom(Some(Block), Some(Block)),
            READ_ALL | STATUS_ALL => custom(Some(Block), None),
            STATUS_PHASE | STACK_CONFIG | MISC_OPTIONS | PIN_DETECT_OVERRIDE | SIMULATE_FAULT
            | FUSION_ID0 => custom(Some(Word), Some(Word)),
            SYNC_CONFIG | SLAVE_ADDRESS => custom(Some(Byte), Some(Byte)),
            NVM_CHECKSUM => custom(Some(Word), None),
            _ => None,
        }
    }

    fn status(&mut self) -> &mut Status {
        &mut self.status
    }

    fn read(&mut self, code: u8, _args: &[u8], data: &mut Data) -> Result<(), Refused> {
        match code {
            CAPABILITY => data.push(CAPABILITY_VALUE),
            PMBUS_REVISION => data.push(PMBUS_REVISION_VALUE),
            READ_VIN => data.word(self.read_vin()),
            READ_VOUT => data.word(self.read_vout()),
            READ_IOUT => data.word(self.read_iout()),
            READ_TEMPERATURE_1 => data.word(self.read_temperature()),
            MFR_ID | MFR_MODEL | MFR_REVISION | MFR_SERIAL => {
                data.extend(&self.mem.mfr[Self::mfr_index(code)]);
            }
            IC_DEVICE_ID => data.extend(&IC_DEVICE_ID_VALUE),
            IC_DEVICE_REV => data.extend(&IC_DEVICE_REV_VALUE),
            COMPENSATION_CONFIG => data.extend(&self.mem.compensation),
            POWER_STAGE_CONFIG => data.push(self.mem.byte(code)),
            TELEMETRY_CONFIG => data.extend(&self.mem.telemetry),
            READ_ALL => {
                for word in [
                    self.status.word(),
                    self.read_vout(),
                    self.read_iout(),
                    self.read_temperature(),
                    self.read_vin(),
                    0,
                    0,
                ] {
                    data.word(word);
                }
            }
            STATUS_ALL => {
                for register in [
                    StatusRegister::Vout,
                    StatusRegister::Iout,
                    StatusRegister::Input,
                    StatusRegister::Temperature,
                    StatusRegister::Cml,
                    StatusRegister::Other,
                    StatusRegister::MfrSpecific,
                ] {
                    data.push(self.status.register(register));
                }
            }
            STATUS_PHASE => data.word(self.status_phase()),
            NVM_CHECKSUM => data.word(self.checksum),
            FUSION_ID0 => data.word(FUSION_ID0_VALUE),
            FUSION_ID1 => data.extend(&FUSION_ID1_VALUE),
            _ => match self.command(code).and_then(|command| command.read) {
                Some(Transfer::Byte) => data.push(self.mem.byte(code)),
                Some(Transfer::Word) => data.word(self.mem.word(code)),
                _ => return Err(Refused),
            },
        }
        Ok(())
    }

    fn write(&mut self, code: u8, data: &[u8]) -> Result<(), Refused> {
        if !self.write_allowed(code) {
            return Err(Refused);
        }
        match code {
            STORE_USER_ALL => self.store(),
            RESTORE_USER_ALL => self.restore(),
            MFR_ID | MFR_MODEL | MFR_REVISION | MFR_SERIAL => {
                let bytes: [u8; 3] = data.try_into().map_err(|_| Refused)?;
                self.mem.mfr[Self::mfr_index(code)] = bytes;
            }
            COMPENSATION_CONFIG => {
                self.mem.compensation = data.try_into().map_err(|_| Refused)?;
            }
            POWER_STAGE_CONFIG => {
                let &[value] = data else {
                    return Err(Refused);
                };
                if !(3..=10).contains(&(value >> 4)) || value & 0x0F != 0 {
                    return Err(Refused);
                }
                self.mem.set(code, u16::from(value));
            }
            TELEMETRY_CONFIG => {
                let bytes: [u8; 6] = data.try_into().map_err(|_| Refused)?;
                let channels = &bytes[..4];
                if channels.iter().any(|&b| b & 0x07 > 5) || bytes[2] >> 6 == 3 {
                    return Err(Refused);
                }
                for (i, &b) in channels.iter().enumerate() {
                    self.mem.telemetry[i] = b & 0xC7;
                }
            }
            FUSION_ID1 => {}
            _ => {
                let value = match *data {
                    [byte] => u16::from(byte),
                    [low, high] => u16::from_le_bytes([low, high]),
                    _ => return Err(Refused),
                };
                self.write_value(code, value)?;
            }
        }
        Ok(())
    }

    fn cleared(&mut self) {
        self.update();
    }

    fn requires_pec(&self) -> bool {
        self.mem.word(MISC_OPTIONS) & PEC_REQUIRED != 0
    }
}

/// A TPS546D24A: its PMBus, its pins, its input and its output.
#[derive(Debug, Clone)]
pub struct Tps546 {
    interface: Interface,
    chip: Chip,
    /// The command code of the write in progress.
    code: Option<u8>,
    /// The write in progress has sent data after its command code.
    data: bool,
}

impl Default for Tps546 {
    fn default() -> Self {
        Self::new()
    }
}

impl Tps546 {
    /// A new device, its pins at their [`Straps::default`] values, just powered up.
    pub fn new() -> Self {
        Self::with_straps(Straps::default())
    }

    /// A new device with the values its pins give, just powered up.
    pub fn with_straps(straps: Straps) -> Self {
        let chip = Chip::new(straps);
        Self {
            interface: Interface::new(chip.address),
            chip,
            code: None,
            data: false,
        }
    }

    /// The device's bias is removed and applied again: the user store and the pins are read
    /// again, the status cleared, the output off until it starts again.
    pub fn power_on_reset(&mut self) {
        self.chip.power_on_reset();
        self.interface = Interface::new(self.chip.address);
        self.code = None;
        self.data = false;
    }

    /// The device's 7-bit address.
    pub fn address(&self) -> u8 {
        self.chip.address
    }

    /// The time the device has been running, in nanoseconds.
    pub fn now(&self) -> u64 {
        self.chip.now
    }

    /// Sets the input voltage on PVIN, in volts.
    pub fn set_input_voltage(&mut self, volts: f32) {
        self.chip.vin = volts;
        self.chip.update();
    }

    /// The input voltage on PVIN, in volts.
    pub fn input_voltage(&self) -> f32 {
        self.chip.vin
    }

    /// Sets the current the load draws from the output while the device converts, in amperes.
    pub fn set_load_current(&mut self, amperes: f32) {
        self.chip.load = amperes;
        self.chip.update();
    }

    /// Sets the die temperature, in °C.
    pub fn set_temperature(&mut self, celsius: f32) {
        self.chip.temperature = celsius;
        self.chip.update();
    }

    /// Drives the EN/UVLO pin high or low.
    pub fn set_control(&mut self, high: bool) {
        self.chip.control = high;
        self.chip.update();
    }

    /// The output voltage, in volts.
    pub fn output_voltage(&self) -> f32 {
        self.chip.vout
    }

    /// The current the output delivers, in amperes.
    pub fn output_current(&self) -> f32 {
        self.chip.output_current()
    }

    /// The power stage switches: from the start of TON_RISE to the end of TOFF_FALL.
    pub fn converting(&self) -> bool {
        self.chip.converting()
    }

    /// PGOOD is released: the output regulates within its window.
    pub fn power_good(&self) -> bool {
        self.chip.power_good()
    }

    /// SMBALERT# is asserted.
    pub fn smbalert(&self) -> bool {
        self.chip.status.alert()
    }

    /// The controller read the SMBus Alert Response Address: the device's address, with the
    /// R/W bit clear, while it asserts SMBALERT#, which it then releases.
    pub fn alert_response(&mut self) -> Option<u8> {
        let response = self.interface.alert_response(&mut self.chip);
        self.chip.update();
        response
    }

    /// STATUS_WORD.
    pub fn status_word(&self) -> u16 {
        self.chip.status.word()
    }

    /// Lets `ns` nanoseconds go by.
    pub fn advance(&mut self, ns: u64) {
        self.chip.advance(ns);
    }

    /// Fixes the SMBALERT_MASK bits that cannot be written.
    fn fix_masks(&mut self) {
        let status = &mut self.chip.status;
        for (register, writable, fixed) in MASKS {
            let mask = (status.mask(register) & writable) | fixed;
            status.set_mask(register, mask);
        }
    }
}

impl I2cTarget for Tps546 {
    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.code = None;
            self.data = false;
        }
        self.interface.start(&mut self.chip, read)
    }

    fn write(&mut self, byte: u8) -> bool {
        // Data to a read only command flag an invalid command, but to CAPABILITY.
        let read_only = match self.code {
            None => {
                self.code = Some(byte);
                false
            }
            Some(code) => {
                let first = !self.data;
                self.data = true;
                first
                    && code != CAPABILITY
                    && self
                        .chip
                        .command(code)
                        .is_some_and(|command| command.write.is_none())
            }
        };
        let cml = self.chip.status.register(StatusRegister::Cml);
        let ack = self.interface.write(&mut self.chip, byte);
        if read_only && !ack {
            if cml & CML_IVD == 0 {
                self.chip.status.clear(StatusRegister::Cml, CML_IVD);
            }
            self.chip.status.latch(StatusRegister::Cml, CML_IVC);
        }
        ack
    }

    fn read(&mut self, ack: bool) -> u8 {
        self.interface.read(&mut self.chip, ack)
    }

    fn stop(&mut self) {
        self.interface.stop(&mut self.chip);
        self.code = None;
        self.data = false;
        if self.chip.address != self.interface.address() {
            self.interface = Interface::new(self.chip.address);
        }
        self.fix_masks();
        self.chip.update();
    }
}

#[cfg(test)]
mod tests;
