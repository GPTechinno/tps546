extern crate std;

use super::*;
use embedded_hal::i2c::I2c;
use i2c_target::Controller;
use pmbus_adapter::model::pec;
use std::vec::Vec;

const ADDRESS: u8 = 0x24;

const CML_PEC: u8 = 0x20;
const IOUT_OCF: u8 = 0x80;
const VOUT_OVF: u8 = 0x80;
const OTF: u8 = 0x80;
const TON_MAX_FAULT: u8 = 0x04;

type Bus = Controller<Tps546>;

fn bus() -> Bus {
    Controller::new(ADDRESS, Tps546::new())
}

/// A LINEAR11 value with an exponent.
fn l11(value: f32, exponent: i32) -> u16 {
    to_linear11(value, exponent)
}

fn send(bus: &mut Bus, code: u8) {
    bus.write(ADDRESS, &[code]).unwrap();
}

fn write_byte(bus: &mut Bus, code: u8, value: u8) {
    bus.write(ADDRESS, &[code, value]).unwrap();
}

fn write_word(bus: &mut Bus, code: u8, value: u16) {
    let [low, high] = value.to_le_bytes();
    bus.write(ADDRESS, &[code, low, high]).unwrap();
}

fn write_block(bus: &mut Bus, code: u8, data: &[u8]) {
    let mut bytes = std::vec![code, data.len() as u8];
    bytes.extend_from_slice(data);
    bus.write(ADDRESS, &bytes).unwrap();
}

fn read_byte(bus: &mut Bus, code: u8) -> u8 {
    let mut byte = [0];
    bus.write_read(ADDRESS, &[code], &mut byte).unwrap();
    byte[0]
}

fn read_word(bus: &mut Bus, code: u8) -> u16 {
    let mut word = [0; 2];
    bus.write_read(ADDRESS, &[code], &mut word).unwrap();
    u16::from_le_bytes(word)
}

fn read_block(bus: &mut Bus, code: u8) -> Vec<u8> {
    let mut bytes = [0; 34];
    bus.write_read(ADDRESS, &[code], &mut bytes).unwrap();
    let count = usize::from(bytes[0]);
    bytes[1..1 + count].to_vec()
}

fn smbalert_mask(bus: &mut Bus, status: u8) -> u8 {
    let mut bytes = [0; 2];
    bus.write_read(ADDRESS, &[0x1B, 1, status], &mut bytes)
        .unwrap();
    assert_eq!(bytes[0], 1);
    bytes[1]
}

fn cml(bus: &mut Bus) -> u8 {
    read_byte(bus, 0x7E)
}

fn device(bus: &mut Bus) -> &mut Tps546 {
    bus.target_mut()
}

fn assert_volts(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() < 0.002,
        "{actual} V, expected {expected} V"
    );
}

/// The output on and regulating at its power-up 0.8 V.
fn regulating() -> Bus {
    let mut bus = bus();
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
    bus
}

#[test]
fn powers_up_with_the_datasheet_values() {
    let mut bus = bus();
    assert_eq!(read_byte(&mut bus, OPERATION), 0x04);
    assert_eq!(read_byte(&mut bus, ON_OFF_CONFIG), 0x17);
    assert_eq!(read_byte(&mut bus, PHASE), 0xFF);
    assert_eq!(read_byte(&mut bus, CAPABILITY), 0xD0);
    assert_eq!(read_byte(&mut bus, VOUT_MODE), 0x97);
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x019A);
    assert_eq!(read_word(&mut bus, VOUT_MAX), 0x0C00);
    assert_eq!(read_word(&mut bus, VOUT_SCALE_LOOP), 0xC840);
    assert_eq!(read_word(&mut bus, FREQUENCY_SWITCH), 0x01C2);
    assert_eq!(read_word(&mut bus, IOUT_OC_FAULT_LIMIT), 0xF0D0);
    assert_eq!(read_word(&mut bus, OT_FAULT_LIMIT), 0x0096);
    assert_eq!(read_word(&mut bus, TON_RISE), 0xF00C);
    assert_eq!(read_byte(&mut bus, PMBUS_REVISION), 0x33);
    assert_eq!(read_block(&mut bus, MFR_ID), [0, 0, 0]);
    assert_eq!(read_block(&mut bus, IC_DEVICE_ID), IC_DEVICE_ID_VALUE);
    assert_eq!(read_block(&mut bus, IC_DEVICE_REV), IC_DEVICE_REV_VALUE);
    assert_eq!(
        read_block(&mut bus, COMPENSATION_CONFIG),
        COMPENSATION_DEFAULT
    );
    assert_eq!(read_block(&mut bus, POWER_STAGE_CONFIG), [0x70]);
    assert_eq!(read_block(&mut bus, TELEMETRY_CONFIG), TELEMETRY_DEFAULT);
    assert_eq!(read_byte(&mut bus, SYNC_CONFIG), 0xF0);
    assert_eq!(read_word(&mut bus, STACK_CONFIG), 0x0000);
    assert_eq!(read_word(&mut bus, PIN_DETECT_OVERRIDE), 0x1F2F);
    assert_eq!(read_byte(&mut bus, SLAVE_ADDRESS), ADDRESS);
    assert_eq!(read_word(&mut bus, NVM_CHECKSUM), 0xE9E0);
    assert_eq!(read_word(&mut bus, FUSION_ID0), 0x02D0);
    assert_eq!(read_block(&mut bus, FUSION_ID1), *b"TILOCK");
    assert_eq!(smbalert_mask(&mut bus, 0x7A), 0x00);
    assert_eq!(smbalert_mask(&mut bus, 0x7F), 0x01);
    assert_eq!(cml(&mut bus), 0);
    assert!(!device(&mut bus).smbalert());
}

#[test]
fn starts_at_power_up() {
    let mut bus = bus();
    assert!(device(&mut bus).converting());
    assert!(!device(&mut bus).power_good());
    // PG_STATUS# while rising.
    assert_eq!(read_word(&mut bus, 0x79), 0x0800);
    device(&mut bus).advance(1_500_000);
    assert_volts(device(&mut bus).output_voltage(), 0.4);
    device(&mut bus).advance(1_500_000);
    assert!(device(&mut bus).power_good());
    assert_volts(device(&mut bus).output_voltage(), 0.8);
    assert_eq!(read_word(&mut bus, READ_VOUT), 0x019A);
    assert_eq!(read_word(&mut bus, 0x79), 0x0000);
}

#[test]
fn the_enable_pin_turns_the_output_off_at_once() {
    let mut bus = regulating();
    device(&mut bus).set_control(false);
    assert!(!device(&mut bus).converting());
    assert_eq!(device(&mut bus).output_voltage(), 0.0);
    // OFF and PG_STATUS#.
    assert_eq!(read_word(&mut bus, 0x79), 0x0840);
    device(&mut bus).set_control(true);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn operation_turns_the_output_on_and_off() {
    let mut bus = regulating();
    // OPERATION alone.
    write_byte(&mut bus, ON_OFF_CONFIG, 0x18);
    assert!(!device(&mut bus).converting());
    write_byte(&mut bus, OPERATION, 0x80);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
    write_byte(&mut bus, OPERATION, 0x00);
    assert!(!device(&mut bus).converting());
    assert_eq!(device(&mut bus).output_voltage(), 0.0);

    // A soft stop: TOFF_DELAY 1 ms, then TOFF_FALL 2 ms.
    write_byte(&mut bus, OPERATION, 0x80);
    device(&mut bus).advance(3 * NS_PER_MS);
    write_word(&mut bus, TOFF_DELAY, l11(1.0, -1));
    write_word(&mut bus, TOFF_FALL, l11(2.0, -1));
    write_byte(&mut bus, OPERATION, 0x40);
    device(&mut bus).advance(NS_PER_MS / 2);
    assert_volts(device(&mut bus).output_voltage(), 0.8);
    device(&mut bus).advance(NS_PER_MS / 2);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 0.4);
    device(&mut bus).advance(NS_PER_MS);
    assert!(!device(&mut bus).converting());
    assert_eq!(device(&mut bus).output_voltage(), 0.0);
    assert_eq!(cml(&mut bus), 0);
}

#[test]
fn turns_on_after_ton_delay() {
    let mut bus = bus();
    device(&mut bus).set_control(false);
    write_word(&mut bus, TON_DELAY, l11(2.0, -1));
    device(&mut bus).set_control(true);
    assert!(!device(&mut bus).converting());
    device(&mut bus).advance(2 * NS_PER_MS);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn transitions_follow_vout_transition_rate() {
    let mut bus = regulating();
    // 1.2 V, 0.4 V away at 1 mV/µs.
    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    device(&mut bus).advance(200_000);
    assert_volts(device(&mut bus).output_voltage(), 1.0);
    device(&mut bus).advance(300_000);
    assert_volts(device(&mut bus).output_voltage(), 1.2);
    // 0.5 mV/µs.
    write_word(&mut bus, VOUT_TRANSITION_RATE, l11(0.5, -4));
    write_word(&mut bus, VOUT_COMMAND, 0x019A);
    device(&mut bus).advance(400_000);
    assert_volts(device(&mut bus).output_voltage(), 1.0);
    device(&mut bus).advance(400_000);
    assert_volts(device(&mut bus).output_voltage(), 0.8);
    assert!(device(&mut bus).power_good());
    assert_eq!(cml(&mut bus), 0);
}

#[test]
fn margins_move_the_output() {
    let mut bus = regulating();
    // MARGIN_HIGH is 1.0508 times VOUT_COMMAND, MARGIN_LOW 0.9492 times.
    write_byte(&mut bus, OPERATION, 0xA8);
    device(&mut bus).advance(NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 0.8414);
    write_byte(&mut bus, OPERATION, 0x98);
    device(&mut bus).advance(NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 0.7601);
    write_byte(&mut bus, OPERATION, 0x80);
    device(&mut bus).advance(NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 0.8008);
    assert_eq!(cml(&mut bus), 0);
}

#[test]
fn vout_max_clamps_the_output() {
    let mut bus = regulating();
    write_word(&mut bus, VOUT_MAX, 0x0200);
    assert!(!device(&mut bus).smbalert());
    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    assert!(device(&mut bus).smbalert());
    device(&mut bus).advance(NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 1.0);
    assert_eq!(read_byte(&mut bus, 0x7A), VOUT_MIN_MAX);
    assert_eq!(read_byte(&mut bus, 0x7F), FIRST_TO_ALERT);
    assert_eq!(read_word(&mut bus, 0x79), 0x8201);
    assert_eq!(device(&mut bus).alert_response(), Some(ADDRESS << 1));
    assert!(!device(&mut bus).smbalert());
    assert_eq!(device(&mut bus).alert_response(), None);
}

#[test]
fn vout_scale_loop_selects_the_divider_and_its_range() {
    let mut bus = bus();
    device(&mut bus).set_control(false);
    write_word(&mut bus, VOUT_SCALE_LOOP, l11(0.25, -7));
    // 3 V is above the 0.25 divider's 2.8 V.
    write_word(&mut bus, VOUT_COMMAND, 0x0600);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 2.8);
    // The divider changes only while not converting.
    write_word(&mut bus, VOUT_SCALE_LOOP, l11(0.125, -7));
    device(&mut bus).advance(3 * NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 1.5);
    device(&mut bus).set_control(false);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 3.0);
    assert_eq!(read_word(&mut bus, READ_VOUT), 0x0600);
}

#[test]
fn refuses_invalid_data() {
    let mut bus = regulating();
    // Bits 1:0 of OPERATION.
    write_byte(&mut bus, OPERATION, 0x81);
    assert_eq!(cml(&mut bus), CML_IVD);
    assert!(device(&mut bus).smbalert());
    assert_eq!(read_byte(&mut bus, OPERATION), 0x04);
    send(&mut bus, 0x03);
    assert_eq!(cml(&mut bus), 0);
    assert!(!device(&mut bus).smbalert());

    let refused: [(u8, u16); 13] = [
        (ON_OFF_CONFIG, 0x20),
        (PHASE, 0x01),
        (WRITE_PROTECT, 0x10),
        (VOUT_TRANSITION_RATE, l11(16.0, 0)),
        (VIN_ON, l11(2.0, -2)),
        (VIN_OFF, l11(19.0, -2)),
        (VOUT_OV_FAULT_RESPONSE, 0xFD),
        (OT_FAULT_LIMIT, l11(170.0, 0)),
        (TON_RISE, l11(32.0, -2)),
        (SYNC_CONFIG, 0xF1),
        (STACK_CONFIG, 0x0004),
        (SLAVE_ADDRESS, 0x0C),
        (VOUT_MODE, 0x17),
    ];
    for (code, value) in refused {
        if is_byte(code) || matches!(code, PHASE) {
            write_byte(&mut bus, code, value as u8);
        } else {
            write_word(&mut bus, code, value);
        }
        assert_eq!(cml(&mut bus), CML_IVD, "{code:02X}h: {value:04X}h");
        send(&mut bus, 0x03);
    }
    // VOUT_MODE while converting, then while not.
    device(&mut bus).set_control(false);
    write_byte(&mut bus, VOUT_MODE, 0x40);
    assert_eq!(cml(&mut bus), CML_IVD);
    send(&mut bus, 0x03);
    write_byte(&mut bus, PHASE, 0x00);
    // 255 °C disables the limit.
    write_word(&mut bus, OT_FAULT_LIMIT, l11(255.0, 0));
    assert_eq!(cml(&mut bus), 0);
}

#[test]
fn flags_writes_to_read_only_and_unsupported_commands() {
    let mut bus = regulating();
    assert!(bus.write(ADDRESS, &[READ_VIN, 0x00, 0x00]).is_err());
    assert_eq!(cml(&mut bus), CML_IVC);
    send(&mut bus, 0x03);
    assert!(bus.write(ADDRESS, &[CAPABILITY, 0x00]).is_err());
    assert_eq!(cml(&mut bus), CML_IVD);
    send(&mut bus, 0x03);
    assert!(bus.write(ADDRESS, &[0xD1, 0x00]).is_err());
    assert_eq!(cml(&mut bus), CML_IVC);
    send(&mut bus, 0x03);
    // QUERY is not supported.
    let mut answer = [0; 2];
    assert!(
        bus.write_read(ADDRESS, &[0x1A, 1, 0x21], &mut answer)
            .is_err()
    );
    assert_eq!(cml(&mut bus), CML_IVC);
}

#[test]
fn write_protect_blocks_writes() {
    let mut bus = regulating();
    write_byte(&mut bus, WRITE_PROTECT, 0x80);
    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    assert_eq!(cml(&mut bus), CML_IVD);
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x019A);
    // CLEAR_FAULTS stays allowed.
    send(&mut bus, 0x03);
    write_byte(&mut bus, WRITE_PROTECT, 0x20);
    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    write_word(&mut bus, VOUT_MAX, 0x0800);
    assert_eq!(cml(&mut bus), CML_IVD);
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x0266);
    assert_eq!(read_word(&mut bus, VOUT_MAX), 0x0C00);
    send(&mut bus, 0x03);
    write_byte(&mut bus, WRITE_PROTECT, 0x40);
    write_byte(&mut bus, OPERATION, 0x00);
    write_byte(&mut bus, ON_OFF_CONFIG, 0x18);
    assert_eq!(cml(&mut bus), CML_IVD);
    send(&mut bus, 0x03);
    write_byte(&mut bus, WRITE_PROTECT, 0x00);
    write_word(&mut bus, VOUT_MAX, 0x0800);
    assert_eq!(cml(&mut bus), 0);
    assert_eq!(read_word(&mut bus, VOUT_MAX), 0x0800);
}

#[test]
fn stores_and_restores_the_user_store() {
    let mut bus = bus();
    write_word(&mut bus, VIN_ON, l11(9.0, -2));
    write_block(&mut bus, MFR_ID, &[1, 2, 3]);
    // 1.3125 ms, kept to 1.5 ms by the NVM.
    write_word(&mut bus, TON_DELAY, l11(1.3125, -4));
    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    send(&mut bus, STORE_USER_ALL);
    let checksum = read_word(&mut bus, NVM_CHECKSUM);
    assert_ne!(checksum, 0xE9E0);
    write_word(&mut bus, VIN_ON, l11(10.0, -2));
    send(&mut bus, RESTORE_USER_ALL);
    assert_eq!(read_word(&mut bus, VIN_ON), l11(9.0, -2));
    assert_eq!(read_word(&mut bus, TON_DELAY), l11(1.5, -1));
    // PIN_DETECT_OVERRIDE keeps the pins' output voltage.
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x019A);

    write_word(&mut bus, VOUT_COMMAND, 0x0266);
    write_word(&mut bus, PIN_DETECT_OVERRIDE, 0x0000);
    send(&mut bus, STORE_USER_ALL);
    device(&mut bus).power_on_reset();
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x0266);
    assert_eq!(read_word(&mut bus, VIN_ON), l11(9.0, -2));
    assert_eq!(read_block(&mut bus, MFR_ID), [1, 2, 3]);
    assert_ne!(read_word(&mut bus, NVM_CHECKSUM), checksum);
    assert_eq!(cml(&mut bus), 0);
    // It starts again at the stored voltage.
    device(&mut bus).advance(5 * NS_PER_MS);
    assert_volts(device(&mut bus).output_voltage(), 1.2);
}

#[test]
fn restore_restarts_the_output() {
    let mut bus = regulating();
    send(&mut bus, RESTORE_USER_ALL);
    assert_eq!(device(&mut bus).output_voltage(), 0.0);
    assert!(!device(&mut bus).power_good());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn smbalert_masks_are_stored() {
    let mut bus = bus();
    bus.write(ADDRESS, &[0x1B, 0x7D, 0xFF]).unwrap();
    bus.write(ADDRESS, &[0x1B, 0x7F, 0x00]).unwrap();
    assert_eq!(smbalert_mask(&mut bus, 0x7D), 0xC0);
    assert_eq!(smbalert_mask(&mut bus, 0x7F), 0x01);
    send(&mut bus, STORE_USER_ALL);
    device(&mut bus).power_on_reset();
    assert_eq!(smbalert_mask(&mut bus, 0x7D), 0xC0);
    // A masked warning does not assert SMBALERT#.
    device(&mut bus).set_temperature(130.0);
    assert_eq!(read_byte(&mut bus, 0x7D), OTW);
    assert!(!device(&mut bus).smbalert());
}

#[test]
fn an_overcurrent_latches_the_output_off() {
    let mut bus = regulating();
    // Shut down, no retry.
    write_byte(&mut bus, IOUT_OC_FAULT_RESPONSE, 0xC0);
    device(&mut bus).set_load_current(30.0);
    assert!(device(&mut bus).power_good());
    device(&mut bus).set_load_current(60.0);
    assert!(!device(&mut bus).converting());
    assert!(!device(&mut bus).power_good());
    assert!(device(&mut bus).smbalert());
    assert_eq!(read_byte(&mut bus, 0x7B), IOUT_OCF | IOUT_OCW);
    device(&mut bus).set_load_current(0.0);
    send(&mut bus, 0x03);
    assert_eq!(read_byte(&mut bus, 0x7B), 0);
    device(&mut bus).advance(100 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
    // Turned off and on again.
    device(&mut bus).set_control(false);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn an_overcurrent_restarts_after_hiccups() {
    let mut bus = regulating();
    // Shut down, retry forever, hiccup 7 times TON_RISE.
    assert_eq!(read_byte(&mut bus, IOUT_OC_FAULT_RESPONSE), 0xFF);
    device(&mut bus).set_load_current(60.0);
    assert!(!device(&mut bus).converting());
    device(&mut bus).advance(21 * NS_PER_MS);
    // The restart meets the overcurrent again.
    assert!(!device(&mut bus).converting());
    device(&mut bus).advance(10 * NS_PER_MS);
    device(&mut bus).set_load_current(10.0);
    device(&mut bus).advance(11 * NS_PER_MS);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
    assert_eq!(read_byte(&mut bus, 0x7B), IOUT_OCF | IOUT_OCW);
}

#[test]
fn an_overtemperature_waits_to_cool() {
    let mut bus = regulating();
    // Shut down until below OT_WARN_LIMIT.
    write_byte(&mut bus, OT_FAULT_RESPONSE, 0xFF);
    device(&mut bus).set_temperature(155.0);
    assert!(!device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7D), OTF | OTW);
    device(&mut bus).advance(30 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
    device(&mut bus).set_temperature(130.0);
    device(&mut bus).advance(30 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
    device(&mut bus).set_temperature(120.0);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn clear_faults_latches_present_conditions_again() {
    let mut bus = regulating();
    device(&mut bus).set_temperature(130.0);
    assert_eq!(read_byte(&mut bus, 0x7D), OTW);
    send(&mut bus, 0x03);
    assert_eq!(read_byte(&mut bus, 0x7D), OTW);
    assert!(device(&mut bus).smbalert());
    device(&mut bus).set_temperature(100.0);
    send(&mut bus, 0x03);
    assert_eq!(read_byte(&mut bus, 0x7D), 0);
    assert!(!device(&mut bus).smbalert());
}

#[test]
fn a_low_input_stops_the_output() {
    let mut bus = regulating();
    device(&mut bus).set_input_voltage(2.0);
    assert!(!device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7C), VIN_UVW | LOW_VIN);
    assert!(device(&mut bus).smbalert());
    device(&mut bus).set_input_voltage(12.0);
    assert!(device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7C), VIN_UVW);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn low_vin_does_not_assert_smbalert() {
    let mut bus = bus();
    device(&mut bus).set_input_voltage(0.0);
    device(&mut bus).power_on_reset();
    assert!(!device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7C), LOW_VIN);
    assert_eq!(read_word(&mut bus, 0x79), 0x2841);
    assert!(!device(&mut bus).smbalert());
    // Above VIN_ON, 2.75 V.
    device(&mut bus).set_input_voltage(2.6);
    assert!(!device(&mut bus).converting());
    device(&mut bus).set_input_voltage(2.8);
    assert!(device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7C), 0);
    assert!(!device(&mut bus).smbalert());
}

#[test]
fn simulates_an_output_overvoltage() {
    let mut bus = regulating();
    // Shut down, retry forever, hiccup 5 times TON_RISE.
    assert_eq!(read_byte(&mut bus, VOUT_OV_FAULT_RESPONSE), 0xBD);
    write_word(&mut bus, SIMULATE_FAULT, SIM_VOUT_OVF);
    assert!(!device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7A), VOUT_OVF);
    assert_eq!(read_word(&mut bus, 0x79) & 0x0020, 0x0020);
    // Removed after one response.
    assert_eq!(read_word(&mut bus, SIMULATE_FAULT), 0);
    device(&mut bus).advance(15 * NS_PER_MS);
    assert!(device(&mut bus).converting());
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());

    // Kept with FAULT_PERSIST.
    write_word(&mut bus, SIMULATE_FAULT, FAULT_PERSIST | SIM_VOUT_OVF);
    device(&mut bus).advance(15 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
    assert_eq!(
        read_word(&mut bus, SIMULATE_FAULT),
        FAULT_PERSIST | SIM_VOUT_OVF
    );
    write_word(&mut bus, SIMULATE_FAULT, 0);
    device(&mut bus).advance(15 * NS_PER_MS);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert!(device(&mut bus).power_good());
}

#[test]
fn simulates_warnings() {
    let mut bus = regulating();
    write_word(
        &mut bus,
        SIMULATE_FAULT,
        SIM_IOUT_OCW | SIM_VIN_UVW | SIM_VOUT_UVW | SIM_VOUT_OVW,
    );
    assert!(device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7A), VOUT_OVW | VOUT_UVW);
    assert_eq!(read_byte(&mut bus, 0x7B), IOUT_OCW);
    assert_eq!(read_byte(&mut bus, 0x7C), VIN_UVW);
    assert_eq!(read_word(&mut bus, SIMULATE_FAULT), 0);
}

#[test]
fn ton_max_shuts_down_a_slow_start() {
    let mut bus = bus();
    device(&mut bus).set_control(false);
    write_word(&mut bus, TON_MAX_FAULT_LIMIT, l11(1.0, -1));
    // Shut down, no retry.
    write_byte(&mut bus, TON_MAX_FAULT_RESPONSE, 0x80);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(2 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
    assert_eq!(read_byte(&mut bus, 0x7A), TON_MAX_FAULT);
    device(&mut bus).advance(10 * NS_PER_MS);
    assert!(!device(&mut bus).converting());
}

#[test]
fn reads_the_telemetry() {
    let mut bus = regulating();
    device(&mut bus).set_load_current(20.0);
    device(&mut bus).set_temperature(42.0);
    assert_eq!(read_word(&mut bus, READ_VIN), 0xD300);
    assert_eq!(read_word(&mut bus, READ_VOUT), 0x019A);
    assert_eq!(read_word(&mut bus, READ_IOUT), 0xDA80);
    assert_eq!(read_word(&mut bus, READ_TEMPERATURE_1), 42);
    let all = read_block(&mut bus, READ_ALL);
    assert_eq!(
        all,
        [
            0x00, 0x00, 0x9A, 0x01, 0x80, 0xDA, 42, 0x00, 0x00, 0xD3, 0, 0, 0, 0
        ]
    );
    assert_eq!(read_block(&mut bus, STATUS_ALL), [0; 7]);
    // READ_IOUT with IOUT_CAL_GAIN and IOUT_CAL_OFFSET.
    write_word(&mut bus, IOUT_CAL_GAIN, l11(0.5, -7));
    write_word(&mut bus, IOUT_CAL_OFFSET, l11(1.0, -4));
    assert_eq!(read_word(&mut bus, READ_IOUT), l11(11.0, -6));
    // READ_VIN disabled.
    write_block(
        &mut bus,
        TELEMETRY_CONFIG,
        &[0x03, 0x03, 0x03, 0xC3, 0x03, 0x00],
    );
    assert_eq!(read_word(&mut bus, READ_VIN), 0);
    assert_eq!(
        read_block(&mut bus, TELEMETRY_CONFIG),
        [0x03, 0x03, 0x03, 0xC3, 0x03, 0x00]
    );
    // The temperature cannot be disabled; averaging of 64 samples is the most.
    write_block(
        &mut bus,
        TELEMETRY_CONFIG,
        &[0x03, 0x03, 0xC3, 0x03, 0x03, 0x00],
    );
    assert_eq!(cml(&mut bus), CML_IVD);
    send(&mut bus, 0x03);
    write_block(
        &mut bus,
        TELEMETRY_CONFIG,
        &[0x06, 0x03, 0x03, 0x03, 0x03, 0x00],
    );
    assert_eq!(cml(&mut bus), CML_IVD);
}

#[test]
fn status_phase_and_status_all_follow_the_status() {
    let mut bus = regulating();
    assert_eq!(read_word(&mut bus, STATUS_PHASE), 0);
    device(&mut bus).set_temperature(130.0);
    assert_eq!(read_word(&mut bus, STATUS_PHASE), 1);
    assert_eq!(
        read_block(&mut bus, STATUS_ALL),
        [0, 0, 0, OTW, 0, FIRST_TO_ALERT, 0]
    );
    write_word(&mut bus, STATUS_PHASE, 0);
    assert_eq!(read_word(&mut bus, STATUS_PHASE), 1);
    assert_eq!(cml(&mut bus), 0);
}

#[test]
fn vout_mode_converts_the_output_voltage_commands() {
    let mut bus = bus();
    device(&mut bus).set_control(false);
    // Absolute, exponent -8.
    write_byte(&mut bus, VOUT_MODE, 0x18);
    assert_eq!(cml(&mut bus), 0);
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 205);
    assert_eq!(read_word(&mut bus, VOUT_MAX), 0x0600);
    assert_eq!(read_word(&mut bus, VOUT_MARGIN_HIGH), 215);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(3 * NS_PER_MS);
    assert_eq!(read_word(&mut bus, READ_VOUT), 205);
    // The limits now in volts: 1.5 V is above 140 % of VOUT_COMMAND.
    write_word(&mut bus, VOUT_OV_FAULT_LIMIT, 0x0180);
    assert_eq!(cml(&mut bus), CML_IVD);
}

#[test]
fn misc_options_reset_vout_command_on_shutdown() {
    let mut bus = regulating();
    write_word(&mut bus, MISC_OPTIONS, RESET_CNT);
    write_word(&mut bus, VOUT_COMMAND, 0x0200);
    device(&mut bus).set_control(false);
    assert_eq!(read_word(&mut bus, VOUT_COMMAND), 0x019A);
}

#[test]
fn misc_options_require_pec() {
    let mut bus = regulating();
    write_word(&mut bus, MISC_OPTIONS, PEC_REQUIRED);
    write_byte(&mut bus, OPERATION, 0x00);
    assert_eq!(cml(&mut bus), CML_PEC);
    assert_eq!(read_byte(&mut bus, OPERATION), 0x04);
    let checked = pec(&[ADDRESS << 1, CLEAR_FAULTS_CODE]);
    bus.write(ADDRESS, &[CLEAR_FAULTS_CODE, checked]).unwrap();
    assert_eq!(cml(&mut bus), 0);
    let checked = pec(&[ADDRESS << 1, OPERATION, 0x00]);
    bus.write(ADDRESS, &[OPERATION, 0x00, checked]).unwrap();
    assert_eq!(read_byte(&mut bus, OPERATION), 0x00);
}

const CLEAR_FAULTS_CODE: u8 = 0x03;

#[test]
fn slave_address_moves_the_device() {
    let mut bus = bus();
    write_byte(&mut bus, SLAVE_ADDRESS, 0x25);
    let mut device = bus.into_inner();
    assert_eq!(device.address(), 0x25);
    let mut bus = Controller::new(0x25, &mut device);
    // A read with its PEC, from the new address.
    let mut bytes = [0; 2];
    bus.write_read(0x25, &[OPERATION], &mut bytes).unwrap();
    assert_eq!(bytes, [0x04, pec(&[0x4A, OPERATION, 0x4B, 0x04])]);
    bus.write(0x25, &[VOUT_MAX, 0x00, 0x04]).unwrap();
    let mut bytes = [0; 1];
    bus.write_read(0x25, &[0x7E], &mut bytes).unwrap();
    assert_eq!(bytes, [0]);
    // Stored, then read again at power-up: the pins win by default.
    bus.write(0x25, &[STORE_USER_ALL]).unwrap();
    device.power_on_reset();
    assert_eq!(device.address(), ADDRESS);
}

#[test]
fn straps_set_the_power_up_values() {
    let straps = Straps {
        address: 0x0E,
        vout_command: 0x0266,
        ..Straps::default()
    };
    let mut device = Tps546::with_straps(straps);
    assert_eq!(device.address(), 0x0E);
    device.advance(3 * NS_PER_MS);
    assert_volts(device.output_voltage(), 1.2);
}

#[test]
fn stacked_overcurrent_limits_are_shared() {
    let mut bus = bus();
    device(&mut bus).set_control(false);
    // Two phases: each device gets half the limits and half the load.
    write_word(&mut bus, STACK_CONFIG, 0x0001);
    write_word(&mut bus, IOUT_OC_FAULT_LIMIT, l11(100.0, -2));
    assert_eq!(cml(&mut bus), 0);
    write_word(&mut bus, IOUT_OC_FAULT_LIMIT, l11(130.0, -2));
    assert_eq!(cml(&mut bus), CML_IVD);
    send(&mut bus, 0x03);
    device(&mut bus).set_control(true);
    device(&mut bus).advance(3 * NS_PER_MS);
    device(&mut bus).set_load_current(90.0);
    assert!(device(&mut bus).power_good());
    device(&mut bus).set_load_current(110.0);
    assert!(!device(&mut bus).converting());
}

mod driver {
    use super::*;
    use crate::{
        CompensationConfig, MarginMode, MiscOptions, OnOffConfig, Operation, PhaseCount,
        PowerStageConfig, SimulateFaults, StackConfig, TelemetryPriority, Tps546 as Driver,
        Vdd5Voltage,
    };
    use embassy_futures::block_on;
    use pmbus_adapter::PmbusAdaptor;
    use smbus_adapter::SmbusAdaptor;
    use std::sync::{Arc, Mutex};

    /// The device model, shared with the bus.
    #[derive(Clone)]
    struct Shared(Arc<Mutex<Tps546>>);

    impl I2cTarget for Shared {
        fn start(&mut self, read: bool) -> bool {
            self.0.lock().unwrap().start(read)
        }

        fn write(&mut self, byte: u8) -> bool {
            self.0.lock().unwrap().write(byte)
        }

        fn read(&mut self, ack: bool) -> u8 {
            self.0.lock().unwrap().read(ack)
        }

        fn stop(&mut self) {
            self.0.lock().unwrap().stop()
        }
    }

    impl Shared {
        fn advance(&self, ns: u64) {
            self.0.lock().unwrap().advance(ns);
        }

        fn cml(&self) -> u8 {
            self.0
                .lock()
                .unwrap()
                .chip
                .status
                .register(StatusRegister::Cml)
        }
    }

    fn setup() -> (Shared, Driver<Controller<Shared>>) {
        let shared = Shared(Arc::new(Mutex::new(Tps546::new())));
        let bus = Controller::new(ADDRESS, shared.clone());
        let driver = Driver::new(PmbusAdaptor::new(SmbusAdaptor::new(bus)), ADDRESS);
        (shared, driver)
    }

    #[test]
    fn driver_controls_the_output() {
        let (shared, mut tps) = setup();
        block_on(async {
            tps.init().await.unwrap();
            assert_eq!(tps.vout_exponent(), -9);
            tps.set_on_off_config(OnOffConfig::from_raw(0x18))
                .await
                .unwrap();
            tps.set_vout_command(1.2).await.unwrap();
            tps.set_operation(Operation::from_raw(0x80)).await.unwrap();
        });
        shared.advance(3 * NS_PER_MS);
        block_on(async {
            assert!((tps.read_vout().await.unwrap() - 1.2).abs() < 0.002);
            assert_eq!(tps.read_vin().await.unwrap(), 12.0);
            assert_eq!(tps.read_temperature().await.unwrap(), 25.0);
            assert_eq!(tps.read_iout().await.unwrap(), 0.0);
            assert!(tps.get_status_word().await.unwrap().is_empty());
            assert!(tps.get_operation().await.unwrap().on);
        });
        assert!(shared.0.lock().unwrap().power_good());
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_sets_the_limits() {
        let (shared, mut tps) = setup();
        block_on(async {
            tps.init().await.unwrap();
            tps.set_vin_on(11.0).await.unwrap();
            tps.set_vin_off(10.5).await.unwrap();
            tps.set_vin_ov_fault_limit(14.8).await.unwrap();
            tps.set_vin_uv_warn_limit(11.5).await.unwrap();
            tps.set_iout_oc_warn_limit(50.0).await.unwrap();
            tps.set_iout_oc_fault_limit(55.0).await.unwrap();
            tps.set_ot_warn_limit(105.0).await.unwrap();
            tps.set_ot_fault_limit(145.0).await.unwrap();
            tps.set_ton_rise(3.0).await.unwrap();
            tps.set_vout_scale_loop(0.25).await.unwrap();
            tps.set_vout_max(2.0).await.unwrap();
            tps.set_vout_ov_fault_limit(1.25).await.unwrap();
            tps.set_vout_uv_fault_limit(0.75).await.unwrap();
            assert_eq!(tps.get_vin_on().await.unwrap(), 11.0);
            assert_eq!(tps.get_iout_oc_fault_limit().await.unwrap(), 55.0);
            assert_eq!(tps.get_vout_max().await.unwrap(), 2.0);
            assert_eq!(tps.get_vout_scale_loop().await.unwrap(), 0.25);
        });
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_reads_the_status() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        shared.0.lock().unwrap().set_temperature(130.0);
        block_on(async {
            assert!(tps.get_status_temperature().await.unwrap().bits() & 0x40 != 0);
            // TEMPERATURE, and FIRST_TO_ALERT in STATUS_OTHER.
            assert_eq!(tps.get_status_word().await.unwrap().bits(), 0x0205);
            tps.clear_faults().await.unwrap();
        });
        // The condition is still there.
        assert!(shared.0.lock().unwrap().smbalert());
    }

    #[test]
    fn driver_reads_the_blocks() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        shared.0.lock().unwrap().set_load_current(20.0);
        shared.0.lock().unwrap().set_temperature(130.0);
        block_on(async {
            let all = tps.read_all().await.unwrap();
            assert_eq!(all.status_word, 0x0205);
            assert_eq!(all.vout_raw, 0x019A);
            assert_eq!(all.iout_f32(), 20.0);
            assert_eq!(all.temperature_f32(), 130.0);
            assert_eq!(all.vin_f32(), 12.0);
            let status = tps.status_all().await.unwrap();
            assert_eq!(status.temperature, OTW);
            assert_eq!(status.other, FIRST_TO_ALERT);
            assert_eq!(status.vout, 0);
            assert_eq!(tps.get_fusion_id1().await.unwrap(), *b"TILOCK");
            let id = tps.get_ic_device_id().await.unwrap();
            assert_eq!(id.as_slice(), [0x54, 0x49, 0x54, 0x6D, 0x24, 0x41]);
            let compensation = tps.get_compensation_config().await.unwrap();
            assert_eq!(compensation.to_bytes(), COMPENSATION_DEFAULT);
            let compensation = CompensationConfig::from_bytes([0x21, 0x17, 0xC1, 0x1C, 0x05]);
            tps.set_compensation_config(compensation).await.unwrap();
            assert_eq!(tps.get_compensation_config().await.unwrap(), compensation);
        });
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_trims_the_output() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        block_on(async {
            tps.init().await.unwrap();
            tps.set_vout_trim(-0.01).await.unwrap();
            assert_eq!(tps.inner().get_vout_trim(ADDRESS).await.unwrap(), 0xFFFB);
            assert!((tps.get_vout_trim().await.unwrap() + 0.00977).abs() < 0.0001);
        });
        shared.advance(NS_PER_MS);
        assert_volts(shared.0.lock().unwrap().output_voltage(), 0.791);
        block_on(async {
            tps.set_vout_trim(0.02).await.unwrap();
            assert!((tps.get_vout_trim().await.unwrap() - 0.01953).abs() < 0.0001);
        });
        shared.advance(NS_PER_MS);
        assert_volts(shared.0.lock().unwrap().output_voltage(), 0.8203);
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_sets_the_misc_options() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        block_on(async {
            tps.init().await.unwrap();
            let mut options = tps.get_misc_options().await.unwrap();
            assert_eq!(options, MiscOptions::from_raw(0));
            options.reset_vout_on_shutdown = true;
            tps.set_misc_options(options).await.unwrap();
            tps.set_vout_command(1.0).await.unwrap();
        });
        shared.0.lock().unwrap().set_control(false);
        block_on(async {
            assert!((tps.get_vout_command().await.unwrap() - 0.8008).abs() < 0.001);
            assert_eq!(
                tps.inner()
                    .raw_read_word(ADDRESS, MISC_OPTIONS)
                    .await
                    .unwrap(),
                RESET_CNT
            );
        });
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_simulates_faults() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        block_on(async {
            tps.set_simulate_faults(SimulateFaults::IOUT_OCW | SimulateFaults::VIN_UVW)
                .await
                .unwrap();
            assert_eq!(tps.get_status_iout().await.unwrap().bits(), IOUT_OCW);
            assert_eq!(tps.get_status_input().await.unwrap().bits(), VIN_UVW);
            tps.set_simulate_faults(SimulateFaults::VOUT_OVF)
                .await
                .unwrap();
            assert_eq!(tps.get_status_vout().await.unwrap().bits(), VOUT_OVF);
            assert!(tps.get_simulate_faults().await.unwrap().is_empty());
        });
        assert!(!shared.0.lock().unwrap().converting());
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_sets_the_margins() {
        let (shared, mut tps) = setup();
        shared.advance(3 * NS_PER_MS);
        let on = Operation::from_raw(0x80);
        block_on(async {
            tps.set_operation(on.with_margin(MarginMode::MarginHighAct))
                .await
                .unwrap();
            let operation = tps.get_operation().await.unwrap();
            assert_eq!(operation.margin, MarginMode::MarginHighAct);
        });
        shared.advance(NS_PER_MS);
        assert_volts(shared.0.lock().unwrap().output_voltage(), 0.8414);
        block_on(async {
            tps.set_operation(on.with_margin(MarginMode::MarginLowIgnore))
                .await
                .unwrap();
        });
        shared.advance(NS_PER_MS);
        assert_volts(shared.0.lock().unwrap().output_voltage(), 0.7601);
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_sets_the_telemetry() {
        let (shared, mut tps) = setup();
        block_on(async {
            let mut config = tps.get_telemetry_config().await.unwrap();
            assert_eq!(config.vout.priority, TelemetryPriority::A);
            assert_eq!(config.vout.averaging, 3);
            assert_eq!(config.temp.priority, TelemetryPriority::A);
            config.vin.priority = TelemetryPriority::Disabled;
            config.iout.averaging = 5;
            tps.set_telemetry_config(config).await.unwrap();
            assert_eq!(tps.get_telemetry_config().await.unwrap(), config);
            assert_eq!(tps.read_vin().await.unwrap(), 0.0);
        });
        assert_eq!(shared.cml(), 0);
    }

    #[test]
    fn driver_sets_the_power_stage() {
        let (shared, mut tps) = setup();
        block_on(async {
            let stage = tps.get_power_stage_config().await.unwrap();
            assert_eq!(stage.vdd5, Vdd5Voltage::V4_7);
            tps.set_power_stage_config(PowerStageConfig {
                vdd5: Vdd5Voltage::V5_1,
            })
            .await
            .unwrap();
            let stage = tps.get_power_stage_config().await.unwrap();
            assert_eq!(stage.vdd5, Vdd5Voltage::V5_1);
        });
        assert_eq!(shared.cml(), 0);
        let mut bus = Controller::new(ADDRESS, shared);
        let mut bytes = [0; 2];
        bus.write_read(ADDRESS, &[POWER_STAGE_CONFIG], &mut bytes)
            .unwrap();
        assert_eq!(bytes, [1, 0x90]);
    }

    #[test]
    fn driver_reads_the_manufacturer_registers() {
        let (shared, mut tps) = setup();
        block_on(async {
            assert_eq!(tps.get_nvm_checksum().await.unwrap(), 0xE9E0);
            assert_eq!(tps.get_fusion_id0().await.unwrap(), 0x02D0);
            assert_eq!(tps.get_slave_address().await.unwrap(), ADDRESS);
            assert_eq!(tps.get_sync_config().await.unwrap().to_raw(), 0xF0);
            assert_eq!(
                tps.get_stack_config().await.unwrap().phase_count,
                PhaseCount::Single
            );
            assert_eq!(
                tps.get_pin_detect_override().await.unwrap().to_raw(),
                0x1F2F
            );
            tps.set_stack_config(StackConfig {
                phase_count: PhaseCount::TwoPhase,
            })
            .await
            .unwrap();
        });
        // STACK_CONFIG is read only while converting.
        assert_eq!(shared.cml(), CML_IVD);
    }
}
