//! The hooked fields, each through a host write and `run_hooks`.

use control_table::RegisterFile;
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::hooks::ControlTableHookEvents;
use osc_servo_abi::table::{ControlTableCell, TABLE_BYTES, addr};

/// The values each hook was called with, in order.
#[derive(Debug, Default, PartialEq)]
struct Seen {
    id: Vec<u8>,
    baud_rate_idx: Vec<BaudRate>,
    response_deadline_us: Vec<u16>,
    tel_count: Vec<u16>,
}

impl ControlTableHookEvents for Seen {
    fn on_id_write(&mut self, value: u8) {
        self.id.push(value);
    }

    fn on_baud_rate_idx_write(&mut self, value: BaudRate) {
        self.baud_rate_idx.push(value);
    }

    fn on_response_deadline_us_write(&mut self, value: u16) {
        self.response_deadline_us.push(value);
    }

    fn on_tel_count_write(&mut self, value: u16) {
        self.tel_count.push(value);
    }
}

fn write(t: &ControlTableCell, seen: &mut Seen, addr: u16, bytes: &[u8]) {
    t.write(addr, bytes).unwrap();
    t.run_hooks(addr, bytes.len() as u16, seen);
}

#[test]
fn a_write_to_a_hooked_field_calls_its_hook_with_the_new_value() {
    let t = ControlTableCell::new();
    let mut seen = Seen::default();
    write(&t, &mut seen, addr::config::common::ID, &[7]);
    write(&t, &mut seen, addr::config::common::BAUD_RATE_IDX, &[3]);
    let deadline = addr::config::common::RESPONSE_DEADLINE_US;
    write(&t, &mut seen, deadline, &1500u16.to_le_bytes());
    write(
        &t,
        &mut seen,
        addr::control::tel::TEL_COUNT,
        &40u16.to_le_bytes(),
    );
    assert_eq!(
        seen,
        Seen {
            id: vec![7],
            baud_rate_idx: vec![BaudRate::B3000000],
            response_deadline_us: vec![1500],
            tel_count: vec![40],
        }
    );
}

#[test]
fn a_write_beside_the_hooked_fields_calls_no_hook() {
    let t = ControlTableCell::new();
    let mut seen = Seen::default();
    // The eight chunk bytes ahead of `tel_count`.
    write(&t, &mut seen, addr::control::tel::TEL_CHUNK0_ADDR, &[0; 8]);
    write(&t, &mut seen, addr::control::lifecycle::TORQUE_ENABLE, &[1]);
    assert_eq!(seen, Seen::default());
}

/// A span over the whole table reaches each hooked field once, so the four
/// are all there are.
#[test]
fn the_table_has_four_hooked_fields() {
    let t = ControlTableCell::new();
    let mut seen = Seen::default();
    t.run_hooks(0, TABLE_BYTES, &mut seen);
    assert_eq!(
        seen,
        Seen {
            id: vec![0],
            baud_rate_idx: vec![BaudRate::B500000],
            response_deadline_us: vec![0],
            tel_count: vec![0],
        }
    );
}
