//! A host reads and writes the table through the re-export, with no
//! control-table dependency of its own.

use osc_servo_abi::control_table::RegisterFile;
use osc_servo_abi::table::{ControlTableCell, addr, field};

#[test]
fn the_reexport_reads_and_writes_the_table() {
    let t = ControlTableCell::new();
    t.write(addr::config::common::ID, &[7]).unwrap();
    assert_eq!(t.get(field::config::common::ID), 7);
    let mut b = [0u8; 1];
    t.read(addr::config::common::ID, &mut b).unwrap();
    assert_eq!(b, [7]);
}
