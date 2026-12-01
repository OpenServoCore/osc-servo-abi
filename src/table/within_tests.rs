//! The `within` fields against their bounds written out as plain compares:
//! the table's check and the compares give the same verdict for every value
//! swept, under every bound configuration.

use control_table::{Error, RegisterFile, ValidationKind};

use super::ControlTableCell;
use super::config::GOAL_LIM_COUNTS;
use super::config::addr::common::ID;
use super::config::addr::pos_soft::{POS_MAX_SOFT_COUNTS, POS_MIN_SOFT_COUNTS};
use super::control::addr::lifecycle::GOAL_POSITION;

const I32_FIELDS: [u16; 3] = [GOAL_POSITION, POS_MIN_SOFT_COUNTS, POS_MAX_SOFT_COUNTS];

/// `[min_phys, max_phys, min_soft, max_soft]` as stored: the whole ADC
/// range, degenerate, inverted, and the i32 extremes.
const CONFIGS: [[i32; 4]; 7] = [
    [0, 4095, 0, 4095],
    [-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS, -100, 100],
    [100, 100, 100, 100],
    [4095, 0, 4095, 0],
    [i32::MIN, i32::MAX, i32::MIN, i32::MAX],
    [i32::MAX, i32::MIN, 0, 0],
    [-1, 1, 1, -1],
];

/// Values swept on each side of every bound: a compare's verdict flips only
/// at its bound, so agreement across each bound's window is agreement over
/// the whole range; the stride walk checks that between the windows. Miri
/// runs the same test with a narrow window and a long stride, which still
/// crosses every bound.
const EDGE: i32 = if cfg!(miri) { 2 } else { 256 };
const STRIDE: usize = if cfg!(miri) { 1 << 29 } else { 65_521 };

/// A table holding `cfg`. The typed `set` runs no compare rule, so an
/// inverted or out-of-range configuration is stored as given.
fn table_for(cfg: &[i32; 4]) -> ControlTableCell {
    use super::config::field::{pos_phys, pos_soft};
    let [min_phys, max_phys, min_soft, max_soft] = *cfg;
    let table = ControlTableCell::new();
    table.set(pos_phys::POS_MIN_PHYS_COUNTS, min_phys);
    table.set(pos_phys::POS_MAX_PHYS_COUNTS, max_phys);
    table.set(pos_soft::POS_MIN_SOFT_COUNTS, min_soft);
    table.set(pos_soft::POS_MAX_SOFT_COUNTS, max_soft);
    table
}

/// The rules as declared, compare by compare. The soft limits are an off
/// pair: a 0 against a stored 0 partner passes.
fn declared(field: u16, cfg: &[i32; 4], v: i32) -> bool {
    let [min_phys, max_phys, min_soft, max_soft] = *cfg;
    let in_phys = v >= min_phys && v <= max_phys;
    let in_goal = (-GOAL_LIM_COUNTS..=GOAL_LIM_COUNTS).contains(&v);
    match field {
        GOAL_POSITION => in_phys,
        POS_MIN_SOFT_COUNTS => (v == 0 && max_soft == 0) || (in_phys && v < max_soft && in_goal),
        POS_MAX_SOFT_COUNTS => (v == 0 && min_soft == 0) || (in_phys && v > min_soft && in_goal),
        _ => unreachable!(),
    }
}

fn accepted(table: &ControlTableCell, field: u16, bytes: &[u8]) -> bool {
    match table.check_split(field, bytes, &[]) {
        Ok(()) => true,
        Err(Error::Validation(ValidationKind::Compare)) => false,
        Err(e) => panic!("field {field:#x}: {e:?}"),
    }
}

fn assert_same(table: &ControlTableCell, field: u16, cfg: &[i32; 4], v: i32) {
    assert_eq!(
        accepted(table, field, &v.to_le_bytes()),
        declared(field, cfg, v),
        "field {field:#x} value {v} under {cfg:?}"
    );
}

#[test]
fn id_within_matches_its_pair_over_every_value() {
    let table = ControlTableCell::new();
    for v in 0..=u8::MAX {
        assert_eq!(accepted(&table, ID, &[v]), (1..=249).contains(&v), "id {v}");
    }
}

#[test]
fn i32_withins_match_their_pairs_across_every_bound() {
    for cfg in &CONFIGS {
        let table = table_for(cfg);
        let edges =
            cfg.iter()
                .copied()
                .chain([-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS, 0, i32::MIN, i32::MAX]);
        for field in I32_FIELDS {
            for e in edges.clone() {
                for v in e.saturating_sub(EDGE)..=e.saturating_add(EDGE) {
                    assert_same(&table, field, cfg, v);
                }
            }
            for v in (0..=u32::MAX).step_by(STRIDE) {
                assert_same(&table, field, cfg, v as i32);
            }
        }
    }
}

/// Every i32 value under the first configuration. Minutes in release:
/// `cargo test --release -p osc-servo-abi within_full_range -- --ignored`.
#[test]
#[ignore]
fn within_full_range() {
    let table = table_for(&CONFIGS[0]);
    for field in I32_FIELDS {
        for v in i32::MIN..=i32::MAX {
            assert_same(&table, field, &CONFIGS[0], v);
        }
    }
}
