//! The model numbers. The high byte of a model number is the device class
//! and the low byte is the model within the class. A model number stands
//! for one family of table layouts. `0x0000` is unassigned, and so is a low
//! byte of `0x00` within a class.

/// The class of the servos.
pub const CLASS_SERVO: u8 = 0x01;

/// Makes a model number from a class and a model within it.
pub const fn model_number(class: u8, model: u8) -> u16 {
    ((class as u16) << 8) | model as u16
}

/// Returns the class byte of a model number.
pub const fn model_class(n: u16) -> u8 {
    (n >> 8) as u8
}

/// Returns the display name of a class, or "unknown".
pub const fn class_name(class: u8) -> &'static str {
    match class {
        CLASS_SERVO => "servo",
        _ => "unknown",
    }
}

/// Unassigned. A firmware that was given no model reports it.
pub const MODEL_UNASSIGNED: u16 = 0;
/// The osc-servo. Every board that runs the osc-servo firmware reports it,
/// and a board gets a number of its own only when its table differs.
pub const MODEL_OSC_SERVO: u16 = model_number(CLASS_SERVO, 0x01);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn class_model_round_trips() {
        let n = model_number(0x02, 0x37);
        assert_eq!(model_class(n), 0x02);
        assert_eq!(n & 0xFF, 0x37);
    }

    #[test]
    fn class_name_maps_the_registry() {
        assert_eq!(class_name(CLASS_SERVO), "servo");
        assert_eq!(class_name(0xFF), "unknown");
    }

    #[test]
    fn osc_servo_number() {
        assert_eq!(MODEL_OSC_SERVO, 0x0101);
        assert_eq!(model_class(MODEL_OSC_SERVO), CLASS_SERVO);
    }
}
