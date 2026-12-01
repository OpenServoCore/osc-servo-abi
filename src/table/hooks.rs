//! The write hooks of the table. After a committed write, `run_hooks` calls
//! the method of each hooked field that the write covers, with the field's
//! new value. The servo firmware implements the trait. A host has no use
//! for it.

/// One method per hooked field.
pub trait ControlTableHookEvents {
    /// `id` was written.
    fn on_id_write(&mut self, value: u8);
    /// `baud_rate_idx` was written.
    fn on_baud_rate_idx_write(&mut self, value: crate::baud::BaudRate);
    /// `response_deadline_us` was written.
    fn on_response_deadline_us_write(&mut self, value: u16);
    /// `tel_count` was written.
    fn on_tel_count_write(&mut self, value: u16);
}
