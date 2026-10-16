//! The write-hook surface the `ControlTable` derive fires: a committed write
//! that touches a tagged field calls its method with the new value. The
//! servo's kernel implements it; a host never needs to.

pub trait ControlTableHookEvents {
    fn on_id_write(&mut self, value: u8);
    fn on_baud_rate_idx_write(&mut self, value: u8);
    fn on_response_deadline_us_write(&mut self, value: u16);
    fn on_tel_count_write(&mut self, value: u16);
}
