//! One FMI drive per isolated module instance. Numeric exports for the JS wrapper.
use crate::fmi2::VehicleDrive;
use std::cell::RefCell;

thread_local! {
    static DRIVE:RefCell<VehicleDrive>=RefCell::new(VehicleDrive::instantiate());
}

/// Select the free chassis component on a newly instantiated module.
#[no_mangle]
pub extern "C" fn fmi_vehicle_instantiate() {
    DRIVE.with_borrow_mut(|drive| *drive = VehicleDrive::instantiate_vehicle());
}

#[no_mangle]
pub extern "C" fn fmi_drive_setup(start: f64, stop: f64, defined: bool) -> bool {
    DRIVE.with_borrow_mut(|d| d.setup_experiment(start, defined.then_some(stop)).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_enter() -> bool {
    DRIVE.with_borrow_mut(|d| d.enter_initialization_mode().is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_exit() -> bool {
    DRIVE.with_borrow_mut(|d| d.exit_initialization_mode().is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_get(reference: u32) -> f64 {
    DRIVE.with_borrow(|d| d.get_real(reference).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn fmi_drive_set(reference: u32, value: f64) -> bool {
    DRIVE.with_borrow_mut(|d| d.set_real(&[(reference, value)]).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_step(current: f64, interval: f64) -> bool {
    DRIVE.with_borrow_mut(|d| d.do_step(current, interval).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_time() -> f64 {
    DRIVE.with_borrow(VehicleDrive::time)
}

#[no_mangle]
pub extern "C" fn fmi_drive_terminate() -> bool {
    DRIVE.with_borrow_mut(|d| d.terminate().is_some())
}

#[no_mangle]
pub extern "C" fn fmi_drive_reset() {
    DRIVE.with_borrow_mut(VehicleDrive::reset);
}
