//! Optional native FMI 2.0 Co-Simulation adapter. Built separately by package.py.
//! Hosts must supply live component handles, NUL-terminated strings and buffers
//! valid for n elements, and serialize calls for each component per FMI 2.0.
#![allow(non_snake_case)]
use chrono_rs::fmi2::VehicleDrive;
use std::ffi::{c_char, c_void, CStr};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::null_mut;

type Handle = *mut c_void;
type Status = i32;
const OK: Status = 0;
const ERROR: Status = 3;
#[cfg(fmi_vehicle)]
const GUID: &[u8] = b"{4b82659e-164d-4d2d-b72b-b71f8cebae1b}";
#[cfg(not(fmi_vehicle))]
const GUID: &[u8] = b"{1ae9590c-bc9c-45c5-b9fc-019749b33634}";

#[no_mangle]
pub extern "C" fn fmi2GetVersion() -> *const c_char {
    c"2.0".as_ptr()
}
#[no_mangle]
pub extern "C" fn fmi2GetTypesPlatform() -> *const c_char {
    c"default".as_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn fmi2Instantiate(
    name: *const c_char,
    kind: i32,
    guid: *const c_char,
    _resources: *const c_char,
    _callbacks: *const c_void,
    _visible: i32,
    _logging: i32,
) -> Handle {
    // fmi2CoSimulation=1. No resources, callbacks, visualization or logging.
    if kind != 1
        || guid.is_null()
        || name.is_null()
        || CStr::from_ptr(name).to_bytes().is_empty()
        || CStr::from_ptr(guid).to_bytes() != GUID
    {
        return null_mut();
    }
    let drive = if cfg!(fmi_vehicle) {
        VehicleDrive::instantiate_vehicle()
    } else {
        VehicleDrive::instantiate()
    };
    Box::into_raw(Box::new(drive)).cast()
}

#[no_mangle]
pub unsafe extern "C" fn fmi2FreeInstance(c: Handle) {
    if !c.is_null() {
        drop(Box::from_raw(c.cast::<VehicleDrive>()));
    }
}

// No unwinding across the C boundary. Input failures don't partially update a drive.
unsafe fn call(c: Handle, action: impl FnOnce(&mut VehicleDrive) -> Option<()>) -> Status {
    let Some(component) = c.cast::<VehicleDrive>().as_mut() else {
        return ERROR;
    };
    match catch_unwind(AssertUnwindSafe(|| action(component))) {
        Ok(Some(())) => OK,
        _ => ERROR,
    }
}

#[no_mangle]
pub unsafe extern "C" fn fmi2SetupExperiment(
    c: Handle,
    tol_defined: i32,
    tol: f64,
    start: f64,
    stop_defined: i32,
    stop: f64,
) -> Status {
    if tol_defined != 0 && (!tol.is_finite() || tol < 0.) {
        return ERROR;
    }
    call(c, |d| {
        d.setup_experiment(start, (stop_defined != 0).then_some(stop))
    })
}
#[no_mangle]
pub unsafe extern "C" fn fmi2EnterInitializationMode(c: Handle) -> Status {
    call(c, VehicleDrive::enter_initialization_mode)
}
#[no_mangle]
pub unsafe extern "C" fn fmi2ExitInitializationMode(c: Handle) -> Status {
    call(c, VehicleDrive::exit_initialization_mode)
}
#[no_mangle]
pub unsafe extern "C" fn fmi2DoStep(c: Handle, current: f64, h: f64, _no_rollback: i32) -> Status {
    call(c, |d| d.do_step(current, h))
}
#[no_mangle]
pub unsafe extern "C" fn fmi2Terminate(c: Handle) -> Status {
    call(c, VehicleDrive::terminate)
}
#[no_mangle]
pub unsafe extern "C" fn fmi2Reset(c: Handle) -> Status {
    call(c, |d| {
        d.reset();
        Some(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn fmi2SetReal(
    c: Handle,
    refs: *const u32,
    n: usize,
    values: *const f64,
) -> Status {
    call(c, |d| {
        if n == 0 {
            return Some(());
        }
        if n > 4096 || refs.is_null() || values.is_null() {
            return None;
        }
        let batch: Vec<_> = (0..n).map(|i| (*refs.add(i), *values.add(i))).collect();
        d.set_real(&batch)
    })
}
#[no_mangle]
pub unsafe extern "C" fn fmi2GetReal(
    c: Handle,
    refs: *const u32,
    n: usize,
    out: *mut f64,
) -> Status {
    call(c, |d| {
        if n == 0 {
            return Some(());
        }
        if n > 4096 || refs.is_null() || out.is_null() {
            return None;
        }
        let values: Vec<_> = (0..n)
            .map(|i| d.get_real(*refs.add(i)))
            .collect::<Option<_>>()?;
        out.copy_from_nonoverlapping(values.as_ptr(), n);
        Some(())
    })
}

// Export the remaining FMI 2.0 Co-Simulation symbols so loaders may bind
// them unconditionally. No extra variable types or optional capabilities.
#[no_mangle]
pub extern "C" fn fmi2SetDebugLogging(
    c: Handle,
    _enabled: i32,
    n: usize,
    _categories: *const *const c_char,
) -> Status {
    if c.is_null() || n != 0 {
        ERROR
    } else {
        OK
    }
}
macro_rules! unsupported {
    ($($name:ident($($arg:ident:$ty:ty),*);)*)=>{$(
        #[no_mangle]
        pub extern "C" fn $name(_c:Handle,$($arg:$ty),*)->Status{ERROR}
    )*};
}
unsupported! {
    fmi2GetInteger(_r:*const u32,_n:usize,_v:*mut i32);
    fmi2GetBoolean(_r:*const u32,_n:usize,_v:*mut i32);
    fmi2GetString(_r:*const u32,_n:usize,_v:*mut *const c_char);
    fmi2SetInteger(_r:*const u32,_n:usize,_v:*const i32);
    fmi2SetBoolean(_r:*const u32,_n:usize,_v:*const i32);
    fmi2SetString(_r:*const u32,_n:usize,_v:*const *const c_char);
    fmi2GetFMUstate(_s:*mut Handle);
    fmi2SetFMUstate(_s:Handle);
    fmi2FreeFMUstate(_s:*mut Handle);
    fmi2SerializedFMUstateSize(_s:Handle,_n:*mut usize);
    fmi2SerializeFMUstate(_s:Handle,_bytes:*mut u8,_n:usize);
    fmi2DeSerializeFMUstate(_bytes:*const u8,_n:usize,_s:*mut Handle);
    fmi2GetDirectionalDerivative(_u:*const u32,_nu:usize,_k:*const u32,_nk:usize,_v:*const f64,_out:*mut f64);
    fmi2SetRealInputDerivatives(_r:*const u32,_n:usize,_order:*const i32,_values:*const f64);
    fmi2GetRealOutputDerivatives(_r:*const u32,_n:usize,_order:*const i32,_values:*mut f64);
    fmi2CancelStep();
    fmi2GetStatus(_kind:i32,_v:*mut i32);
    fmi2GetBooleanStatus(_kind:i32,_v:*mut i32);
    fmi2GetIntegerStatus(_kind:i32,_v:*mut i32);
    fmi2GetStringStatus(_kind:i32,_v:*mut *const c_char);
    fmi2GetRealStatus(_kind:i32,_v:*mut f64);
}
