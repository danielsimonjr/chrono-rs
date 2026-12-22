use chrono_gpu::{Error, Gpu, Options};
use std::sync::OnceLock;

/// Open the adapter that the environment selects, once per test binary.
/// Without any adapter, print the reason and return None, or fail if
/// `CHRONO_GPU_REQUIRED` is 1.
pub fn gpu() -> Option<Gpu> {
    static GPU: OnceLock<Result<Gpu, Error>> = OnceLock::new();
    match GPU.get_or_init(|| Gpu::new(Options::from_env()?)) {
        Ok(gpu) => {
            let info = gpu.info();
            println!("{} on {:?}, {}", info.name, info.backend, info.driver_info);
            Some(gpu.clone())
        }
        Err(error @ Error::NoAdapter(_)) => {
            let required = std::env::var("CHRONO_GPU_REQUIRED").is_ok_and(|v| v == "1");
            assert!(!required, "{error}");
            println!("skipped: {error}");
            None
        }
        Err(error) => panic!("{error}"),
    }
}
