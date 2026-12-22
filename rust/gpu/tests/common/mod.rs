use chrono_gpu::{Error, Gpu, Options};

/// Open the adapter that the environment selects. Without any adapter, print
/// the reason and return None, or fail if `CHRONO_GPU_REQUIRED` is 1.
pub fn gpu() -> Option<Gpu> {
    match Gpu::new(Options::from_env().unwrap()) {
        Ok(gpu) => {
            let info = gpu.info();
            println!("{} on {:?}, {}", info.name, info.backend, info.driver_info);
            Some(gpu)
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
