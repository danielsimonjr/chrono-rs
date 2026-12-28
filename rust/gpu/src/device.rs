//! Device setup, buffers, cached pipelines, error scopes and readback.

use chrono_rs::{
    dem::device::DeviceError,
    math::{f32_from_bytes, f32_to_bytes},
};
use std::{
    collections::HashMap,
    fmt,
    future::Future,
    panic::{catch_unwind, AssertUnwindSafe},
    pin::pin,
    sync::{mpsc, Arc, Mutex, MutexGuard, PoisonError},
    task::{Context, Poll, Wake, Waker},
    thread::{self, Thread},
};

/// Which kind of adapter to request.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Adapter {
    /// The first adapter that the system reports.
    #[default]
    Any,
    /// Prefer an integrated GPU.
    LowPower,
    /// Prefer a discrete GPU.
    HighPerformance,
    /// Only a CPU implementation, such as Mesa lavapipe or Direct3D WARP.
    Software,
}

/// Adapter selection. The device always has the default WebGPU limits, so a
/// kernel that runs here also fits every conforming browser.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options {
    pub adapter: Adapter,
    /// Native interfaces to search.
    pub backends: wgpu::Backends,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            adapter: Adapter::default(),
            backends: wgpu::Backends::all(),
        }
    }
}

impl Options {
    /// Read `CHRONO_GPU_ADAPTER` (`any`, `low-power`, `high-performance` or
    /// `software`) and wgpu's `WGPU_BACKEND` (for example `vulkan` or `dx12`).
    /// Unset variables keep the defaults.
    pub fn from_env() -> Result<Self, Error> {
        let adapter = match std::env::var("CHRONO_GPU_ADAPTER").as_deref() {
            Err(std::env::VarError::NotPresent) | Ok("any") => Adapter::Any,
            Ok("low-power") => Adapter::LowPower,
            Ok("high-performance") => Adapter::HighPerformance,
            Ok("software") => Adapter::Software,
            _ => return Err(Error::InvalidInput("unknown CHRONO_GPU_ADAPTER")),
        };
        let backends = wgpu::Backends::from_env().unwrap_or(wgpu::Backends::all());
        if backends.is_empty() {
            return Err(Error::InvalidInput("unknown WGPU_BACKEND"));
        }
        Ok(Self { adapter, backends })
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// No adapter matches the requested options.
    NoAdapter(String),
    /// The adapter cannot provide a device with the default WebGPU limits.
    Device(String),
    /// WGSL or API usage failed validation.
    Validation(String),
    OutOfMemory(String),
    /// The driver or the operating system reset the device.
    Lost(String),
    /// The arguments are outside the range that the kernel accepts.
    InvalidInput(&'static str),
    /// The problem needs more than the WebGPU limits allow.
    TooLarge(&'static str),
    /// A result is infinite or not a number.
    NonFinite,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoAdapter(why) => write!(f, "no GPU adapter: {why}"),
            Self::Device(why) => write!(f, "cannot open the GPU device: {why}"),
            Self::Validation(why) => write!(f, "GPU validation failed: {why}"),
            Self::OutOfMemory(why) => write!(f, "out of GPU memory: {why}"),
            Self::Lost(why) => write!(f, "GPU device lost: {why}"),
            Self::InvalidInput(what) => write!(f, "invalid input: {what}"),
            Self::TooLarge(what) => write!(f, "WebGPU limit exceeded: {what}"),
            Self::NonFinite => f.write_str("nonfinite GPU result"),
        }
    }
}

impl std::error::Error for Error {}

impl From<DeviceError> for Error {
    fn from(error: DeviceError) -> Self {
        match error {
            DeviceError::Range(what) | DeviceError::Size(what) => Self::InvalidInput(what),
            DeviceError::Step => Self::InvalidInput("DEM step duration or count"),
            DeviceError::History => Self::TooLarge("DEM shear history above 64 MiB"),
            DeviceError::NonFinite => Self::NonFinite,
            DeviceError::Crowded => Self::TooLarge("more than 12 DEM grains touching one grain"),
            DeviceError::FixedCrowd => Self::TooLarge("more than 256 fixed DEM grains in one cell"),
            DeviceError::Unsupported(what) => Self::InvalidInput(what),
        }
    }
}

impl From<chrono_rs::rays::device::Error> for Error {
    fn from(error: chrono_rs::rays::device::Error) -> Self {
        use chrono_rs::rays::device::Error as Rays;
        match error {
            Rays::Range(what) | Rays::Size(what) => Self::InvalidInput(what),
            Rays::Input => Self::InvalidInput("sensor exposure"),
            Rays::NonFinite => Self::NonFinite,
        }
    }
}

impl From<wgpu::Error> for Error {
    fn from(error: wgpu::Error) -> Self {
        match error {
            wgpu::Error::OutOfMemory { source } => Self::OutOfMemory(source.to_string()),
            wgpu::Error::Validation { description, .. } => Self::Validation(description),
            wgpu::Error::Internal { description, .. } => Self::Validation(description),
        }
    }
}

/// One entry point of a WGSL module. Every pipeline uses its automatic layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Kernel {
    pub source: &'static str,
    pub entry: &'static str,
}

// Empty until the first compilation is complete. Its lock makes other threads wait.
type Slot = Arc<Mutex<Option<wgpu::ComputePipeline>>>;

// The Vulkan loader walks its list of instances and devices without a lock while it
// loads the functions of a new device (`vkGetDeviceProcAddr`), and crashes when
// another thread opens a device at that time. One thread opens a device at a time.
static OPEN: Mutex<()> = Mutex::new(());

#[cfg(test)]
mod lifecycle;

/// An open device with its queue and compiled pipelines. Clones share all three.
#[derive(Clone, Debug)]
pub struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
    info: wgpu::AdapterInfo,
    pipelines: Arc<Mutex<HashMap<Kernel, Slot>>>,
    // The first failure that no error scope covers, such as a device reset.
    fault: Arc<Mutex<Option<Error>>>,
}

impl Gpu {
    /// Open a device. No window or display server is necessary.
    pub fn new(options: Options) -> Result<Self, Error> {
        let opening = lock(&OPEN);
        #[cfg(test)]
        let entered = std::time::Instant::now();
        let mut descriptor = wgpu::InstanceDescriptor::new_without_display_handle();
        descriptor.backends = options.backends;
        // The Vulkan loader looks up the device of an object name without a lock, and
        // crashes when another thread opens a device at that time. A debug build names
        // its objects by default. `WGPU_DEBUG=1` still turns the names on.
        descriptor.flags.remove(wgpu::InstanceFlags::DEBUG);
        descriptor.flags = descriptor.flags.with_env();
        let instance = wgpu::Instance::new(descriptor);
        let adapter = wait(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: match options.adapter {
                Adapter::LowPower => wgpu::PowerPreference::LowPower,
                Adapter::HighPerformance => wgpu::PowerPreference::HighPerformance,
                Adapter::Any | Adapter::Software => wgpu::PowerPreference::None,
            },
            force_fallback_adapter: options.adapter == Adapter::Software,
            ..Default::default()
        }))
        .map_err(|e| Error::NoAdapter(e.to_string()))?;
        let (device, queue) = wait(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("chrono_gpu"),
            ..Default::default()
        }))
        .map_err(|e| Error::Device(e.to_string()))?;
        #[cfg(test)]
        lifecycle::opened(entered);
        drop(opening);
        let fault = Arc::new(Mutex::new(None));
        // The default handler panics.
        let first = fault.clone();
        device.on_uncaptured_error(Arc::new(move |error: wgpu::Error| {
            lock(&first).get_or_insert(error.into());
        }));
        let first = fault.clone();
        device.set_device_lost_callback(move |reason, message| {
            if reason != wgpu::DeviceLostReason::Destroyed {
                lock(&first).get_or_insert(Error::Lost(message));
            }
        });
        Ok(Self {
            device,
            queue,
            info: adapter.get_info(),
            pipelines: Arc::default(),
            fault,
        })
    }

    pub fn info(&self) -> &wgpu::AdapterInfo {
        &self.info
    }

    /// Whether the adapter runs shaders on the CPU.
    pub fn is_software(&self) -> bool {
        self.info.device_type == wgpu::DeviceType::Cpu
    }

    pub fn device(&self) -> &wgpu::Device {
        &self.device
    }

    pub fn queue(&self) -> &wgpu::Queue {
        &self.queue
    }

    /// Run API calls and return their first error. Calls outside a scope
    /// report their errors at the next scope.
    pub fn scope<T>(&self, calls: impl FnOnce() -> T) -> Result<T, Error> {
        let scopes = [
            wgpu::ErrorFilter::Internal,
            wgpu::ErrorFilter::OutOfMemory,
            wgpu::ErrorFilter::Validation,
        ]
        .map(|filter| self.device.push_error_scope(filter));
        let value = calls();
        let mut error = None;
        for scope in scopes.into_iter().rev() {
            error = error.or(wait(scope.pop()));
        }
        self.check()?;
        match error {
            Some(error) => Err(error.into()),
            None => Ok(value),
        }
    }

    // Report other faults once. A lost device stays lost.
    fn check(&self) -> Result<(), Error> {
        let mut fault = lock(&self.fault);
        match &*fault {
            Some(Error::Lost(why)) => Err(Error::Lost(why.clone())),
            _ => fault.take().map_or(Ok(()), Err),
        }
    }

    /// Allocate a buffer of zeros. WebGPU sizes are nonzero multiples of 4.
    pub fn buffer(&self, size: u64, usage: wgpu::BufferUsages) -> Result<wgpu::Buffer, Error> {
        self.scope(|| {
            self.device.create_buffer(&wgpu::BufferDescriptor {
                label: None,
                size,
                usage,
                mapped_at_creation: false,
            })
        })
    }

    /// Allocate a storage buffer with initial contents.
    pub fn upload(&self, data: &[f32]) -> Result<wgpu::Buffer, Error> {
        let usage = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST;
        let buffer = self.buffer(4 * data.len() as u64, usage)?;
        self.write(&buffer, 0, data)?;
        Ok(buffer)
    }

    /// Queue a write that precedes the next submission. The offset is in bytes.
    pub fn write(&self, buffer: &wgpu::Buffer, offset: u64, data: &[f32]) -> Result<(), Error> {
        self.write_bytes(buffer, offset, &f32_to_bytes([data]))
    }

    /// Like [Gpu::write], for any data. The length must be a multiple of 4.
    pub fn write_bytes(
        &self,
        buffer: &wgpu::Buffer,
        offset: u64,
        data: &[u8],
    ) -> Result<(), Error> {
        self.scope(|| self.queue.write_buffer(buffer, offset, data))
    }

    /// Compile a kernel once per device.
    pub fn pipeline(&self, kernel: Kernel) -> Result<wgpu::ComputePipeline, Error> {
        let slot = lock(&self.pipelines).entry(kernel).or_default().clone();
        let mut slot = lock(&slot);
        if let Some(pipeline) = &*slot {
            return Ok(pipeline.clone());
        }
        let pipeline = self.scope(|| {
            let module = self
                .device
                .create_shader_module(wgpu::ShaderModuleDescriptor {
                    label: Some(kernel.entry),
                    source: wgpu::ShaderSource::Wgsl(kernel.source.into()),
                });
            self.device
                .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some(kernel.entry),
                    layout: None,
                    module: &module,
                    entry_point: Some(kernel.entry),
                    compilation_options: Default::default(),
                    cache: None,
                })
        })?;
        *slot = Some(pipeline.clone());
        Ok(pipeline)
    }

    /// Bind whole buffers to group 0. List only the bindings that the entry
    /// point uses, because its automatic layout omits the others.
    pub fn bind(
        &self,
        pipeline: &wgpu::ComputePipeline,
        buffers: &[(u32, &wgpu::Buffer)],
    ) -> Result<wgpu::BindGroup, Error> {
        let entries: Vec<_> = buffers
            .iter()
            .map(|&(binding, buffer)| wgpu::BindGroupEntry {
                binding,
                resource: buffer.as_entire_binding(),
            })
            .collect();
        self.scope(|| {
            self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &pipeline.get_bind_group_layout(0),
                entries: &entries,
            })
        })
    }

    /// Record commands and submit them without waiting.
    pub fn submit(&self, record: impl FnOnce(&mut wgpu::CommandEncoder)) -> Result<(), Error> {
        self.scope(|| {
            let mut encoder = self.device.create_command_encoder(&Default::default());
            record(&mut encoder);
            self.queue.submit([encoder.finish()]);
        })
    }

    /// Dispatch one kernel over `groups` workgroups without waiting.
    pub fn dispatch(
        &self,
        pipeline: &wgpu::ComputePipeline,
        bindings: &wgpu::BindGroup,
        groups: u32,
    ) -> Result<(), Error> {
        self.submit(|encoder| {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, bindings, &[]);
            pass.dispatch_workgroups(groups, 1, 1);
        })
    }

    /// Wait for all submitted work and return the leading `len` floats of a
    /// buffer with the `MAP_READ` usage.
    pub fn read(&self, buffer: &wgpu::Buffer, len: usize) -> Result<Vec<f32>, Error> {
        self.map(buffer, 4 * len as u64, f32_from_bytes)
    }

    /// Like [Self::read] for bytes. The length is a multiple of 4.
    pub fn read_bytes(&self, buffer: &wgpu::Buffer, len: u64) -> Result<Vec<u8>, Error> {
        self.map(buffer, len, <[u8]>::to_vec)
    }

    fn map<T: Default>(
        &self,
        buffer: &wgpu::Buffer,
        size: u64,
        convert: impl FnOnce(&[u8]) -> T,
    ) -> Result<T, Error> {
        if size == 0 {
            return Ok(T::default());
        }
        if size > buffer.size() {
            return Err(Error::InvalidInput("read beyond the end of a buffer"));
        }
        let (send, receive) = mpsc::channel();
        self.scope(|| {
            buffer.map_async(wgpu::MapMode::Read, ..size, move |result| {
                // The receiver outlives this call unless the scope fails.
                let _ = send.send(result);
            })
        })?;
        self.wait()?;
        // The mapping is complete, but a poll in another thread can still hold
        // the callback. It either calls the callback or drops it.
        match receive.recv() {
            Ok(Ok(())) => {}
            Ok(Err(error)) => return Err(Error::Validation(error.to_string())),
            Err(_) => return Err(Error::Lost("the readback did not complete".into())),
        }
        let data = buffer
            .get_mapped_range(..size)
            .map(|view| convert(&view))
            .map_err(|e| Error::Validation(e.to_string()));
        buffer.unmap();
        data
    }

    /// Wait until the queue is empty.
    pub fn wait(&self) -> Result<(), Error> {
        // wgpu panics when the driver resets the device during this call.
        // Return that failure like every other one.
        let polled = catch_unwind(AssertUnwindSafe(|| {
            self.device.poll(wgpu::PollType::wait_indefinitely())
        }));
        self.check()?;
        match polled {
            Ok(Ok(_)) => Ok(()),
            Ok(Err(error)) => Err(Error::Lost(error.to_string())),
            Err(_) => Err(Error::Lost("reset during a wait".into())),
        }
    }
}

// The data behind each lock stays valid when a holder panics.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

struct Unpark(Thread);

impl Wake for Unpark {
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }
}

// Native wgpu futures finish without an executor.
fn wait<T>(future: impl Future<Output = T>) -> T {
    let mut future = pin!(future);
    let waker = Waker::from(Arc::new(Unpark(thread::current())));
    let mut context = Context::from_waker(&waker);
    loop {
        match future.as_mut().poll(&mut context) {
            Poll::Ready(value) => return value,
            Poll::Pending => thread::park(),
        }
    }
}
