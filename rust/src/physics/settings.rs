//! Settings of `ChSystem` (ChSystem.h) that hold a value and nothing else: the system name, the clock, the
//! gravity presets and the thread counts.
use super::object::MAX_NAME;
use super::System;
use crate::math::Vec3;

/// `ChSystem::SetGravityX`, `SetGravityY` and `SetGravityZ` set 9.8 m/s², not 9.81.
const PRESET_GRAVITY: f64 = 9.8;

/// The Chrono, collision and Eigen counts that `ChSystem::SetNumThreads` keeps (see [System::set_num_threads]); `raw` hands
/// on the Chrono count before its clamp.
pub(crate) fn thread_counts(chrono: i32, collision: i32, eigen: i32, raw: bool) -> [u32; 3] {
    let clamped = chrono.max(1).cast_unsigned();
    let fallback = if raw { chrono.cast_unsigned() } else { clamped };
    let pick = |count: i32| {
        if count <= 0 {
            fallback
        } else {
            count.cast_unsigned()
        }
    };
    [clamped, pick(collision), pick(eigen)]
}

impl System {
    /// `ChSystem::GetName`: empty until set, as for a system made with the default name. A clone keeps the name;
    /// [Self::empty_copy] appends `_copy` to a name that is not empty, as `ChSystem(const ChSystem&)` (ChSystem.cpp:103-104).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `ChSystem::SetName`. A name longer than [MAX_NAME] bytes is rejected and the old one kept.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME {
            return false;
        }
        self.name = name.to_owned();
        true
    }

    /// `ChSystem::SetChTime`, in s: sets the clock without moving any body; the next step starts from it. A
    /// non-finite time is rejected and the clock kept. A speed motor goes on from its position.
    pub fn set_time(&mut self, time: f64) -> bool {
        if !time.is_finite() {
            return false;
        }
        crate::loads::link::move_clock(&self.link_loads, &mut self.joints, [self.time, time]);
        self.time = time;
        true
    }

    /// `ChSystem::SetGravityX`: gravity (-9.8, 0, 0) m/s².
    pub fn set_gravity_x(&mut self) {
        self.gravity = Vec3::new(-PRESET_GRAVITY, 0., 0.);
    }

    /// `ChSystem::SetGravityY`: gravity (0, -9.8, 0) m/s².
    pub fn set_gravity_y(&mut self) {
        self.gravity = Vec3::new(0., -PRESET_GRAVITY, 0.);
    }

    /// `ChSystem::SetGravityZ`: gravity (0, 0, -9.8) m/s².
    pub fn set_gravity_z(&mut self) {
        self.gravity = Vec3::new(0., 0., -PRESET_GRAVITY);
    }

    /// `ChSystem::SetNumThreads` (ChSystem.cpp:420): the Chrono count is at least 1, and a collision or Eigen count
    /// of 0 or less takes the Chrono count. [super::CompiledQuirks::raw_thread_counts] takes it before the clamp, as
    /// the C++ does. The counts are kept for the getters only: the rigid world steps on one thread.
    pub fn set_num_threads(&mut self, chrono: i32, collision: i32, eigen: i32) {
        self.threads = thread_counts(
            chrono,
            collision,
            eigen,
            self.compiled_quirks.raw_thread_counts,
        );
    }

    /// `ChSystem::GetNumThreadsChrono`, 1 until set.
    pub fn num_threads_chrono(&self) -> u32 {
        self.threads[0]
    }

    /// `ChSystem::GetNumThreadsCollision`, 1 until set.
    pub fn num_threads_collision(&self) -> u32 {
        self.threads[1]
    }

    /// `ChSystem::GetNumThreadsEigen`, 1 until set.
    pub fn num_threads_eigen(&self) -> u32 {
        self.threads[2]
    }
}
