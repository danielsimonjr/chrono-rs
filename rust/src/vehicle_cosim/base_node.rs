//! The parts of `ChVehicleCosimBaseNode` that every node shares beside its
//! messages: the ranks of the terrain communicator
//! (`cosim::InitializeFramework`), the folders of `SetOutDir`, the clock of
//! `Render` and the text of `ProgressBar`. Nothing here writes a file or
//! prints: the caller gets the paths and the text.

use super::{tire_node_rank, Rank, MBS_NODE_RANK};

/// Most ranks of a framework.
pub const MAX_RANKS: u32 = 1 << 16;
/// Largest width of a progress bar, in characters.
pub const MAX_BAR_WIDTH: u32 = 4096;
/// Longest folder name, node name or suffix, in bytes.
pub const MAX_NAME_BYTES: usize = 4096;

/// The ranks that `cosim::InitializeFramework(num_tires)` puts in the terrain
/// communicator: all ranks but the MBS rank and the tire ranks. Threads and
/// Workers need no communicator; this list says which ranks run the terrain.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TerrainGroup {
    ranks: Vec<Rank>,
}

impl TerrainGroup {
    /// `InitializeFramework(num_tires)` in a world of `world_size` ranks.
    /// `None` for fewer than `2 + num_tires` ranks, where the C++ returns
    /// `MPI_ERR_OTHER`, and for more than [MAX_RANKS].
    pub fn new(world_size: u32, num_tires: u32) -> Option<Self> {
        if world_size > MAX_RANKS || num_tires > MAX_RANKS || world_size < 2 + num_tires {
            return None;
        }
        let tires = tire_node_rank(0)..tire_node_rank(num_tires);
        Some(Self {
            ranks: (0..world_size)
                .filter(|r| *r != MBS_NODE_RANK && !tires.contains(r))
                .collect(),
        })
    }

    /// `GetTerrainIntracommunicator`: the terrain ranks in the order of their
    /// ranks within the communicator.
    pub fn ranks(&self) -> &[Rank] {
        &self.ranks
    }

    /// `IsFrameworkInitialized` on `rank` after the initialization. The
    /// header documents true on every rank. The compiled function tests the
    /// communicator, which is null on the MBS and tire ranks, so with
    /// `compiled_quirks` only a terrain rank reports true.
    pub fn is_initialized(&self, rank: Rank, compiled_quirks: bool) -> bool {
        !compiled_quirks || self.ranks.contains(&rank)
    }
}

/// The folders and the results file that `SetOutDir` creates for a node.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NodeFolders {
    /// `GetOutDirName`: `dir/[name][suffix]`.
    pub node: String,
    pub simulation: String,
    pub visualization: String,
    pub images: String,
    /// The results file of the node.
    pub results: String,
}

impl NodeFolders {
    /// `SetOutDir(dir, suffix)` of the node `name` ("MBS", "TERRAIN",
    /// "TIRE_i" or "other"). `None` for a text above [MAX_NAME_BYTES].
    pub fn new(dir: &str, name: &str, suffix: &str) -> Option<Self> {
        if [dir, name, suffix].iter().any(|t| t.len() > MAX_NAME_BYTES) {
            return None;
        }
        let node = format!("{dir}/{name}{suffix}");
        Some(Self {
            simulation: format!("{node}/simulation"),
            visualization: format!("{node}/visualization"),
            images: format!("{node}/images"),
            results: format!("{node}/results.dat"),
            node,
        })
    }
}

/// The frame clock of `Render`: it says at which steps a node calls
/// `OnRender`. A node of its own clock is the C++ of one node per MPI rank,
/// where the clock is a static of the process.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderClock {
    enabled: bool,
    all: bool,
    period: f64,
    write_images: bool,
    time: f64,
    next: f64,
}

impl Default for RenderClock {
    /// No run-time visualization; period 0.01 s.
    fn default() -> Self {
        Self {
            enabled: false,
            all: false,
            period: 0.01,
            write_images: false,
            time: 0.,
            next: 0.,
        }
    }
}

impl RenderClock {
    /// `EnableRuntimeVisualization(render_fps, save_img)`: frames per second
    /// of simulated time, every step for a rate of zero or less. False for a
    /// rate that is not finite; the clock is then unchanged.
    pub fn enable(&mut self, render_fps: f64, save_images: bool) -> bool {
        let period = if render_fps <= 0. {
            0.
        } else {
            1. / render_fps
        };
        if !render_fps.is_finite() || !period.is_finite() {
            return false;
        }
        self.enabled = true;
        self.all = render_fps <= 0.;
        self.period = period;
        self.write_images = save_images;
        true
    }

    /// Whether the frames go to the images folder (`save_img`).
    pub fn writes_images(&self) -> bool {
        self.write_images
    }

    /// `Render(step_size)`: advance the clock by a step in s and return
    /// whether the node renders now. The next frame is one period after the
    /// planned time of this one, so a long step is caught up over the next
    /// calls. `None` for a step that is not finite or is negative; the clock
    /// is then unchanged.
    pub fn render(&mut self, step_size: f64) -> Option<bool> {
        let time = self.time + step_size;
        if !(step_size >= 0. && time.is_finite()) {
            return None;
        }
        self.time = time;
        let now = self.enabled && (self.all || time >= self.next);
        if now {
            self.next += self.period;
        }
        Some(now)
    }
}

/// `ProgressBar(x, n, w)`: the line that the C++ prints for the quantity `x`
/// between 0 and `n`, ending with a carriage return, with `w` characters for
/// 100%. The text is empty where the C++ prints nothing, which it does for all
/// but every `n / 100 + 1`-th value and the last one. `None` for `x` above
/// `n`, `n` of zero, where the C++ divides by zero, and `w` above
/// [MAX_BAR_WIDTH].
pub fn progress_bar(x: u32, n: u32, w: u32) -> Option<String> {
    if n == 0 || x > n || w > MAX_BAR_WIDTH {
        return None;
    }
    if x != n && !x.is_multiple_of(n / 100 + 1) {
        return Some(String::new());
    }
    // Single precision, as in the C++.
    let ratio = x as f32 / n as f32;
    let full = ((ratio * w as f32) as usize).min(w as usize);
    let percent = (ratio * 100.) as i32;
    Some(format!(
        "{percent:>3}% [{}{}]\r",
        "=".repeat(full),
        " ".repeat(w as usize - full)
    ))
}
