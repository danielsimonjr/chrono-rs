//! Side ruts from SCMLoader::ComputeInternalForces in SCMTerrain.cpp.
//! The grid is finite and sweeps have a fixed order on every target.
use super::{Cell, Grid, Hit, Vec3, MAX_NODES};

/// Redistribution of displaced material around loaded soil patches.
/// Disabled on a new grid. The defaults match Chrono's SCM loader.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bulldozing {
    /// Angle of repose in degrees, from zero up to but excluding 90.
    pub erosion_angle_deg: f64,
    /// Nonnegative volume of loose soil per unit of new plastic indentation.
    pub flow_factor: f64,
    /// Smoothing passes per step, from zero to 16.
    pub iterations: usize,
    /// Additional four-neighbor rings around each boundary, up to 262,144.
    pub propagations: usize,
}

impl Default for Bulldozing {
    fn default() -> Self {
        Self {
            erosion_angle_deg: 40.,
            flow_factor: 1.2,
            iterations: 3,
            propagations: 10,
        }
    }
}

/// Local heights in metres. The net addition of soil at a node is its
/// reference level minus its original level, plus its remaining material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoilMovement {
    /// Stress-free level used for the next contact evaluation.
    pub reference_level: f64,
    /// Material held back by a collider or a fully loaded grid.
    pub remainder: f64,
}

impl Grid {
    /// Enable or reconfigure bulldozing without discarding prior deformation.
    /// The original terrain heights and contact normals remain unchanged.
    pub fn with_bulldozing(mut self, settings: Bulldozing) -> Option<Self> {
        if !settings.valid() || !(self.spacing * settings.slope()).is_finite() {
            return None;
        }
        if self.bulldozing.is_none() {
            self.movement = (0..self.state.cells.len())
                .map(|i| SoilMovement {
                    reference_level: self.reference_level(i),
                    remainder: 0.,
                })
                .collect();
            self.references.clear();
        }
        self.bulldozing = Some(settings);
        Some(self)
    }

    pub fn bulldozing(&self) -> Option<Bulldozing> {
        self.bulldozing
    }

    /// Number of distinct boundary and propagation nodes in the last accepted
    /// step. Resets after loading a checkpoint or moving the grid.
    pub fn erosion_node_count(&self) -> usize {
        self.erosion_nodes
    }

    /// Returns None for a grid without bulldozing or an out-of-bounds node.
    pub fn soil_movement(&self, column: usize, row: usize) -> Option<SoilMovement> {
        if column >= self.columns || row >= self.rows {
            return None;
        }
        self.movement.get(row * self.columns + column).copied()
    }

    pub(super) fn reference_level(&self, i: usize) -> f64 {
        self.movement
            .get(i)
            .map(|m| m.reference_level)
            .or_else(|| self.references.get(&i).copied())
            .unwrap_or_else(|| self.initial_level(i))
    }
}

// S, W, E, N, clipped to the finite terrain. Row ends never wrap.
fn neighbors(i: usize, width: usize, n: usize) -> impl Iterator<Item = usize> {
    [
        i.checked_sub(width),
        (!i.is_multiple_of(width)).then(|| i - 1),
        (!(i + 1).is_multiple_of(width)).then_some(i + 1),
        (i + width < n).then_some(i + width),
    ]
    .into_iter()
    .flatten()
}

struct Column {
    level: f64,
    material: SoilMovement,
    pressure: f64,
    ceiling: Option<f64>,
    selected: bool,
    // The transfers of SCMTerrain.cpp, see [`Grid::set_compiled_quirks`].
    compiled: bool,
}

impl Column {
    fn add(&mut self, amount: f64) {
        let rise = self
            .ceiling
            .map_or(amount, |hit| amount.min((hit - self.level).max(0.)));
        self.material.remainder += amount - rise;
        self.level += rise;
        self.material.reference_level += rise;
    }

    // Spend the remainder first, including equality. The original C++
    // RemoveMaterialFromNode can also lower the node when its remainder
    // alone paid for the entire transfer.
    fn remove(&mut self, amount: f64) {
        if self.compiled && self.material.remainder >= amount {
            if self.material.remainder > amount {
                self.material.remainder -= amount;
            }
            self.level -= amount;
            self.material.reference_level -= amount;
            return;
        }
        let stored = amount.min(self.material.remainder);
        self.material.remainder -= stored;
        let drop = amount - stored;
        self.level -= drop;
        self.material.reference_level -= drop;
    }

    fn height(&self) -> f64 {
        self.level + self.material.remainder
    }
}

// Intermediate levels are private to the trial. Contact histories live in
// the sparse contact updates and are never recomputed during relaxation.
pub(super) struct Erosion {
    columns: Vec<Column>,
    count: usize,
    // Boundary and propagation nodes (the erosion domain of SCMLoader).
    pub(super) front: Vec<usize>,
}

// The columns and the erosion domain of a step that moves soil, both empty
// for one that does not.
#[derive(Default)]
pub(super) struct Front {
    columns: Vec<Column>,
    nodes: Vec<usize>,
}

impl Erosion {
    pub(super) fn commit(self, grid: &mut Grid) -> usize {
        for (i, col) in self.columns.into_iter().enumerate() {
            grid.state.cells[i].level = col.level;
            grid.movement[i] = col.material;
        }
        self.count
    }
}

impl Bulldozing {
    pub(super) fn valid(&self) -> bool {
        (0.0..90.).contains(&self.erosion_angle_deg)
            && self.flow_factor.is_finite()
            && self.flow_factor >= 0.
            && self.iterations <= 16
            && self.propagations <= MAX_NODES
    }

    fn slope(&self) -> f64 {
        self.erosion_angle_deg.to_radians().tan()
    }

    // Raise the boundary of each patch by the soil that the step displaced.
    pub(super) fn raise_boundary(
        &self,
        grid: &Grid,
        hits: &[Option<Hit>],
        updates: &[(usize, Cell)],
        patches: usize,
        dt: f64,
    ) -> Option<Front> {
        let compiled = grid.compiled_quirks();
        let mut cols: Vec<_> = grid
            .state
            .cells
            .iter()
            .enumerate()
            .map(|(i, cell)| Column {
                level: cell.level,
                material: grid.movement[i],
                pressure: 0.,
                ceiling: hits[i].map(|h| h.level),
                selected: false,
                compiled,
            })
            .collect();
        for &(i, cell) in updates {
            cols[i].level = cell.level;
            cols[i].pressure = cell.stress.pressure;
        }
        // A lifted collider can free previously blocked soil even when no
        // new patch forms. Never raise a node through the current ray hit.
        for col in &mut cols {
            if !compiled && col.pressure <= 0. && col.material.remainder > 0. {
                let loose = std::mem::take(&mut col.material.remainder);
                col.add(loose);
            }
        }

        let nodes = self.raise(&mut cols, grid.columns, hits, updates, patches, dt)?;
        Some(Front {
            columns: cols,
            nodes,
        })
    }

    // Spread the raised nodes to the domain of the smoothing.
    pub(super) fn erosion_domain(&self, grid: &Grid, work: &mut Front) {
        let (cols, front) = (&mut work.columns, &mut work.nodes);
        let n = cols.len();
        // Each node enters the queue once, even when several patches meet.
        let mut start = 0;
        for _ in 0..self.propagations {
            let end = front.len();
            if start == end {
                break;
            }
            for k in start..end {
                for j in neighbors(front[k], grid.columns, n) {
                    if !cols[j].selected && cols[j].pressure <= 0. {
                        cols[j].selected = true;
                        front.push(j);
                    }
                }
            }
            start = end;
        }
    }

    // Smooth the domain. None for soil that leaves the finite range, and no
    // erosion for a step that moves no soil.
    pub(super) fn apply_erosion(&self, grid: &Grid, work: Front) -> Option<Option<Erosion>> {
        let Front {
            columns: mut cols,
            nodes: mut front,
        } = work;
        if cols.is_empty() {
            return Some(None);
        }
        let n = cols.len();
        let limit = grid.spacing * self.slope();
        let compiled = grid.compiled_quirks();
        // Chrono uses in-place smoothing over an unordered set. Ascending
        // node order makes the same sweep reproducible in Rust and Wasm.
        front.sort_unstable();
        for _ in 0..self.iterations {
            for &i in &front {
                for j in neighbors(i, grid.columns, n) {
                    let known = compiled && grid.recorded[j];
                    if !cols[j].selected && cols[j].ceiling.is_none() && !known {
                        continue;
                    }
                    let flow = (cols[i].material.remainder - cols[j].material.remainder) / 8.;
                    if flow > 0. {
                        cols[i].remove(flow);
                        cols[j].add(flow);
                    }
                    if cols[j].pressure == 0. {
                        let dy = cols[i].height() - cols[j].height();
                        let amount = (dy.abs() - limit) / 8.;
                        if amount > 0. {
                            let (high, low) = if dy > 0. { (i, j) } else { (j, i) };
                            cols[high].remove(amount);
                            cols[low].add(amount);
                        }
                    }
                }
            }
        }
        let pose = grid.placement();
        for (i, col) in cols.iter().enumerate() {
            if !col.height().is_finite()
                || col.level > col.material.reference_level
                || col.material.remainder < 0.
            {
                return None;
            }
            let point = grid.point(i);
            for z in [col.level, col.material.reference_level] {
                if !pose.transform_point(Vec3 { z, ..point }).is_finite() {
                    return None;
                }
            }
        }
        Some(Some(Erosion {
            columns: cols,
            count: front.len(),
            front,
        }))
    }

    fn raise(
        &self,
        cols: &mut [Column],
        width: usize,
        hits: &[Option<Hit>],
        updates: &[(usize, Cell)],
        patches: usize,
        dt: f64,
    ) -> Option<Vec<usize>> {
        let mut rate = vec![0.; patches];
        let mut edges = Vec::new();
        for &(i, cell) in updates {
            if cell.stress.pressure > 0. {
                let patch = hits[i]?.patch;
                // A material change may reduce the plastic correction.
                // Only new positive plastic flow produces loose soil.
                let compiled = cols[i].compiled;
                rate[patch] += if compiled {
                    cell.stress.plastic_flow
                } else {
                    cell.stress.plastic_flow.max(0.)
                };
                for j in neighbors(i, width, cols.len()) {
                    if cols[j].pressure <= 0. {
                        edges.push((patch, j));
                    }
                }
            }
        }

        // An unloaded node shared by several loaded neighbors receives
        // one share per distinct patch, even for a concave footprint.
        edges.sort_unstable();
        edges.dedup();
        let mut counts = vec![0usize; patches];
        for &(patch, _) in &edges {
            counts[patch] += 1;
        }
        let mut front = Vec::new();
        for (patch, i) in edges {
            let amount = (rate[patch] * dt) * self.flow_factor / counts[patch] as f64;
            if !amount.is_finite() {
                return None;
            }
            cols[i].add(amount);
            if !cols[i].selected {
                cols[i].selected = true;
                front.push(i);
            }
        }
        // If the entire finite grid is loaded there is no boundary.
        // Hold each source's material until it can be placed.
        for &(i, cell) in updates {
            if cell.stress.pressure > 0. && counts[hits[i]?.patch] == 0 && !cols[i].compiled {
                cols[i].material.remainder +=
                    cell.stress.plastic_flow.max(0.) * dt * self.flow_factor;
            }
        }
        Some(front)
    }
}
