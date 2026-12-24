//! Nested timing samples following ChProfileManager. A profiler belongs to
//! its caller. All supplied timestamps are monotonic microseconds.
#[derive(Debug)]
struct Node {
    name: String,
    parent: usize,
    children: Vec<usize>,
    calls: u32,
    started: u64,
    recursion: u32,
    elapsed: f32,
}

impl Node {
    fn new(name: &str, parent: usize) -> Self {
        Self {
            name: name.to_owned(),
            parent,
            children: Vec::new(),
            calls: 0,
            started: 0,
            recursion: 0,
            elapsed: 0.,
        }
    }
}

/// One node in a depth-first profile, most recently created sibling first.
/// Inclusive time sums completed outermost calls to this node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileEntry<'a> {
    pub name: &'a str,
    pub depth: usize,
    pub calls: u32,
    pub milliseconds: f32,
}

#[derive(Debug)]
pub struct Profiler {
    nodes: Vec<Node>,
    current: usize,
    frames: u32,
    origin: u64,
    last: u64,
}

impl Profiler {
    pub fn new(now: u64) -> Self {
        let mut root = Node::new("Root", 0);
        root.calls = 1;
        Self {
            nodes: vec![root],
            current: 0,
            frames: 0,
            origin: now,
            last: now,
        }
    }

    /// Enter a scope. Names are compared by value, so recursively entering
    /// the same name increments its count without adding another child.
    pub fn start(&mut self, name: &str, now: u64) -> Option<()> {
        if now < self.last
            || name.is_empty()
            || name.contains('\0')
            || (self.current == 0 && name == "Root")
        {
            return None;
        }
        let parent = self.current;
        let id = if parent != 0 && self.nodes[parent].name == name {
            parent
        } else if let Some(&i) = self.nodes[parent]
            .children
            .iter()
            .find(|&&i| self.nodes[i].name == name)
        {
            i
        } else {
            let i = self.nodes.len();
            self.nodes.push(Node::new(name, parent));
            self.nodes[parent].children.push(i);
            i
        };
        let node = &mut self.nodes[id];
        node.calls = node.calls.checked_add(1)?;
        if node.recursion == 0 {
            node.started = now;
        }
        node.recursion += 1;
        self.current = id;
        self.last = now;
        Some(())
    }

    pub fn stop(&mut self, now: u64) -> Option<()> {
        if self.current == 0 || now < self.last {
            return None;
        }
        let node = &mut self.nodes[self.current];
        node.recursion -= 1;
        if node.recursion == 0 {
            node.elapsed += (now - node.started) as f32 / 1000.;
            self.current = node.parent;
        }
        self.last = now;
        Some(())
    }

    /// Clear counts and time while keeping the profile tree. All sample
    /// scopes must be closed first.
    pub fn reset(&mut self, now: u64) -> Option<()> {
        if now < self.last || self.current != 0 {
            return None;
        }
        for node in &mut self.nodes {
            node.calls = 0;
            node.elapsed = 0.;
        }
        self.nodes[0].calls = 1;
        self.frames = 0;
        self.origin = now;
        self.last = now;
        Some(())
    }

    /// Discard child nodes without changing elapsed time or the frame count.
    pub fn clear_nodes(&mut self) -> Option<()> {
        if self.current != 0 {
            return None;
        }
        self.nodes.truncate(1);
        self.nodes[0].children = Vec::new();
        Some(())
    }

    pub fn increment_frame(&mut self) -> Option<()> {
        self.frames = self.frames.checked_add(1)?;
        Some(())
    }

    pub fn frames(&self) -> u32 {
        self.frames
    }

    pub fn elapsed_ms(&self, now: u64) -> Option<f32> {
        (now >= self.last).then(|| (now - self.origin) as f32 / 1000.)
    }

    /// Depth-first traversal without relying on the native or Wasm call stack.
    pub fn entries(&self) -> impl Iterator<Item = ProfileEntry<'_>> {
        let mut stack = vec![(0, 0)];
        std::iter::from_fn(move || {
            let (id, depth) = stack.pop()?;
            let node = &self.nodes[id];
            stack.extend(node.children.iter().map(|&child| (child, depth + 1)));
            Some(node.entry(depth))
        })
    }
}

/// Independent read-only traversal of a profiler. A cursor selects a parent
/// and one of its children, with the newest child at index zero.
#[derive(Clone, Copy, Debug)]
pub struct ProfileCursor<'a> {
    tree: &'a Profiler,
    parent: usize,
    depth: usize,
    index: usize,
}

impl Profiler {
    pub fn cursor(&self) -> ProfileCursor<'_> {
        ProfileCursor {
            tree: self,
            parent: 0,
            depth: 0,
            index: 0,
        }
    }

    /// Print a tree using Chrono's inclusive timings and per-frame averages.
    /// Returns the report instead of writing to process stdout.
    pub fn dump(&self, now: u64) -> Option<String> {
        self.cursor().dump(now, 0)
    }

    /// Start a sample which stops automatically when its guard leaves scope.
    /// Supply a monotonic clock in microseconds.
    pub fn sample<'a>(
        &'a mut self,
        name: &str,
        clock: &'a mut dyn FnMut() -> u64,
    ) -> Option<ProfileSample<'a>> {
        self.start(name, clock())?;
        Some(ProfileSample { tree: self, clock })
    }
}

/// Scope guard for a named timing sample. An invalid backward end tick
/// is clamped to the latest accepted tick so the scope always closes.
#[must_use]
pub struct ProfileSample<'a> {
    tree: &'a mut Profiler,
    clock: &'a mut dyn FnMut() -> u64,
}

impl ProfileSample<'_> {
    pub fn sample(&mut self, name: &str) -> Option<ProfileSample<'_>> {
        self.tree.sample(name, self.clock)
    }
}

impl Drop for ProfileSample<'_> {
    fn drop(&mut self) {
        let tick = (self.clock)().max(self.tree.last);
        self.tree.stop(tick);
    }
}

impl Node {
    fn entry(&self, depth: usize) -> ProfileEntry<'_> {
        ProfileEntry {
            name: &self.name,
            depth,
            calls: self.calls,
            milliseconds: self.elapsed,
        }
    }
}

impl<'a> ProfileCursor<'a> {
    pub fn is_root(&self) -> bool {
        self.parent == 0
    }
    pub fn first(&mut self) {
        self.index = 0;
    }
    pub fn advance(&mut self) {
        if !self.is_done() {
            self.index += 1;
        }
    }
    pub fn is_done(&self) -> bool {
        self.index >= self.tree.nodes[self.parent].children.len()
    }
    pub fn parent(&self) -> ProfileEntry<'a> {
        self.tree.nodes[self.parent].entry(self.depth)
    }
    fn child_id(&self, index: usize) -> Option<usize> {
        self.tree.nodes[self.parent]
            .children
            .iter()
            .rev()
            .nth(index)
            .copied()
    }
    pub fn current(&self) -> Option<ProfileEntry<'a>> {
        Some(self.tree.nodes[self.child_id(self.index)?].entry(self.depth + 1))
    }
    /// Descend by absolute child index. Chrono leaves the cursor exhausted
    /// under the same parent if the requested index is out of range.
    pub fn enter_child(&mut self, index: usize) -> bool {
        let Some(id) = self.child_id(index) else {
            self.index = self.tree.nodes[self.parent].children.len();
            return false;
        };
        self.parent = id;
        self.depth += 1;
        self.first();
        true
    }
    pub fn enter_parent(&mut self) {
        self.parent = self.tree.nodes[self.parent].parent;
        self.depth = self.depth.saturating_sub(1);
        self.first();
    }

    /// Format this parent's subtree. Limit indentation and total output so
    /// construction of deeply nested profiles cannot exhaust Wasm memory.
    pub fn dump(&self, now: u64, spacing: usize) -> Option<String> {
        use std::fmt::Write;
        const LIMIT: usize = 16 * 1024 * 1024;
        let root_time = self.tree.elapsed_ms(now)?;
        let mut output = String::new();
        let mut pending = vec![(self.parent, spacing)];
        while let Some((id, spaces)) = pending.pop() {
            let node = &self.tree.nodes[id];
            if node.children.is_empty() {
                continue;
            }
            if spaces > 4096
                || output
                    .len()
                    .checked_add(spaces)?
                    .checked_add(node.name.len())?
                    > LIMIT
            {
                return None;
            }
            let indent = ".".repeat(spaces);
            let time = if id == 0 { root_time } else { node.elapsed };
            let fraction = |value: f32| {
                if time > f32::EPSILON {
                    value / time * 100.
                } else {
                    0.
                }
            };
            writeln!(output, "{indent}----------------------------------").ok()?;
            writeln!(
                output,
                "{indent}Profiling: {} (total running time: {time:.3} ms) ---",
                node.name
            )
            .ok()?;
            let mut sum = 0_f32;
            for (i, &child) in node.children.iter().rev().enumerate() {
                let sample = &self.tree.nodes[child];
                if output
                    .len()
                    .checked_add(spaces)?
                    .checked_add(sample.name.len())?
                    > LIMIT
                {
                    return None;
                }
                sum += sample.elapsed;
                let average = if self.tree.frames == 0 {
                    if sample.elapsed == 0. {
                        "-nan".into()
                    } else {
                        "inf".into()
                    }
                } else {
                    format!(
                        "{:.3}",
                        f64::from(sample.elapsed) / f64::from(self.tree.frames)
                    )
                };
                writeln!(
                    output,
                    "{indent}{i} -- {} ({:.2} %) :: {average} ms / frame ({} calls)",
                    sample.name,
                    fraction(sample.elapsed),
                    sample.calls
                )
                .ok()?;
            }
            if time < sum {
                output.push_str("what's wrong\n");
            }
            let other = time - sum;
            writeln!(
                output,
                "{indent}Unaccounted: ({:.3} %) :: {other:.3} ms",
                fraction(other)
            )
            .ok()?;
            if output.len() > LIMIT {
                return None;
            }
            pending.extend(node.children.iter().map(|&child| (child, spaces + 3)));
        }
        Some(output)
    }

    // The ABI stores only three indices in the caller. Never put a pointer
    // or a borrow into JS memory. Node ids remain stable until clear_nodes.
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn restore(
        tree: &'a Profiler,
        parent: usize,
        depth: usize,
        index: usize,
    ) -> Option<Self> {
        let node = tree.nodes.get(parent)?;
        (index <= node.children.len() && depth < tree.nodes.len()).then_some(Self {
            tree,
            parent,
            depth,
            index,
        })
    }
    #[cfg(target_arch = "wasm32")]
    pub(crate) fn indices(&self) -> [usize; 3] {
        [self.parent, self.depth, self.index]
    }
}
