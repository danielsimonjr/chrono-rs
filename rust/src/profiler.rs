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
            Some(ProfileEntry {
                name: &node.name,
                depth,
                calls: node.calls,
                milliseconds: node.elapsed,
            })
        })
    }
}
