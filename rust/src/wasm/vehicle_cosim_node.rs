//! Wasm exports of the parts that every vehicle co-simulation node shares
//! (`ChVehicleCosimBaseNode`): names, output paths, the render clock, the
//! progress bar and the geometry messages, and the bypass tire. Text comes
//! back in the buffer of [super::vehicle_cosim::cosim_bytes], numbers in DATA.
use super::geometry::{DATA, INPUT};
use super::vehicle_cosim::put_bytes;
use crate::vehicle_cosim::base_node::{
    progress_bar, NodeFolders, RenderClock, TerrainGroup, MAX_RANKS,
};
use crate::vehicle_cosim::{
    output_filename, BypassTire, Census, CosimGeometry, GeometryReader, InterfaceType, Message,
    NodeType, Rank, Tire, TireNode, TireType,
};
use std::cell::RefCell;

/// Most numbers of a geometry list, and most bytes of its frames divided by 8.
pub(super) const MAX_GEOMETRY_NUMBERS: usize = 1 << 20;
/// Largest number of digits of an output file name.
const MAX_DIGITS: usize = 64;

thread_local! {
    static CLOCK: RefCell<RenderClock> = RefCell::new(RenderClock::default());
}

fn put_text(text: &str) -> usize {
    put_bytes(text.as_bytes().to_vec())
}

/// The NUL-separated texts of INPUT, exactly `N`.
fn texts<const N: usize>() -> Option<[String; N]> {
    INPUT.with_borrow(|b| {
        if b.len() > N * (crate::vehicle_cosim::base_node::MAX_NAME_BYTES + 1) {
            return None;
        }
        let text = std::str::from_utf8(b).ok()?;
        let parts: Vec<String> = text.split('\0').map(String::from).collect();
        parts.try_into().ok()
    })
}

/// The doubles of INPUT, at most [MAX_GEOMETRY_NUMBERS].
pub(super) fn input_numbers() -> Option<Vec<f64>> {
    INPUT.with_borrow(|b| {
        let (words, rest) = b.as_chunks::<8>();
        (rest.is_empty() && words.len() <= MAX_GEOMETRY_NUMBERS)
            .then(|| words.iter().map(|w| f64::from_le_bytes(*w)).collect())
    })
}

/// `GetNodeTypeString` of a node type code (0 wheeled MBS, 1 tracked MBS, 2
/// terrain, 3 tire); returns its length, 0 for another code.
#[no_mangle]
pub extern "C" fn cosim_node_type_name(code: i32) -> usize {
    [
        NodeType::MbsWheeled,
        NodeType::MbsTracked,
        NodeType::Terrain,
        NodeType::Tire,
    ]
    .into_iter()
    .find(|t| t.code() == code)
    .map_or(0, |t| put_text(t.as_str()))
}

/// `IsCosimNode` of `rank` in a run with the node type codes (i32 per rank)
/// in INPUT: 1 or 0, or -2 for a run that `Initialize` aborts, a rank
/// outside it and more than 65,536 ranks.
#[no_mangle]
pub extern "C" fn cosim_is_cosim_node(rank: u32) -> i32 {
    let types: Vec<i32> = INPUT.with_borrow(|b| {
        let words = b.as_chunks::<4>().0;
        let words = if words.len() > MAX_RANKS as usize {
            &[]
        } else {
            words
        };
        words.iter().map(|w| i32::from_le_bytes(*w)).collect()
    });
    let kind = match types.get(rank as usize) {
        Some(0) => NodeType::MbsWheeled,
        Some(1) => NodeType::MbsTracked,
        Some(2) => NodeType::Terrain,
        Some(3) => NodeType::Tire,
        _ => return -2,
    };
    Census::new(&types).map_or(-2, |c| i32::from(c.is_cosim_node(rank, kind)))
}

/// The ranks of the terrain communicator of `InitializeFramework(num_tires)`
/// in DATA; returns their number, 0 for a world with too few or more than
/// 65536 ranks.
#[no_mangle]
pub extern "C" fn cosim_terrain_ranks(world_size: u32, num_tires: u32) -> usize {
    let Some(group) = TerrainGroup::new(world_size, num_tires) else {
        return 0;
    };
    let ranks: Vec<f64> = group.ranks().iter().map(|&r| f64::from(r)).collect();
    let n = ranks.len();
    DATA.set(ranks);
    n
}

/// `IsFrameworkInitialized` on `rank` after that initialization, 1 or 0, or
/// -2 for a refused world or a rank outside it.
#[no_mangle]
pub extern "C" fn cosim_framework_initialized(
    world_size: u32,
    num_tires: u32,
    rank: u32,
    compiled_quirks: bool,
) -> i32 {
    match TerrainGroup::new(world_size, num_tires) {
        Some(g) if rank < world_size => i32::from(g.is_initialized(rank, compiled_quirks)),
        _ => -2,
    }
}

/// `OutputFilename` of the texts dir, root and extension in INPUT, separated
/// by NUL bytes; returns the length of the path, 0 for other input or more
/// than 64 digits.
#[no_mangle]
pub extern "C" fn cosim_output_filename(frame: i32, digits: u32, compiled_quirks: bool) -> usize {
    let digits = digits as usize;
    match texts::<3>() {
        Some([dir, root, ext]) if digits <= MAX_DIGITS => put_text(&output_filename(
            &dir,
            &root,
            &ext,
            frame,
            digits,
            compiled_quirks,
        )),
        _ => 0,
    }
}

/// The paths of `SetOutDir` for the texts folder, node name and suffix in
/// INPUT, separated by NUL bytes: node, simulation, visualization and images
/// folder and the results file, separated by NUL bytes. Returns the length,
/// 0 for other input.
#[no_mangle]
pub extern "C" fn cosim_node_folders() -> usize {
    let folders = texts::<3>().and_then(|[dir, name, suffix]| {
        let f = NodeFolders::new(&dir, &name, &suffix)?;
        Some([f.node, f.simulation, f.visualization, f.images, f.results].join("\0"))
    });
    folders.map_or(0, |t| put_text(&t))
}

/// The text of `ProgressBar(x, n, w)`; returns its length plus one, so 1
/// where the C++ prints nothing, and 0 for a refused input.
#[no_mangle]
pub extern "C" fn cosim_progress_bar(x: u32, n: u32, w: u32) -> usize {
    progress_bar(x, n, w).map_or(0, |t| put_text(&t) + 1)
}

/// Start the render clock of a node again, without visualization.
#[no_mangle]
pub extern "C" fn cosim_clock_reset() {
    CLOCK.set(RenderClock::default());
}

/// `EnableRuntimeVisualization(render_fps, save_images)`; false for a rate
/// that is not finite, with the clock unchanged.
#[no_mangle]
pub extern "C" fn cosim_clock_enable(render_fps: f64, save_images: bool) -> bool {
    CLOCK.with_borrow_mut(|c| c.enable(render_fps, save_images))
}

/// `Render(step_size)`: 1 when the node renders at this step, 0 when not,
/// each plus 2 with images written; -3 for an invalid step, with the clock
/// unchanged.
#[no_mangle]
pub extern "C" fn cosim_clock_render(step_size: f64) -> i32 {
    CLOCK.with_borrow_mut(|c| {
        c.render(step_size).map_or(-3, |now| {
            i32::from(now) + 2 * i32::from(now && c.writes_images())
        })
    })
}

const TIRE_TYPES: [TireType; 4] = [
    TireType::Rigid,
    TireType::Flexible,
    TireType::Bypass,
    TireType::Unknown,
];

/// `GetTireTypeAsString` of a tire type code (0 RIGID, 1 FLEXIBLE, 2 BYPASS,
/// 3 UNKNOWN), "UNKNOWN" for BYPASS with `compiled_quirks`; returns its
/// length, 0 for another code.
#[no_mangle]
pub extern "C" fn cosim_tire_type_name(code: u32, compiled_quirks: bool) -> usize {
    TIRE_TYPES
        .get(code as usize)
        .map_or(0, |t| put_text(t.as_str(compiled_quirks)))
}

/// Tire type code of the text in INPUT: `GetTireTypeFromString`, or
/// `GetTireTypeFromSpecfile` with `spec`; -3 for a text that is not UTF-8 or
/// above 64 KiB. The names are those of [cosim_tire_type_name].
#[no_mangle]
pub extern "C" fn cosim_tire_type(spec: bool, compiled_quirks: bool) -> i32 {
    INPUT.with_borrow(|b| {
        if b.len() > crate::vehicle_cosim::MAX_SPEC_BYTES {
            return -3;
        }
        let Ok(text) = std::str::from_utf8(b) else {
            return -3;
        };
        let t = if spec {
            TireType::from_spec(text)
        } else {
            TireType::from_name(text, compiled_quirks)
        };
        TIRE_TYPES
            .iter()
            .position(|&k| k == t)
            .map_or(-3, |k| k as i32)
    })
}

/// `SendGeometry` from `source` to `dest` of the geometry list in INPUT
/// (doubles, see `CosimGeometry::to_numbers`): the frames of the messages,
/// each after its length as a u32. Returns the length, 0 for a list that is
/// no geometry, has numbers left over or is above 2^20 numbers.
#[no_mangle]
pub extern "C" fn cosim_geometry_send(source: u32, dest: u32) -> usize {
    let frames = input_numbers().and_then(|n| {
        let (g, rest) = CosimGeometry::from_numbers(&n).ok()?;
        let messages = rest.is_empty().then(|| g.encode(source, dest).ok())??;
        let mut out = Vec::new();
        for m in messages {
            let frame = m.encode();
            out.extend(u32::try_from(frame.len()).ok()?.to_le_bytes());
            out.extend(frame);
        }
        Some(out)
    });
    frames.map_or(0, put_bytes)
}

/// `RecvGeometry(source)` of the frames in INPUT, each after its length as a
/// u32: the geometry list in DATA. Returns the number of numbers, 0 for a
/// frame that does not answer the posted receive, a missing or left over
/// frame or more than 8 MiB.
#[no_mangle]
pub extern "C" fn cosim_geometry_recv(source: u32) -> usize {
    let numbers = INPUT.with_borrow(|b| {
        if b.len() > 8 * MAX_GEOMETRY_NUMBERS {
            return None;
        }
        let mut reader = GeometryReader::new(source as Rank);
        let mut rest = &b[..];
        while reader.want().is_some() {
            let (head, tail) = rest.split_at_checked(4)?;
            let n = u32::from_le_bytes(head.try_into().ok()?);
            let (frame, tail) = tail.split_at_checked(n as usize)?;
            reader.accept(&Message::decode(source, 0, frame)?).ok()?;
            rest = tail;
        }
        rest.is_empty()
            .then(|| reader.finish()?.to_numbers().ok())?
    });
    numbers.map_or(0, |v| {
        let n = v.len();
        DATA.set(v);
        n
    })
}

/// `ChVehicleCosimTireNodeBypass(index, mass, radius, width)` (kg, m): rank,
/// interface (0 BODY, 1 MESH), tire mass, radius, width and the geometry list
/// that the node sends, in DATA. Returns the number of numbers, 0 for values
/// that are not finite.
#[no_mangle]
pub extern "C" fn cosim_bypass_tire(index: u32, mass: f64, radius: f64, width: f64) -> usize {
    let numbers = BypassTire::new(mass, radius, width).and_then(|tire| {
        let node = TireNode::new(tire, index)?;
        let (t, rank) = (
            &node.physics,
            crate::vehicle_cosim::Participant::rank(&node),
        );
        let interface = f64::from(u8::from(t.interface() == InterfaceType::Mesh));
        let mut out = vec![f64::from(rank), interface, t.mass(), t.radius(), t.width()];
        out.extend(t.geometry().to_numbers().ok()?);
        Some(out)
    });
    numbers.map_or(0, |v| {
        let n = v.len();
        DATA.set(v);
        n
    })
}
