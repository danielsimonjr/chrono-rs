//! `ChParserCfdYAML` and `ChParserFsiYAML`: one parser of a fluid file or of an FSI wrapper per Wasm instance
//! (`mbs_yaml::fluid`). Text goes through the input buffer with NUL between fields, numbers through the number buffer. A call
//! that can be refused returns minus the length of the message, which the input buffer then holds. The systems that the parser
//! creates go to the slots of `sph_run` and `tdpf`, whose exports step and read them.
use super::geometry::{DATA, INPUT};
use super::rig_parser::{answer, read_scene};
use super::yaml_parser::{give, output_file, texts};
use super::{sph_run, tdpf};
use crate::mbs_yaml::fluid::{CoupledRef, CoupledSystem, FluidParser, FluidSystem, FsiParser};
use crate::mbs_yaml::fsi::FluidType;
use crate::mbs_yaml::parser::MAX_NAME;
use crate::mbs_yaml::sph::ReadOptions;
use crate::mbs_yaml::ParserYaml;
use std::cell::RefCell;
use std::collections::BTreeMap;

/// Most bytes of the data files of one parser together.
const MAX_DATA: usize = 8 << 20;
/// Most data files of one parser.
const MAX_FILES: usize = 16;

enum Front {
    Fluid(Box<FluidParser>),
    Fsi(Box<FsiParser>),
}

struct Loaded {
    front: Front,
    /// The hydrodynamic files and elevation records of the caller by the names in the YAML files.
    data: BTreeMap<String, Vec<u8>>,
}

thread_local! {
    static LOADED: RefCell<Option<Loaded>> = const { RefCell::new(None) };
}

/// The base class of the parser, for the exports of `yaml_parser`.
pub(super) fn with_base<T>(f: impl FnOnce(&mut ParserYaml) -> T) -> Option<T> {
    LOADED.with_borrow_mut(|l| {
        Some(f(match &mut l.as_mut()?.front {
            Front::Fluid(p) => p.parser_mut(),
            Front::Fsi(p) => p.parser_mut(),
        }))
    })
}

fn call(f: impl FnOnce(&mut Loaded) -> Result<usize, String>) -> isize {
    answer(LOADED.with_borrow_mut(|l| f(l.as_mut().ok_or("no parser is loaded")?)))
}

fn fsi(l: &mut Loaded) -> Result<&mut FsiParser, String> {
    match &mut l.front {
        Front::Fsi(p) => Ok(p),
        Front::Fluid(_) => Err("not the parser of an FSI wrapper".into()),
    }
}

/// The parser of the files of [read_scene]: a fluid file, or with `wrapper` an FSI wrapper. Returns 0; a refusal keeps the
/// parser of before.
#[no_mangle]
pub extern "C" fn fluid_parser_load(wrapper: bool, compiled_quirks: bool) -> isize {
    let options = ReadOptions { compiled_quirks };
    let made = read_scene(|text, read, reference, exists| {
        if wrapper {
            let p = FsiParser::load(text, read, reference, exists, options);
            p.map(|p| Front::Fsi(Box::new(p)))
        } else {
            FluidParser::load("fluid.yaml", text, read, options).map(|p| Front::Fluid(Box::new(p)))
        }
        .map_err(|e| e.to_string())
    });
    answer(made.map(|(front, _)| {
        let data = BTreeMap::new();
        LOADED.set(Some(Loaded { front, data }));
        0
    }))
}

/// Give the parser a data file, `name NUL bytes` in the input buffer, which this call empties. Returns the count of files.
#[no_mangle]
pub extern "C" fn fluid_parser_data() -> isize {
    let mut input = INPUT.take();
    call(|l| {
        let end = input.iter().position(|b| *b == 0).ok_or("no file name")?;
        let name = std::str::from_utf8(&input[..end]).map_err(|e| e.to_string())?;
        let name = name.to_owned();
        input.drain(..=end);
        let others = l.data.iter().filter(|f| *f.0 != name);
        let (count, size) = others.fold((1, input.len()), |(n, s), f| (n + 1, s + f.1.len()));
        if count > MAX_FILES || size > MAX_DATA || name.len() > MAX_NAME {
            return Err("more than 16 data files or 8 MiB".into());
        }
        l.data.insert(name, input);
        Ok(count)
    })
}

/// `GetFluidSystemType` or `GetType` (0 SPH, 1 TDPF), `OutputEnabled`, `VisualizationEnabled`, and for a wrapper the next output
/// frames of its two phases and the co-simulation step (s). Returns 6.
#[no_mangle]
pub extern "C" fn fluid_parser_info() -> isize {
    call(|l| {
        let kind = |t: FluidType| f64::from(u8::from(t == FluidType::Tdpf));
        let flag = |b: bool| f64::from(u8::from(b));
        DATA.set(match &l.front {
            Front::Fluid(p) => {
                let base = p.parser();
                let (output, render) = (base.output_enabled(), base.visual.render);
                vec![kind(p.kind()), flag(output), flag(render), 0., 0., 0.]
            }
            Front::Fsi(p) => {
                let [mbs, fluid] = p.frames();
                vec![
                    kind(p.cfd_parser().kind()),
                    flag(p.output_enabled()),
                    flag(p.visualization_enabled()),
                    f64::from(mbs),
                    f64::from(fluid),
                    p.description().step,
                ]
            }
        });
        Ok(6)
    })
}

/// `CreateFsiSystem` of a wrapper, or `CreateFsiProblemSPH` or `CreateFsiSystemTDPF` with `bodies` bodies of a fluid file. The new
/// system replaces that of the SPH or TDPF exports. Returns its count of markers, wave components, or floating bodies.
#[no_mangle]
pub extern "C" fn fluid_parser_create(bodies: usize) -> isize {
    call(|l| {
        let files = |name: &str| l.data.get(name).cloned();
        Ok(match &mut l.front {
            Front::Fluid(p) => match p.create(bodies, &files).map_err(|e| e.to_string())? {
                FluidSystem::Sph(s) => sph_run::put_fluid(*s) as usize,
                FluidSystem::Tdpf(m) => {
                    let n = m.wave().components.len();
                    tdpf::HYDRO.set(Some(*m));
                    tdpf::FLOATING.set(None);
                    n
                }
            },
            Front::Fsi(p) => match p.create_fsi_system(&files).map_err(|e| e.to_string())? {
                CoupledSystem::Sph(s) => sph_run::put_coupled(*s) as usize,
                CoupledSystem::Tdpf(s) => {
                    let n = s.bodies.len();
                    tdpf::HYDRO.set(None);
                    tdpf::FLOATING.set(Some(s.system));
                    n
                }
            },
        })
    })
}

/// `f` on the parser and the system of [fluid_parser_create].
fn on_system<T>(
    p: &mut FsiParser,
    f: impl FnOnce(&mut FsiParser, CoupledRef) -> Result<T, String>,
) -> Result<T, String> {
    let done = match p.cfd_parser().kind() {
        FluidType::Sph => sph_run::coupled(|s| f(p, CoupledRef::Sph(s))),
        FluidType::Tdpf => {
            tdpf::FLOATING.with_borrow(|s| s.as_ref().map(|s| f(p, CoupledRef::Tdpf(s))))
        }
    };
    done.ok_or("the system is not created")?
}

/// `GetMultibodySystem`: the time (s), then per body position (m), rotation (w, x, y, z), velocity (m/s) and angular velocity
/// (rad/s) in absolute axes, in the number buffer. Returns the count.
#[no_mangle]
pub extern "C" fn fluid_parser_multibody() -> isize {
    call(|l| {
        on_system(fsi(l)?, |p, coupled| {
            // The rigid solver uses principal axes. Report the declared COM rotation
            // for full tensors, retaining the solver's world linear and angular rates.
            let com: Vec<_> = if matches!(coupled, CoupledRef::Tdpf(_)) {
                p.description()
                    .mbs
                    .bodies
                    .iter()
                    .map(|(_, spec)| {
                        (spec.inertia_products != crate::math::Vec3::ZERO)
                            .then_some(spec.com.rotation)
                    })
                    .collect()
            } else {
                Vec::new()
            };
            let system = p.multibody_system(coupled).ok_or("not this system")?;
            let mut out = vec![system.time()];
            for id in 0.. {
                let Some(b) = system.body(id) else { break };
                let (p, v, w) = (b.position, b.velocity, b.angular_velocity);
                let q = match coupled {
                    CoupledRef::Sph(s) => {
                        s.com_rotation(id).ok_or("missing SPH multibody state")?
                    }
                    CoupledRef::Tdpf(_) => match com.get(id) {
                        Some(Some(rot)) => b.reference_moving_frame().frame.rotation * *rot,
                        _ => b.orientation,
                    },
                };
                out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
            }
            let size = out.len();
            DATA.set(out);
            Ok(size)
        })
    })
}

/// World position and velocity of a mechanical cable node, in m and m/s.
/// Both indices start at zero, independently of the registered fluid meshes.
#[no_mangle]
pub extern "C" fn fluid_parser_cable_node(mesh: usize, node: usize) -> isize {
    call(|l| {
        on_system(fsi(l)?, |p, coupled| {
            let system = p.multibody_system(coupled).ok_or("not this system")?;
            let (x, v) = system
                .mesh(mesh)
                .and_then(|m| m.node(node))
                .ok_or("no such cable node")?;
            let mut out = x.get(..3).ok_or("invalid node position")?.to_vec();
            out.extend_from_slice(v.get(..3).ok_or("invalid node velocity")?);
            DATA.set(out);
            Ok(6)
        })
    })
}

/// `SetVerbose` of the three parsers of a wrapper.
#[no_mangle]
pub extern "C" fn fluid_parser_set_verbose(verbose: bool) -> isize {
    call(|l| {
        fsi(l)?.set_verbose(verbose);
        Ok(0)
    })
}

/// `SetOutputDir` of a wrapper: the directory in the input buffer, with the answer whether it exists. The result is the length
/// of the terminal text, then `NUL directory` for each directory to create.
#[no_mangle]
pub extern "C" fn fluid_parser_set_output_dir(is_directory: bool) -> isize {
    let dir = texts::<1>(MAX_NAME);
    call(|l| {
        let [dir] = dir.ok_or("the directory name is not text or too long")?;
        let set = fsi(l)?.set_output_dir(&dir, |_| is_directory);
        let set = set.map_err(|e| e.to_string())?;
        let mut fields = vec![set.text];
        fields.extend(set.create);
        // One more byte: the text can be empty.
        Ok(1 + give(fields.join("\0").into_bytes()) as usize)
    })
}

/// `Output(time)` of a wrapper: the frames that the multibody and the fluid phase wrote, or -1, in the number buffer. Returns 2.
#[no_mangle]
pub extern "C" fn fluid_parser_output(time: f64) -> isize {
    call(|l| {
        on_system(fsi(l)?, |p, coupled| {
            let frames = p.output(time, coupled).map_err(|e| e.to_string())?;
            DATA.set(frames.map(|f| f64::from(f.unwrap_or(-1))).into());
            Ok(2)
        })
    })
}

/// `WriteOutput` of the parser of a fluid file: 1, or 0 without output.
#[no_mangle]
pub extern "C" fn fluid_parser_write_output() -> isize {
    call(|l| match &mut l.front {
        Front::Fluid(p) => Ok(usize::from(p.write_output())),
        Front::Fsi(_) => Err("not the parser of a fluid file".into()),
    })
}

/// The output file of a phase of a wrapper (0 the wrapper, 1 the multibody file, 2 the fluid file) as `name NUL contents`: its
/// length, 0 before the first write, or -1 without such a phase or when the contents pass a limit of the writer.
#[no_mangle]
pub extern "C" fn fluid_parser_output_file(phase: usize) -> isize {
    LOADED.with_borrow_mut(|l| {
        let p = l.as_mut().and_then(|l| fsi(l).ok());
        p.and_then(|p| p.output_parser(phase).map(output_file))
            .unwrap_or(-1)
    })
}

/// [FsiParser::set_frames].
#[no_mangle]
pub extern "C" fn fluid_parser_set_frames(mbs: i32, fluid: i32) -> isize {
    call(|l| match fsi(l)?.set_frames([mbs, fluid]) {
        true => Ok(0),
        false => Err("a frame is negative".into()),
    })
}
