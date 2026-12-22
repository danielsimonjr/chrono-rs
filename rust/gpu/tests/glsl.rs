//! The GLSL of the WebGL2 driver is a translation of `render.wgsl`. This test makes it again and
//! fails on a stale copy. Run it with `CHRONO_WRITE_GLSL=1` after a change of the shader.
use chrono_gpu::render::SOURCE;
use chrono_rs::render::scene::Pipeline;
use naga::{
    back::glsl::{Options, PipelineOptions, Version, Writer, WriterFlags},
    proc::BoundsCheckPolicies,
    valid::{Capabilities, ValidationFlags, Validator},
    ShaderStage,
};
use std::{collections::BTreeMap, fmt::Write};

fn module() -> String {
    let module = naga::front::wgsl::parse_str(SOURCE).unwrap();
    // No capability beyond the WebGPU core.
    let info = Validator::new(ValidationFlags::all(), Capabilities::empty())
        .validate(&module)
        .unwrap();
    let mut entries = BTreeMap::from([
        ("vs_copy", ShaderStage::Vertex),
        ("fs_copy", ShaderStage::Fragment),
    ]);
    for state in Pipeline::ALL.map(Pipeline::state) {
        entries.insert(state.vertex, ShaderStage::Vertex);
        if let Some(fragment) = state.fragment {
            entries.insert(fragment, ShaderStage::Fragment);
        }
    }
    let options = Options {
        version: Version::new_gles(300),
        // Reverse Y and map the depth to [-1, 1]. The first row of an image then is the top row,
        // as in WebGPU.
        writer_flags: WriterFlags::ADJUST_COORDINATE_SPACE,
        ..Options::default()
    };
    let mut out = String::from(
        "// Generated from rust/gpu/shaders/render.wgsl by rust/gpu/tests/glsl.rs. Do not edit.\n\
         // Each entry point has its source, its uniform blocks and its samplers with the group\n\
         // and the binding of the WGSL resource.\nexport const glsl = {\n",
    );
    for (name, shader_stage) in entries {
        let mut source = String::new();
        let pipeline = PipelineOptions {
            shader_stage,
            entry_point: name.into(),
            multiview: None,
        };
        let reflection = Writer::new(
            &mut source,
            &module,
            &info,
            &options,
            &pipeline,
            BoundsCheckPolicies::default(),
        )
        .unwrap()
        .write()
        .unwrap();
        let place = |handle: naga::Handle<naga::GlobalVariable>| {
            let binding = module.global_variables[handle].binding.as_ref().unwrap();
            [binding.group, binding.binding]
        };
        let blocks: BTreeMap<_, _> = reflection
            .uniforms
            .iter()
            .map(|(&handle, name)| (name.clone(), place(handle)))
            .collect();
        let samplers: BTreeMap<_, _> = reflection
            .texture_mapping
            .iter()
            .map(|(name, map)| (name.clone(), place(map.texture)))
            .collect();
        assert!(!source.contains(['`', '\\', '$']));
        write!(
            out,
            "    {name}: {{\n        blocks: {},\n        samplers: {},\n        source: `{source}`,\n    }},\n",
            object(&blocks),
            object(&samplers)
        )
        .unwrap();
    }
    out + "};\n"
}

fn object(map: &BTreeMap<String, [u32; 2]>) -> String {
    let entries = map
        .iter()
        .map(|(name, [group, binding])| format!("{name}: [{group}, {binding}]"));
    let entries: Vec<_> = entries.collect();
    if entries.is_empty() {
        "{}".into()
    } else {
        format!("{{ {} }}", entries.join(", "))
    }
}

#[test]
fn webgl_shaders_are_current() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../web/render-glsl.mjs");
    let code = module();
    if std::env::var("CHRONO_WRITE_GLSL").is_ok_and(|v| v == "1") {
        std::fs::write(path, &code).unwrap();
    }
    let stored = std::fs::read_to_string(path).unwrap_or_default();
    assert!(
        stored.replace("\r\n", "\n") == code,
        "rust/web/render-glsl.mjs is stale. Run this test with CHRONO_WRITE_GLSL=1."
    );
}
