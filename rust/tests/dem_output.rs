//! Output settings and particle files of `ChSystemDem`: the
//! `CHDEM_VERBOSITY`, `CHDEM_MESH_VERBOSITY`, `CHDEM_OUTPUT_MODE` and
//! `CHDEM_OUTPUT_FLAGS` enums of ChDemDefines.h with their defaults,
//! `GET_OUTPUT_SETTING`, the `*_PRINTF` guards and `WriteParticleFile` in
//! CSV (six significant digits, f32 positions) and raw f32 form. Exact.
use chrono_rs::{
    dem::{
        output::{
            output_setting, MeshVerbosity, Message, OutputMode, Verbosity, ABSV,
            ANG_VEL_COMPONENTS, FIXITY, FORCE_COMPONENTS, VEL_COMPONENTS,
        },
        Dem, Friction,
    },
    math::Vec3,
};

fn system() -> Dem {
    let mut d = Dem::new(
        0.5,
        2.,
        1e3,
        0.,
        Vec3::new(0., 0., -9.81),
        Vec3::new(-5., -5., 0.),
        Vec3::new(5., 5., 5.),
    )
    .unwrap();
    d.add_particle(Vec3::new(0.1, 0.2, 0.3), Vec3::new(3., 4., 0.))
        .unwrap();
    d.add_particle(Vec3::new(1. / 3., 2., 1e-5), Vec3::ZERO)
        .unwrap();
    d
}

#[test]
fn enums_flags_and_defaults_match_dem_defines() {
    assert_eq!(
        [
            Verbosity::Quiet as u8,
            Verbosity::Info as u8,
            Verbosity::Metrics as u8
        ],
        [0, 1, 2]
    );
    assert_eq!(
        [MeshVerbosity::Quiet as u8, MeshVerbosity::Info as u8],
        [0, 1]
    );
    let modes = [
        OutputMode::Csv,
        OutputMode::Binary,
        OutputMode::Hdf5,
        OutputMode::None,
    ];
    assert_eq!(modes.map(|m| m as u8), [0, 1, 2, 3]);
    assert_eq!(
        [
            ABSV,
            VEL_COMPONENTS,
            FIXITY,
            ANG_VEL_COMPONENTS,
            FORCE_COMPONENTS
        ],
        [1, 2, 4, 8, 16]
    );
    assert!(output_setting(ABSV | FIXITY, FIXITY));
    assert!(!output_setting(ABSV | FIXITY, VEL_COMPONENTS));
    let mut d = system();
    assert_eq!(d.verbosity(), Verbosity::Info);
    assert_eq!(d.mesh_verbosity(), MeshVerbosity::Quiet);
    assert_eq!(d.output_mode(), OutputMode::Csv);
    assert_eq!(d.output_flags(), ABSV);
    // INFO_PRINTF, METRICS_PRINTF, MESH_INFO_PRINTF and CONDITIONAL_PRINTF.
    let q = MeshVerbosity::Quiet;
    assert!(Verbosity::Info.prints(q, Message::Info));
    assert!(!Verbosity::Info.prints(q, Message::Metrics));
    assert!(Verbosity::Metrics.prints(q, Message::Info));
    assert!(!Verbosity::Quiet.prints(q, Message::Info));
    assert!(!Verbosity::Metrics.prints(q, Message::MeshInfo));
    assert!(Verbosity::Quiet.prints(MeshVerbosity::Info, Message::MeshInfo));
    assert!(Verbosity::Quiet.prints(q, Message::Conditional(true)));
    assert!(!Verbosity::Metrics.prints(q, Message::Conditional(false)));
    // Settings survive checkpoints; a bit outside the flags is refused.
    d.set_verbosity(Verbosity::Metrics);
    d.set_mesh_verbosity(MeshVerbosity::Info);
    d.set_output_mode(OutputMode::Binary);
    assert!(d.set_output_flags(VEL_COMPONENTS | FIXITY));
    assert!(!d.set_output_flags(32));
    assert_eq!(d.output_flags(), VEL_COMPONENTS | FIXITY);
    let back = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(back.verbosity(), Verbosity::Metrics);
    assert_eq!(back.mesh_verbosity(), MeshVerbosity::Info);
    assert_eq!(back.output_mode(), OutputMode::Binary);
    assert_eq!(back.output_flags(), VEL_COMPONENTS | FIXITY);
    assert_eq!(
        system().checkpoint(),
        Dem::from_checkpoint(&system().checkpoint().unwrap())
            .unwrap()
            .checkpoint()
    );
}

#[test]
fn csv_particle_file_follows_the_flags() {
    let mut d = system();
    let text = String::from_utf8(d.particle_file().unwrap()).unwrap();
    // Default ABSV: f32 positions in six significant digits, then |v|.
    assert_eq!(text, "x,y,z,absv\n0.1,0.2,0.3,5\n0.333333,2,1e-05,0\n");
    assert!(d.set_output_flags(VEL_COMPONENTS | FIXITY | ANG_VEL_COMPONENTS | FORCE_COMPONENTS));
    assert!(d.set_fixed(1, true));
    // Without friction there are no angular velocity columns; before a step
    // the force is -m g.
    let text = String::from_utf8(d.particle_file().unwrap()).unwrap();
    assert_eq!(
        text,
        "x,y,z,vx,vy,vz,fixed,fx,fy,fz\n0.1,0.2,0.3,3,4,0,0,0,0,19.62\n0.333333,2,1e-05,0,0,0,1,0,0,19.62\n"
    );
    assert!(d.set_friction(Friction {
        coefficient: 0.5,
        stiffness: 1.,
        damping: 0.,
    }));
    assert!(d.set_angular_velocity(0, Vec3::new(0.125, 1e7, -2.5)));
    let text = String::from_utf8(d.particle_file().unwrap()).unwrap();
    assert!(text.starts_with(
        "x,y,z,vx,vy,vz,fixed,wx,wy,wz,fx,fy,fz\n0.1,0.2,0.3,3,4,0,0,0.125,1e+07,-2.5,"
    ));
    d.set_output_mode(OutputMode::Hdf5);
    assert_eq!(d.particle_file(), None);
    d.set_output_mode(OutputMode::None);
    assert_eq!(d.particle_file(), Some(Vec::new()));
}

#[test]
fn raw_particle_file_holds_f32_values() {
    let mut d = system();
    d.set_output_mode(OutputMode::Binary);
    assert!(d.set_output_flags(ABSV | VEL_COMPONENTS | FIXITY | FORCE_COMPONENTS));
    let bytes = d.particle_file().unwrap();
    let floats: Vec<f32> = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&c| f32::from_le_bytes(c))
        .collect();
    // Fixity and forces are CSV only.
    assert_eq!(
        floats,
        [
            0.1,
            0.2,
            0.3,
            3.,
            4.,
            0.,
            5.,
            1. / 3.,
            2.,
            1e-5,
            0.,
            0.,
            0.,
            0.
        ]
    );
}

fn empty() -> Dem {
    let mut d = system();
    // The same settings without grains.
    d = Dem::new(
        d.radius(),
        d.mass(),
        1e3,
        0.,
        d.gravity(),
        Vec3::new(-5., -5., 0.),
        Vec3::new(5., 5., 5.),
    )
    .unwrap();
    d
}

#[test]
fn read_particle_csv_reads_back_the_written_file() {
    // ReadCsvParticles and ReadParticleFile: the columns of the header,
    // f32 values, fixity and angular velocity.
    let mut d = system();
    assert!(d.set_friction(Friction {
        coefficient: 0.5,
        stiffness: 100.,
        damping: 0.,
    }));
    assert!(d.set_fixed(1, true));
    assert!(d.set_angular_velocity(0, Vec3::new(0.5, -2., 7.25)));
    assert!(
        d.set_output_flags(VEL_COMPONENTS | ABSV | FIXITY | ANG_VEL_COMPONENTS | FORCE_COMPONENTS)
    );
    let text = String::from_utf8(d.particle_file().unwrap()).unwrap();
    let mut back = empty();
    // Blank lines before the header and between rows are skipped.
    let spaced = format!("  \n\n{}", text.replacen('\n', "\n   \n", 2));
    assert_eq!(back.read_particle_csv(&spaced, usize::MAX), Some(2));
    // The file holds six significant digits of the f32 values, read as f32.
    let g = |x: f64| {
        f64::from(
            chrono_rs::cxx_text::stream(x as f32 as f64)
                .parse::<f32>()
                .unwrap(),
        )
    };
    let f = |v: Vec3| Vec3::new(g(v.x), g(v.y), g(v.z));
    for id in 0..2 {
        let (a, b) = (d.particle(id).unwrap(), back.particle(id).unwrap());
        assert_eq!(b.position, f(a.position));
        assert_eq!(b.velocity, f(a.velocity));
        assert_eq!(back.is_fixed(id), d.is_fixed(id));
    }
    assert_eq!(back.angular_velocity(0), Some(Vec3::new(0.5, -2., 7.25)));
    // totRow stops the reading.
    let mut one = empty();
    assert_eq!(one.read_particle_csv(&text, 1), Some(1));
    assert_eq!(one.particles().len(), 1);
    // Positions only.
    let mut plain = empty();
    assert_eq!(
        plain.read_particle_csv("x,y,z\n1,2,3\n", usize::MAX),
        Some(1)
    );
    assert_eq!(plain.particle(0).unwrap().position, Vec3::new(1., 2., 3.));
    assert_eq!(plain.particle(0).unwrap().velocity, Vec3::ZERO);
}

#[test]
fn read_particle_csv_rejects_bad_files_with_the_state_unchanged() {
    let mut d = empty();
    let before = d.checkpoint().unwrap();
    for bad in [
        "",
        "a,b,c\n1,2,3\n",
        "x,y,z\n1,2\n",
        "x,y,z\n1,2,q\n",
        "x,y,z\n1,2,nan\n",
        "x,y,z\n1,2,1e39\n",
        "x,y,z,vx,vy,vz\n1,2,3,4,5\n",
        "x,y,z,fixed\n1,2,3,yes\n",
        "x,y,z\n1,2,3\n4,5\n",
    ] {
        assert_eq!(d.read_particle_csv(bad, usize::MAX), None, "{bad:?}");
        assert_eq!(d.checkpoint().unwrap(), before);
    }
    // SetParticles once: a system with grains refuses.
    let mut full = system();
    let before = full.checkpoint().unwrap();
    assert_eq!(full.read_particle_csv("x,y,z\n1,2,3\n", usize::MAX), None);
    assert_eq!(full.checkpoint().unwrap(), before);
}
