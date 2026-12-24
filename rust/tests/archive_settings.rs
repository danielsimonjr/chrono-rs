use chrono_rs::chrono_archive::{
    inspect_archive, SystemArchive, SystemSettingsArchive, SystemSolver,
};

const INPUTS: [&str; 5] = [
    include_str!("archive-settings-0.json"),
    include_str!("archive-settings-1.json"),
    include_str!("archive-settings-2.json"),
    include_str!("archive-settings-3.json"),
    include_str!("archive-settings-4.json"),
];

#[test]
fn edit_settings_with_shared_pointers() {
    for (id, text) in INPUTS.into_iter().enumerate() {
        let mut settings = SystemSettingsArchive::from_json(text).unwrap();
        let mut solver = settings.solver();
        let (name, cap) = match &mut solver {
            SystemSolver::Admm(s) => ("ChSolverADMM", &mut s.max_iterations),
            SystemSolver::Apgd(s) => ("ChSolverAPGD", &mut s.solver.max_iterations),
            SystemSolver::Bb(s) => ("ChSolverBB", &mut s.solver.max_iterations),
            SystemSolver::PJacobi(s) => ("ChSolverPJacobi", &mut s.solver.max_iterations),
            SystemSolver::Psor(s) => ("ChSolverPSOR", &mut s.solver.max_iterations),
        };
        assert_eq!(*cap, 17 + id);
        *cap += 10;
        assert!(settings.set_solver(solver));
        let mut hht = settings.timestepper().unwrap();
        assert_eq!(hht.settings.max_iterations, 6 + id);
        assert_eq!(hht.settings.alpha, -0.125);
        hht.settings.max_iterations += 3;
        assert!(settings.set_timestepper(hht));
        let updated = settings.to_json().unwrap();
        let again = SystemSettingsArchive::from_json(&updated).unwrap();
        assert_eq!(again.solver(), solver);
        assert_eq!(again.timestepper(), Some(hht));
        assert_eq!(again.to_json(), Some(updated.clone()));
        let classes = inspect_archive(&updated).unwrap();
        for class in [name, "ChFunctionRamp", "ChTimestepperHHT"] {
            let stats = classes.iter().find(|c| c.class.name == class).unwrap();
            assert_eq!((stats.definitions, stats.references), (1, 1));
        }
        if let Some(out) = std::env::var_os("ARCHIVE_SETTINGS_OUT") {
            let path = std::path::PathBuf::from(out).join(format!("archive-settings-{id}.json"));
            std::fs::write(path, updated).unwrap();
        }
    }
}

#[test]
fn strict_assembly_and_settings_boundaries() {
    let text = include_str!("core-archive-3.json");
    let mut plain = SystemSettingsArchive::from_json(text).unwrap();
    assert!(plain.timestepper().is_none());
    assert!(SystemArchive::parse(&plain.to_json().unwrap()).is_some());
    assert!(SystemSettingsArchive::from_json(include_str!("core-resume-3.json")).is_none());
    let mut doc = SystemSettingsArchive::from_json(INPUTS[0]).unwrap();
    let before = doc.to_json().unwrap();
    let mut hht = doc.timestepper().unwrap();
    assert!(!plain.set_timestepper(hht));
    hht.object_id = Some(1);
    assert!(!doc.set_timestepper(hht));
    let other = SystemSettingsArchive::from_json(INPUTS[1]).unwrap();
    assert!(!doc.set_solver(other.solver()));
    let SystemSolver::Admm(mut s) = doc.solver() else {
        panic!()
    };
    s.rho = f64::NAN;
    assert!(!doc.set_solver(SystemSolver::Admm(s)));
    assert_eq!(doc.to_json(), Some(before));

    for (from, to) in [
        ("\"_reference_ID\"\t: 1000000008", "\"_reference_ID\"\t: 0"),
        ("1000000009", "1000000008"),
        ("\"_version_ChSolverADMM\"", "\"_version_ChSolverBB\""),
        ("\"timestepper_ref\"", "\"another_ref\""),
        (
            "\"stepadjust_type\"\t: \"BALANCED_FAST\"",
            "\"stepadjust_type\"\t: \"invalid\"",
        ),
        ("\"beta\"\t: 0.31640625", "\"beta\"\t: 1"),
    ] {
        let bad = INPUTS[0].replace(from, to);
        assert_ne!(bad, INPUTS[0]);
        assert!(SystemSettingsArchive::from_json(&bad).is_none(), "{from}");
    }
    // A custom PSOR budget is executable when there are no extra roots.
    let custom = text.replace("\"m_max_iterations\"\t: 50", "\"m_max_iterations\"\t: 51");
    assert_ne!(custom, text);
    assert!(SystemSettingsArchive::from_json(&custom).is_some());
    let model = SystemArchive::parse(&custom).unwrap();
    model.simulation().unwrap().step(1. / 128.).unwrap();
}
