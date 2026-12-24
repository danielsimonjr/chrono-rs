use chrono_rs::chrono_archive::FunctionLibrary;

const OWNER: &str = include_str!("core-owner.json");
const CLIENT: &str = include_str!("core-client.json");
const BINDINGS: &[(u32, &str)] = &[(17, "sum"), (18, "ramp")];

#[test]
fn factory_defaults_and_constructor_lifetime() {
    let mut lib = FunctionLibrary::default();
    let defaults = include_str!("core-rebind-defaults.csv");
    assert_eq!(defaults.lines().count(), 36);
    for line in defaults.lines() {
        let (class, values) = line.split_once(',').unwrap();
        let v: Vec<f64> = values.split(',').map(|s| s.parse().unwrap()).collect();
        let copy = format!("copy.{class}");
        if lib.identity(class).is_none() {
            lib.create(class, class).unwrap();
            assert_eq!(lib.class(class), Some(class));
            assert_eq!(lib.cast(class, "ChFunction"), lib.identity(class));
            assert_eq!(lib.cast(class, class), lib.identity(class));
            lib.load(&copy, &lib.to_json(class, &[]).unwrap(), &[])
                .unwrap();
        }
        for key in [class, copy.as_str()] {
            let s = lib.sample(key, v[0]).unwrap();
            assert!(
                (s[0] - v[1]).abs() < 1e-12 && (s[1] - v[2]).abs() < 1e-12,
                "{line}: {s:?}"
            );
        }
    }
    lib.register_class("TestRamp", "ChFunctionRamp").unwrap();
    let id = lib.create("test", "TestRamp").unwrap();
    assert_eq!(lib.registered_class("TestRamp"), Some("ChFunctionRamp"));
    assert_eq!(lib.cast("test", "TestRamp"), Some(id));
    assert_eq!(lib.cast("test", "ChFunctionConst"), None);
    let tagged = OWNER.replace(r#""ChFunctionRamp""#, r#""TestRamp""#);
    lib.load("tagged", &tagged, &[]).unwrap();
    let custom = lib.alias("custom", "tagged", &[1]).unwrap();
    assert_eq!(lib.alias("leaf", "tagged", &[0, 0]), Some(custom));
    assert_eq!(lib.cast("custom", "TestRamp"), Some(custom));
    assert!(lib.unregister_class("TestRamp"));
    assert_eq!(lib.registered_class("TestRamp"), None);
    assert_eq!(lib.cast("custom", "ChFunctionRamp"), Some(custom));
    assert!(!lib.to_json("tagged", &[]).unwrap().contains("TestRamp"));
    assert!(lib.load("retry", &tagged, &[]).is_none());
    assert_eq!(lib.class("test"), Some("ChFunctionRamp"));
    assert_eq!(lib.sample("test", 0.5).unwrap()[0], 0.5);
    assert_eq!(lib.alias("same", "test", &[]), Some(id));
    assert!(lib.create("other", "TestRamp").is_none());
    let left = lib.alias("left", "ChFunctionOperator", &[0]).unwrap();
    let right = lib.alias("right", "ChFunctionOperator", &[1]).unwrap();
    assert_ne!(left, right);
    lib.set_constant("left", 2.).unwrap();
    lib.compose("product", "MUL", "ChFunctionOperator", "same")
        .unwrap();
    assert_eq!(lib.sample("product", 3.).unwrap()[0], 6.);
}

fn bind(lib: &mut FunctionLibrary, owner: &str, client: &str) {
    lib.load("owner", owner, &[]).unwrap();
    let sum = lib.alias("sum", "owner", &[0]).unwrap();
    let ramp = lib.alias("ramp", "owner", &[1]).unwrap();
    lib.alias("constant", "sum", &[1]).unwrap();
    lib.load("client", client, BINDINGS).unwrap();
    assert_eq!(lib.alias("edit", "client", &[0, 1]), Some(ramp));
    assert_eq!(lib.alias("again", "client", &[1, 0]), Some(sum));
    assert_eq!(lib.alias("nested", "again", &[0]), Some(ramp));
}

#[test]
fn explicit_rebinding_joins_nested_graphs_only() {
    let mut lib = FunctionLibrary::default();
    bind(&mut lib, OWNER, CLIENT);
    lib.load("flat", include_str!("core-flat.json"), &[])
        .unwrap();
    assert_eq!(
        lib.to_json("flat", &[]).unwrap(),
        lib.to_json("client", &[]).unwrap()
    );
    assert_ne!(
        lib.alias("independent", "flat", &[0, 1]).unwrap(),
        lib.identity("ramp").unwrap()
    );
    if let Some(dir) = std::env::var_os("CHRONO_REBIND_EXPORT") {
        for key in ["owner", "client", "flat"] {
            let json = lib
                .to_json(key, if key == "client" { BINDINGS } else { &[] })
                .unwrap();
            std::fs::write(
                std::path::Path::new(&dir).join(format!("core-{key}.json")),
                json,
            )
            .unwrap();
        }
    }
    let rows = include_str!("core-rebind.csv");
    assert_eq!(rows.lines().count(), 15);
    for (i, line) in rows.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 14);
        assert_eq!(row[0], (i / 5) as f64);
        if i == 5 {
            lib.set_ramp("edit", -2., 1.5).unwrap();
        }
        if i == 10 {
            lib.set_constant("constant", -0.125).unwrap();
        }
        for (name, expect) in ["owner", "client", "sum", "ramp", "constant", "flat"]
            .into_iter()
            .zip(row[2..].as_chunks::<2>().0)
        {
            let sample = lib.sample(name, row[1]).unwrap();
            for j in 0..2 {
                assert!(
                    (sample[j] - expect[j]).abs() < 1e-12,
                    "{line} {name}: {sample:?}"
                );
            }
        }
    }
    let mut again = FunctionLibrary::default();
    bind(
        &mut again,
        &lib.to_json("owner", &[]).unwrap(),
        &lib.to_json("client", BINDINGS).unwrap(),
    );
    assert_eq!(again.sample("client", 0.5), lib.sample("client", 0.5));
}

#[test]
fn invalid_edits_are_atomic() {
    let mut lib = FunctionLibrary::default();
    assert!(lib.register_class("ChBody", "ChFunctionRamp").is_none());
    assert!(lib.register_class("Bad", "ChBody").is_none());
    assert!(lib.create("foo", "ChFunction").is_none());
    for text in [
        OWNER.replace("1.25", "null"),
        OWNER.replace("MUL", "XXX"),
        OWNER.replace("1000000002", "1000000001"),
        OWNER.replace("ChFunctionRamp", "ChBody"),
        OWNER.replace("_version_ChFunctionRamp", "_invalid"),
    ] {
        assert!(lib.load("owner", &text, &[]).is_none());
    }
    assert_eq!(lib.load("owner", OWNER, &[]), Some(1));
    lib.alias("sum", "owner", &[0]).unwrap();
    lib.alias("ramp", "owner", &[1]).unwrap();
    assert!(lib.load("client", CLIENT, &[]).is_none());
    let external = lib.to_json("sum", BINDINGS).unwrap();
    assert_eq!(lib.load("root", &external, BINDINGS), lib.identity("sum"));
    // An incoming local ID takes precedence over the external fallback.
    let reference = OWNER.replace("1000000003", "18");
    lib.load("local", &reference, BINDINGS).unwrap();
    assert_ne!(lib.alias("child", "local", &[1]), lib.identity("ramp"));
    assert!(lib
        .load("client", CLIENT, &[(18, "sum"), (17, "ramp")])
        .is_none());
    assert!(lib.to_json("owner", &[(0, "sum")]).is_none());
    assert!(lib.to_json("owner", &[(1, "sum"), (2, "sum")]).is_none());
    assert!(lib.to_json("owner", &[(1, "sum"), (1, "ramp")]).is_none());
    assert!(lib.alias("bad", "owner", &[1, 0]).is_none());
    assert!(lib.set_ramp("ramp", 0., f64::NAN).is_none());
    assert!(lib.set_constant("ramp", 42.).is_none());
    assert_eq!(lib.load("client", CLIENT, BINDINGS), Some(9));
    assert_eq!(lib.sample("owner", 0.).unwrap()[0], 2.03125);
    let mut last = String::from("ramp");
    for i in 1..32 {
        let name = i.to_string();
        lib.compose(&name, "ADD", &last, &last).unwrap();
        last = name;
    }
    assert!(lib.to_json(&last, &[]).is_none());
    assert!(lib.compose("deep", "ADD", &last, &last).is_none());
}
