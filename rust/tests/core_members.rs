use chrono_rs::chrono_archive::SystemArchive;

const SYSTEM: &str = include_str!("core-archive-0.json");

#[test]
fn chrono_container_names_and_signed_tags() {
    let mut archive = SystemArchive::parse(SYSTEM).unwrap();
    let motor = archive.motor_ids(0).unwrap();
    let ids = [motor[1], motor[2], motor[0]];
    assert_eq!(archive.body_ids(), &ids[..2]);
    let rows = include_str!("core-members.csv").lines();
    assert_eq!(rows.clone().count(), ids.len());
    for (id, row) in ids.into_iter().zip(rows) {
        let fields: Vec<_> = row.split(',').collect();
        let [kind, name, before, after] = fields[..] else {
            panic!()
        };
        let before = before.parse::<i32>().unwrap();
        let after = after.parse::<i32>().unwrap();
        let item = archive.item(id).unwrap();
        assert_eq!((item.class.name, item.name, item.tag), (kind, name, before));
        assert!(item.class.get_tag && item.class.set_tag && item.class.archive_container_name);
        assert!(archive.set_tag(id, after));
        let item = archive.item(id).unwrap();
        assert_eq!((item.class.name, item.name, item.tag), (kind, name, after));
    }
    let json = archive.to_json().unwrap();
    for id in [0, motor[3], u32::MAX] {
        assert!(archive.item(id).is_none());
        assert!(!archive.set_tag(id, 4));
    }
    assert_eq!(archive.to_json().unwrap(), json);
    if let Some(file) = std::env::var_os("CHRONO_MEMBERS_EXPORT") {
        std::fs::write(file, &json).unwrap();
    }
    let loaded = SystemArchive::parse(&json).unwrap();
    let mut simulation = loaded.simulation().unwrap();
    simulation.step(1. / 128.).unwrap();
    let mut checkpoint =
        SystemArchive::from_checkpoint(&simulation.checkpoint_json().unwrap()).unwrap();
    for copy in [&loaded, &checkpoint] {
        assert_eq!(copy.motor_ids(0), Some(motor));
        for id in ids {
            assert_eq!(copy.item(id), archive.item(id));
        }
    }
    assert!(!checkpoint.set_tag(ids[0], 0));
    assert_eq!(checkpoint.item(ids[0]).unwrap().tag, i32::MIN);
}

#[test]
fn tags_are_not_object_ids() {
    let json = include_str!("archive-angle-0.json");
    let mut archive = SystemArchive::parse(json).unwrap();
    let [motor, a, b, _] = archive.motor_ids(0).unwrap();
    for id in [motor, a, b] {
        assert!(archive.set_tag(id, 42));
    }
    let again = SystemArchive::parse(&archive.to_json().unwrap()).unwrap();
    assert_eq!(
        again.item(motor).unwrap().class.name,
        "ChLinkMotorRotationAngle"
    );
    assert_eq!(again.motor_ids(0), archive.motor_ids(0));
    for id in [motor, a, b] {
        assert_eq!(again.item(id).unwrap().tag, 42);
    }
}
