//! ChSystem::WriteOutput with one removed body, a named joint, TSDA, and two shafts.
use chrono_rs::{
    chrono_io::{
        output::{OutputFormat, OutputMode},
        output_database::OutputDatabase,
    },
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, Item, System},
    shaft::{Link, Shaft},
};

#[test]
fn write_live_assembly() {
    let mut s = System::default();
    let a = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let old = s.add_body(Body::new(1., Vec3::Y).unwrap());
    let b = s.add_body(Body::new(1., Vec3::X * 2.).unwrap());
    assert!(s.remove_body(old));
    assert!(s.set_time(0.25));
    s.add_spring(a, b, 1., 10., 0.).unwrap();
    s.joints.push(Joint::Distance {
        a,
        b,
        length: 1.5,
        mode: Mode::Rod,
    });
    for (item, name) in [
        (Item::Body(a), "base"),
        (Item::Spring(0), "elastic"),
        (Item::Joint(0), "rod"),
    ] {
        assert!(s.set_item_name(item, name));
    }
    let x = s
        .add_shaft(Shaft {
            angle: 3.,
            speed: 2.,
            torque: 4.,
            ..Shaft::default()
        })
        .unwrap();
    let y = s.add_shaft(Shaft::default()).unwrap();
    assert!(s.set_shaft_name(x, "rotor"));
    s.add_shaft_link(Link::Gear {
        a: x,
        b: y,
        ratio: 2.,
    })
    .unwrap();
    let c = s.output_components().unwrap();
    assert_eq!(c.bodies.len(), 2);
    assert_eq!(c.joints[0].violations, [0.5]);
    assert_eq!(c.tsdas[0].length, 2.);
    assert_eq!(c.tsdas[0].force, -10.);
    assert_eq!(c.couples[0].shaft1, "rotor");
    assert_eq!(c.couples[0].pos, 3.);
    assert_eq!(c.shafts[0].load, 4.);
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    s.write_output(7, &mut db).unwrap();
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    for expected in [
        "Time: 0.25\n",
        "'base'",
        "'elastic'",
        "'rod'",
        "'rotor'",
        "POS/VEL/ACC: 3 2 0",
    ] {
        assert!(text.contains(expected), "{text}");
    }
    let mut series = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Series, false).unwrap();
    s.write_output(7, &mut series).unwrap();
    let before = series.finish().unwrap();
    assert!(s.remove_spring(0));
    assert!(s.write_output(8, &mut series).is_err());
    assert_eq!(series.finish().unwrap(), before);
    let mut hdf = OutputDatabase::new(OutputFormat::Hdf5, OutputMode::Frames, false).unwrap();
    s.write_output(7, &mut hdf).unwrap();
    assert!(hdf.finish().unwrap().starts_with(b"\x89HDF"));
}

#[test]
fn swapping_joints_cannot_mix_series_with_the_same_slot_names() {
    let mut s = System::new(Vec3::ZERO);
    let a = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let b = s.add_body(Body::new(1., Vec3::X).unwrap());
    for length in [1., 2.] {
        s.joints.push(Joint::Distance {
            a,
            b,
            length,
            mode: Mode::Rod,
        });
    }
    let mut db = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Series, false).unwrap();
    s.write_output(0, &mut db).unwrap();
    let before = db.finish().unwrap();
    s.joints.swap(0, 1);
    assert!(s.write_output(1, &mut db).is_err());
    assert_eq!(db.finish().unwrap(), before);
    s.joints.swap(0, 1);
    s.write_output(1, &mut db).unwrap();
}
