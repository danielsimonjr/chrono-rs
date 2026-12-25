//! The ChObj identity as ObjectInfo, apart from core_body_identity.rs, whose replay needs consecutive identifiers in its
//! own process: ChObj(), GenerateUniqueIdentifier and the ChObj copy constructor.
#[test]
fn object_info_counts_identifiers_and_copies_names() {
    use chrono_rs::physics::object::ObjectInfo;
    // ChObj() through ObjectInfo::new: GenerateUniqueIdentifier gives consecutive identifiers, tag -1 and the name
    // _obj_<identifier>.
    let a = ObjectInfo::new();
    let b = ObjectInfo::new();
    assert!(b.identifier() > a.identifier());
    assert_eq!(
        (a.tag(), a.name().into_owned()),
        (-1, format!("_obj_{}", a.identifier()))
    );
    // ChObj(const ChObj&): a new identifier, tag -1, the name of the source.
    let mut named = ObjectInfo::new();
    named.set_tag(4);
    assert!(named.set_name("arm"));
    let copy = named.duplicate();
    assert_ne!(copy.identifier(), named.identifier());
    assert_eq!(
        (copy.tag(), copy.name().into_owned()),
        (-1, "arm".to_owned())
    );
}
