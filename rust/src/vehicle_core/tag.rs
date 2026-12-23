// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `VehicleObjTag` from `src/chrono_vehicle/ChSubsysDefs.cpp`: an object tag
//! holds the vehicle tag in its upper 16 bits and the part tag
//! ([super::part_tag]) in its lower 16 bits.

/// `VehicleCollisionFamily`: the collision families of the vehicle parts.
pub mod collision_family {
    pub const CHASSIS: u8 = 0;
    pub const TIRE: u8 = 1;
    pub const WHEEL: u8 = 2;
    pub const IDLER: u8 = 3;
    pub const TRACK_WHEEL: u8 = 4;
    pub const ROLLER: u8 = 5;
    pub const SHOE: u8 = 6;
}

/// `OutputInformation`: the output flags of `ChSubsysDefs.h`, which a caller
/// ORs into a mask.
pub mod output_information {
    /// `OUT_SPRINGS`: suspension spring information.
    pub const SPRINGS: u32 = 1 << 0;
    /// `OUT_SHOCKS`: suspension shock information.
    pub const SHOCKS: u32 = 1 << 1;
    /// `OUT_CONSTRAINTS`: constraint violation information.
    pub const CONSTRAINTS: u32 = 1 << 2;
    /// `OUT_TESTRIG`: test-rig specific information.
    pub const TESTRIG: u32 = 1 << 3;
}

/// `VehicleObjTag::Generate`. A vehicle tag of 0x8000 or more gives a
/// negative tag, as the C++ cast to `int32_t` does.
pub fn generate_tag(vehicle_tag: u16, part_tag: u16) -> i32 {
    ((u32::from(vehicle_tag) << 16) | u32::from(part_tag)).cast_signed()
}

/// `VehicleObjTag::ExtractVehicleTag`: the upper 16 bits. The default body
/// tag -1 of an uninitialized part gives 0xFFFF.
pub fn extract_vehicle_tag(tag: i32) -> u16 {
    (tag.cast_unsigned() >> 16) as u16
}

/// `VehicleObjTag::ExtractPartTag`: the lower 16 bits.
pub fn extract_part_tag(tag: i32) -> u16 {
    (tag.cast_unsigned() & 0xFFFF) as u16
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle_core::part_tag;

    #[test]
    fn round_trip_and_sign() {
        assert_eq!(generate_tag(0, part_tag::CHASSIS), 0xDD00);
        assert_eq!(generate_tag(1, part_tag::WHEEL), 0x1_EE04);
        assert_eq!(generate_tag(0xFFFF, 0xFFFF), -1);
        assert_eq!(generate_tag(0x8000, 0), i32::MIN);
        for tag in [-1, 0, i32::MIN, i32::MAX, -8960] {
            assert_eq!(
                generate_tag(extract_vehicle_tag(tag), extract_part_tag(tag)),
                tag
            );
        }
        assert_eq!(extract_vehicle_tag(-1), 0xFFFF);
        assert_eq!(extract_part_tag(-65536), 0);
    }
}
