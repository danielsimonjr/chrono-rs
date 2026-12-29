# Reconstruct the archived one-connector inertia and (for contact runs) skipped
# right sprocket arc in temporary translation units, leaving the build untouched.
# Link these before the shared vehicle library with -rdynamic.
legacy_double_pin() {
    local tracks=$1/src/chrono_vehicle/tracked_vehicle dir=$2
    local shoe=$tracks/track_shoe/ChTrackShoeDoublePin.cpp
    local sprocket=$tracks/sprocket/ChSprocketDoublePin.cpp
    grep -Fq 'inertia_connector.x() += shift;' "$shoe" &&
        grep -Fq 'inertia_connector.z() += shift;' "$shoe" || { echo "connector shifts not found" >&2; return 1; }
    sed -e 's/inertia_connector.x() += shift;/inertia_connector.y() += shift;/' \
        -e '/inertia_connector.z() += shift;/d' "$shoe" > "$dir/legacy-shoe.cpp"
    if [[ ${3:-} == --contacts ]]; then
        grep -Fq 'p3R, m_gear_R, p2R, p4R' "$sprocket" || { echo "right-arc call not found" >&2; return 1; }
        sed 's/p3R, m_gear_R, p2R, p4R/p3R, m_gear_R, p3R, p4R/' "$sprocket" > "$dir/legacy-arc.cpp"
    fi
}
