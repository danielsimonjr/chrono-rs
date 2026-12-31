set(TESTS
    utest_PERI_bond_horizon_order
)

set(LIBS Chrono_core Chrono_peridynamics)

message(STATUS "Add unit test programs for PERIDYNAMICS module")
build_utests(YES "${TESTS}" "peridynamics" "${LIBS}")
