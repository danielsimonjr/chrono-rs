OPEN: may this lane add internal ODE states to the springs of `System` for the FSD shock of the FEDA?

The front and rear shocks of FEDA_DoubleWishbone in damper mode 1 (the default) have two internal states: a
ChLinkTSDA with an ODE functor. The springs of `rust/src/physics.rs` have none. `LinkTsda`/`TsdaOde` of the branch
rust-physics-links2 is a separate object and is not connected to `System`.

Default, which this lane follows without an answer: finish the other classes first. Then add the states as a new kind
of force law in `rust/src/tsda.rs` with one new field in `SpringLink` and one call in the step of `physics.rs`, in one
commit with its test. A system without such a shock keeps the same bits; a replay shows it.
