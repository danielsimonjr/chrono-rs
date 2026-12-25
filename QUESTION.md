ANSWERED: May lane physics-contact add one System field and two calls in rust/src/physics.rs so that ChLoadBodyInertia and stiff custom loads enter the rigid step?

Facts: the step already takes the blocks of the bushings through joints::implicit::Stiffness (entries and momentum). An added-mass block M enters as the entries M + dt R + dt² K and the momentum M v0, which is the system of ChTimestepperEulerImplicitLinearized. All new code lives in rust/src/loads as impl System blocks; physics.rs gets a field (a list of LoadCustom on body ids), one call that applies Q before the advance and one call in implicit_stiffness, next to the bushing lines. physics.rs belongs to core-system2; the brief allows one call for each item.

Present decision: go ahead with the field and the two calls and name them in the report.

An answer "no" changes: the loads stay evaluations of their hooks at a state, and the rows of the step stay open.
