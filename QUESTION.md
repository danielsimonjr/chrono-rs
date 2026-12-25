ANSWERED: fea-rest3: do seven rows of the beam extruders count as closed without a stepped motor?

ChExtruderBeamEuler and ChExtruderBeamIGA (ChBuilderBeam.h) are ported as `fea::builder::BeamExtruder`. It gives nodes, elements, knots, motor frame and offset, and contact nodes. The replay feeds it the node positions of seven compiled stepping runs. No mesh of the port steps Euler or IGA beams with a ChLinkMotorLinearSpeed on a node, so the port does not produce these positions itself.

- Closed: SetContact, Update, GetLastBeamElements and GetLastBeamNodes (rows 334, 339, 342, 345, 387, 396, 399).
- Open: both classes and both constructors (rows 319, 322, 371, 374).

If a layout is not enough for the seven rows, they go back to open: 19 open rows of this lane in place of 12. The lane does not wait for the answer.
