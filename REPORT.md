IN PROGRESS: f583b929

# Lane fea-rest3: element and section headers of src/chrono/fea

Branch `rust-fea-rest3`. Open rows of `src/chrono/fea` outside of `multiphysics`: see the table at the end.

## Pushed

| Commit | Headers |
| --- | --- |
| 9302590a | Loadable, state and node queries of the element classes, written once |
| eddb6a63 | Section queries of the ANCF elements |
| f49f1934 | ChElementBeam, ChElementBeamEuler, ChElementBeamIGA, ChElementBeamTaperedTimoshenkoFPM |
| f583b929 | ChElementShellReissner4, ChElementTetraCorot_10, ChElementTetraCorot_4, ChContinuumMaterial, ChMaterialFEA and the continua of ChContinuumElectrostatics, Poisson3D and Thermal |

## Design of the section mass (ChBeamSectionEuler.h), written before the code

What C++ has. Each section class gives M, Ri, Ki and the quadratic terms of the inertia per unit length:

| Class | Transverse moments in M and Ri | Quadratic torque |
| --- | --- | --- |
| EulerSimple, EulerAdvanced | f mu | none |
| EulerAdvancedGeneric | f mu, plus transport | w x (Jxx wx, 0, 0) |
| RayleighSimple | rho Iyy + f mu, rho Izz + f mu | w x (J w), f mu included |
| RayleighAdvancedGeneric | Jyy + f mu, Jzz + f mu, -Jyz | w x (J w), f mu included |

f is the artificial factor in m² (default 1/500). Three switches belong to every section: Ri on or off, Ki on or off, and forward differences of step 1e-8 in place of the closed forms.

What the port has. `beam::SectionMass` gives the four results for one fixed factor: 1/500 without transverse moments, 0 with them. The gyroscopic torque of the simple section is left out by a flag of the element. The switches and the forward differences exist, but in `beam::cosserat::Inertia::evaluate` only.

Decisions.

1. `SectionMass` gets the fields `artificial_inertia` (m²) and `quadratic_terms` (false for the simple Euler section), and a `Default` with the values of ChBeamSectionEulerAdvancedGeneric. The flag of the element goes away.
2. The factor 0 is accepted, as C++ documents. The transverse moments of an Euler section are then zero and the lumped mass is singular; a solve that needs its inverse returns its error.
3. `InertiaOptions` and the forward differences move to `SectionMass::inertia_with`. The Cosserat section calls it: one implementation.
4. `MemberOptions` of the Euler element gets `inertia: InertiaOptions`. In C++ the switches are fields of the section, which elements share; here they are set for each member.
5. `euler::SimpleSection` holds A, Iyy, Izz, J, Ksy, Ksz, E, G and the density, with the shape setters and SetShearModulusFromPoisson, for Euler and Rayleigh. The present `euler::Section` with a shape becomes a constructor of it.
6. The principal moments (Set/GetMainInertiasInMassReference) use `beam::cosserat::Inertia`, which has the same formulas (ChInertiaCosseratMassref).
7. Jxx about the reference line (SetInertiaJxxPerUnitLength) is a setter on `SectionMass`, which stores the moment at the mass center.

Fixture: `euler-section.csv` from the compiled classes: M, Ri, Ki, quadratic and total terms for all classes, three factors and all switches; the getters after each setter; the principal moments with equal and unequal values; and steps of a spinning beam with each switch, started again from the compiled state for each row.
