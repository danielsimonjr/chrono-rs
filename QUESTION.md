OPEN: two questions of lane fsi-rest2 (the work goes on with the defaults)

The session `Mothership` is not reachable by name from this session, so this file is the only copy.

1. SphForceISPH.cu and SphGeneral.cuh hold functions that no compiled step reaches (calc_A_tensor, calc_L_tensor,
   Initialize_Variables, Viscosity_correction, some thrust functors). Port them against a host build of the kernels, or
   mark them n/a? Default: port them, as the last group.
2. The second coupling implementation (`fluid::Fluid`, `fsi::Coupling`) goes away. That deletes whole files, and `rm` is
   not allowed in this lane. Default: the code inside shared files is removed here; files that would be empty are listed
   in the report for the lead to delete.
