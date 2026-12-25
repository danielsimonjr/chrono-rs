ANSWERED: one question about ChFsiFluidSystemTDPF.h:92, SetDiagnosticsOutputDir ("n/a", LEAD.md, fsi-rest2)

The only row of src/chrono_fsi that is still open. The setter hands its folder to
`builder.WithDiagnosticsOutputDir` (ChFsiFluidSystemTDPF_impl.cpp:193-194), and SEA-Stack writes the files. The
submodule src/chrono_thirdparty/SEA-Stack is empty in this clone, the GitHub access of this session covers
only chrono-rs, and /tmp/ref has no Chrono_fsitdpf. So the names and the format of the files are not known here,
and there is no compiled reference for them.

Default, taken without an answer: the row stays open and is named in REPORT.md. A session whose access covers
Project-SEA-Stack/SEA-Stack at c02556b563fa7f52209afca38f350637edd57848 can close it.

Earlier questions:

ANSWERED: both defaults accepted (LEAD.md, fsi-rest2)

The session `Mothership` is not reachable by name from this session, so this file is the only copy.

1. SphForceISPH.cu and SphGeneral.cuh hold functions that no compiled step reaches (calc_A_tensor, calc_L_tensor,
   Initialize_Variables, Viscosity_correction, some thrust functors). Port them against a host build of the kernels, or
   mark them n/a? Default: port them, as the last group.
2. The second coupling implementation (`fluid::Fluid`, `fsi::Coupling`) goes away. That deletes whole files, and `rm` is
   not allowed in this lane. Default: the code inside shared files is removed here; files that would be empty are listed
   in the report for the lead to delete.
