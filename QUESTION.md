ANSWERED: May a replay of the real parser sources against stand-in fluid headers close the fluid rows of src/chrono_parsers/yaml?

Facts
- ChParserSphYAML (4 open rows), ChParserTdpfYAML (5), ChParserFsiYAML (5) and ChParserCfdYAML (8) need Chrono::FSI. The SPH system needs CUDA. The TDPF system needs SEA-Stack, whose submodule is empty in the clone (`git submodule status`: -c02556b5).
- The committed generators `parser-fluid-yaml.sh` and `parser-mbs-yaml.sh` already compile the real ChParserSphYAML.cpp, ChParserTdpfYAML.cpp and ChParserFsiYAML.cpp against stand-in headers. `sph-run.sh` and `sph-output.sh` run the real SPH kernels and output code on the host.
- ChParserWheelRigYAML.h:125 LoadTerrainSPH is compiled under CHRONO_CRM only; the reference build throws "CRM terrain not supported" (ChParserWheelRigYAML.cpp:361).

Present decision
- GetFluidSystem*, GetFsiSystem, GetMultibodySystem, SetOutputDir, Output and WriteOutput are ported. Each row closes with a replay of the real parser source over the stand-in headers for what the parser itself does (order of calls, frames, file names), together with the existing kernel fixtures for the fluid behind it. The audit cell and the report say "stand-in headers".
- LoadTerrainSPH closes the same way, with CHRONO_CRM defined over stand-in headers.
- Nothing is closed as n/a for a missing CUDA device or submodule.

What an answer changes
- "No": these rows stay open and the report lists each with the build that it needs.
