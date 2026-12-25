ANSWERED: 16 rows stay "n/a" and name the OptiX function; `cameraPost()` has no such function and is ported (1e37945e).

Facts:
- The reason names the shader source string and the Rust item that does the work. It is not a handle of the Metal library, and the functions compile for the host, as `denoiseMain` does in src/tests/rust/metal-despeckle.sh.
- main accepts the same reason for the five rows of ChMetalPhysCamOpsMSL.h.tsv and for SetExposure, SetVignette and SetDepthOfField of ChMetalRTScene.h.tsv.
- Two Metal functions differ from the OptiX shaders that the port follows: the RADIAL lens (ChMetalRTShaderMSL.h:97) and the environment image (:109-117). Their rows say so now.

Present decision: the rows stay "n/a", as on main.

What an answer changes: with "no", the 17 rows open again and a later lane compiles the pure functions for the host and compares them with the Rust items.
