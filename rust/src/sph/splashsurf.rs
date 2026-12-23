//! `ChFsiSplashsurfSPH` of `src/chrono_fsi/sph/ChFsiSplashsurfSPH.cpp`: the particle file that
//! the splashsurf surface reconstructor reads (`writeParticleFileJSON` of SphUtilsPrint.cu) and
//! the command line that runs it.
//!
//! The file lists the SPH particle positions (m) as a JSON array of `[x, y, z]` triples, each
//! number as `std::ostream` writes it (6 significant digits). The command keeps the argument
//! text of the C++ class, with its doubled blanks; the port returns it instead of running it.
//! With no particle the C++ reads the position at index -1; the port rejects the empty set.

use crate::cxx_text::{fixed_point, stream};
use crate::math::Vec3;

/// Largest number of particles of one file: 2^16 in Wasm (about 4 MiB of text).
pub const MAX_PARTICLES: usize = crate::sph::problem::MAX_POINTS;

/// Most bytes of a file name or of the extra arguments.
pub const MAX_TEXT: usize = 4096;

/// `writeParticleFileJSON`: the text of the particle file, or None for no particle or more than
/// [MAX_PARTICLES].
pub fn particle_file_json(positions: &[Vec3]) -> Option<String> {
    if positions.is_empty() || positions.len() > MAX_PARTICLES {
        return None;
    }
    let mut s = String::from("[\n");
    let last = positions.len() - 1;
    for (i, p) in positions.iter().enumerate() {
        s.push_str(&format!(
            "[{}, {}, {}]",
            stream(p.x),
            stream(p.y),
            stream(p.z)
        ));
        s.push_str(if i == last { "\n" } else { ",\n" });
    }
    s.push_str("]\n");
    Some(s)
}

/// The reconstruction settings of `ChFsiSplashsurfSPH`, with the defaults of its constructor
/// (no particle radius, cube size 0.5, smoothing length 1.5 and surface threshold 0.6, the last
/// three in multiples of the particle radius, as splashsurf reads them).
#[derive(Clone, Debug, PartialEq)]
pub struct Splashsurf {
    pub radius: f64,
    pub smoothing_length: f64,
    pub cube_size: f64,
    pub surface_threshold: f64,
    /// `AddArguments`: extra command-line text (it replaces earlier text).
    pub arguments: String,
}

impl Default for Splashsurf {
    fn default() -> Self {
        Self {
            radius: -1.,
            smoothing_length: 1.5,
            cube_size: 0.5,
            surface_threshold: 0.6,
            arguments: String::new(),
        }
    }
}

impl Splashsurf {
    /// `WriteReconstructedSurface(in_filename, out_filename, quiet)` on a Unix-like system: the
    /// command that the C++ passes to `system`, launched in the background with `&`. None
    /// without a positive particle radius (the C++ aborts), for non-finite settings or for texts
    /// longer than [MAX_TEXT].
    pub fn command(
        &self,
        executable: &str,
        in_filename: &str,
        out_filename: &str,
        quiet: bool,
    ) -> Option<String> {
        let finite = [
            self.radius,
            self.smoothing_length,
            self.cube_size,
            self.surface_threshold,
        ]
        .iter()
        .all(|x| x.is_finite());
        let long = [executable, in_filename, out_filename, &self.arguments]
            .iter()
            .any(|t| t.len() > MAX_TEXT);
        if !finite || self.radius <= 0. || long {
            return None;
        }
        let mut a = format!("{in_filename} ");
        a += &format!(" -r {}", fixed_point(self.radius, 6));
        a += &format!(" -l {}", fixed_point(self.smoothing_length, 6));
        a += &format!(" -c {}", fixed_point(self.cube_size, 6));
        a += &format!(" -t {}", fixed_point(self.surface_threshold, 6));
        if quiet {
            a += " -q ";
        }
        a += " --subdomain-grid=on ";
        a += &format!(" {} ", self.arguments);
        a += &format!(" -o {out_filename}");
        Some(format!("{executable} reconstruct {a} &"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_and_command_text() {
        let p = [Vec3::new(0.1, -2.5, 1e-7), Vec3::new(1234567., 0., -0.0)];
        assert_eq!(
            particle_file_json(&p).unwrap(),
            "[\n[0.1, -2.5, 1e-07],\n[1.23457e+06, 0, -0]\n]\n"
        );
        assert_eq!(particle_file_json(&[]), None);
        let mut s = Splashsurf::default();
        assert_eq!(s.command("splashsurf", "a.json", "b.obj", false), None);
        s.radius = 0.005;
        assert_eq!(
            s.command("splashsurf", "a.json", "b.obj", true).unwrap(),
            "splashsurf reconstruct a.json  -r 0.005000 -l 1.500000 -c 0.500000 -t 0.600000 -q  --subdomain-grid=on    -o b.obj &"
        );
    }
}
