// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The Gnuplot scripts of the `WritePlots` functions of ChFialaTire,
//! ChTMsimpleTire and ChTMeasyTire. The caller writes the text to a file.
//! Numbers have the six digits of a C++ stream.
use super::{FialaTire, TMeasyModel, TMsimpleTire};
use crate::cxx_text::stream;
use std::fmt::Write;

fn table(name: &str, rows: impl Iterator<Item = Vec<f64>>) -> String {
    let mut text = format!("${name} << EOD\n");
    for row in rows {
        let row: Vec<_> = row.into_iter().map(stream).collect();
        text.push_str(&row.join("\t"));
        text.push('\n');
    }
    text.push_str("EOD\n");
    text
}

/// The two tables and plot commands of ChTMsimpleTire::WritePlots for the
/// force pair of a model at slip (`sx`, `sy`) and load. The C++ plot commands
/// leave their last title without its closing quote (`ChTMsimpleTire.cpp:395`),
/// which Gnuplot rejects; `compiled_quirks` keeps that text.
fn load_pair(
    model: &str,
    title: &str,
    load: f64,
    compiled_quirks: bool,
    force: impl Fn(f64, f64, f64) -> [f64; 2],
) -> String {
    let rows = |axis: usize| {
        let force = &force;
        (0..=100).map(move |i| {
            let s = f64::from(i) / 100.;
            let [sx, sy] = if axis == 0 { [s, 0.] } else { [0., s] };
            vec![s, force(sx, sy, load)[axis], force(sx, sy, 2. * load)[axis]]
        })
    };
    let end = if compiled_quirks { "" } else { "'" };
    let mut text = table("ForceX", rows(0)) + &table("ForceY", rows(1));
    let _ = writeln!(text, "set title '{model}: {title}'");
    for (axis, x, y) in [
        ("X", "longitudinal slip sx ()", "longitudinal force Fx (N)"),
        ("Y", "lateral slip sy ()", "lateral force Fx (N)"),
    ] {
        let _ = write!(
            text,
            "set xlabel '{x}'\nset ylabel '{y}'\nplot $Force{axis} with lines t 'Fz = {} N', \
             $Force{axis} u 1:3 with lines t 'Fz = {} N{end}\npause -1\n",
            load as i64,
            (2. * load) as i64,
        );
    }
    text
}

impl FialaTire {
    /// `ChFialaTire::WritePlots`: the friction coefficients of the tire patch
    /// at 1 N against slip and slip angle, 0 to 1 in steps of 0.005. `name`
    /// is the part name and `format` the free text of the title. None for a
    /// text above 1024 bytes or invalid parameters.
    pub fn plot_script(&self, name: &str, format: &str) -> Option<String> {
        if !self.valid() || name.len().max(format.len()) > 1024 {
            return None;
        }
        // Road friction of a tire that has not touched a road yet.
        let friction = f64::from(0.8_f32);
        let p = self.patch;
        let mut text = String::new();
        for (key, value) in [
            ("Mu     ", friction),
            ("Mu_0   ", p.mu_0),
            ("RADIUS ", self.radius),
            ("WIDTH  ", p.width),
            ("CSLIP  ", p.c_slip),
            ("CALPHA ", p.c_alpha),
            ("UMIN   ", p.u_min),
            ("UMAX   ", p.u_max),
        ] {
            let _ = writeln!(text, "{key}= {}", stream(value));
        }
        let points = || (0..201).map(|i| 0.005 * f64::from(i));
        text += &table(
            "Fx",
            points().map(|k| vec![k, p.patch_forces(k, 0., 1., friction)[0]]),
        );
        text += &table(
            "FyMz",
            points().map(|a| vec![a, p.patch_forces(0., a, 1., friction)[1]]),
        );
        for (data, x, y) in [
            (
                "Fx",
                "Longitudinal Slip Kappa []",
                "Longitudinal Friction Coefficient Mux []",
            ),
            (
                "FyMz",
                "Slip Angle Alpha [rad]",
                "Lateral Friction Coefficient Muy []",
            ),
        ] {
            let _ = write!(
                text,
                "set title 'Fiala Tire {name}: {format}'\nset xlabel '{x}'\nset ylabel '{y}'\n\
                 set xrange [0:1]\nplot ${data} u 1:2 with lines\npause -1\n"
            );
        }
        Some(text)
    }
}

impl TMsimpleTire {
    /// `ChTMsimpleTire::WritePlots`: the combined-slip forces at the nominal
    /// load and twice that load. None as for [FialaTire::plot_script].
    pub fn plot_script(&self, title: &str, compiled_quirks: bool) -> Option<String> {
        (self.valid() && title.len() <= 1024).then(|| {
            let force = |sx, sy, fz| self.combined(sx, sy, fz, 1.);
            load_pair("TMsimple", title, self.nominal_load, compiled_quirks, force)
        })
    }
}

impl TMeasyModel {
    /// `ChTMeasyTire::WritePlots` in the form of the TMsimple script. The C++
    /// function writes an empty file (`ChTMeasyTire.cpp:483`), which
    /// `compiled_quirks` returns. None as for [FialaTire::plot_script].
    pub fn plot_script(&self, title: &str, compiled_quirks: bool) -> Option<String> {
        if !self.design.valid() || title.len() > 1024 {
            return None;
        }
        if compiled_quirks {
            return Some(String::new());
        }
        let force = |sx, sy, fz| self.steady_force(sx, sy, fz);
        Some(load_pair(
            "TMeasy",
            title,
            self.design.nominal_load,
            false,
            force,
        ))
    }
}
