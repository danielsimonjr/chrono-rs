//! The visual line of the path that `ChClosedLoopDriver`, `ChPathFollowerACCDriver`
//! and `ChHumanDriver` add to the scene in `Initialize`, and its PovRay export.

use crate::{
    chrono_io::utils::{identifier, write_curve_povray},
    color::Color,
    curve::BezierCurve,
    line_bezier::LineBezier,
    line_spline::Line,
    math::Vec3,
};

/// A named, coloured path. The colour of the scene line is a field of
/// `ChClosedLoopDriver` (`SetColor`) and fixed in the other two drivers.
#[derive(Clone, Debug)]
pub struct DriverPathLine {
    line: LineBezier,
    name: String,
    /// Colour of the scene line, (0.8, 0.8, 0) by default.
    pub color: Color,
}

impl DriverPathLine {
    /// Radius in metres of the exported tube.
    pub const POVRAY_RADIUS: f64 = 0.04;
    /// Colour of the exported tube, whatever [Self::color] is.
    pub const POVRAY_COLOR: Color = Color::new(0.8, 0.5, 0.);

    /// The line of `path`. `None` for a name that is not a PovRay identifier.
    pub fn new(path: BezierCurve, name: &str) -> Option<Self> {
        identifier(name).map(|name| Self {
            line: LineBezier::new(path),
            name: name.to_owned(),
            color: Color::new(0.8, 0.8, 0.),
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// `ChSteeringController::GetPath`.
    pub fn path(&self) -> &BezierCurve {
        self.line.path()
    }

    /// `SetNumRenderPoints`: two per knot, at least 400.
    pub fn render_points(&self) -> usize {
        (2 * self.path().knots().len()).max(400)
    }

    /// `ChLineBezier::Evaluate` at the render points, spaced evenly in the
    /// parameter from the first knot to the last.
    pub fn points(&self) -> Option<Vec<Vec3>> {
        let n = self.render_points();
        let last = (n - 1) as f64;
        (0..n)
            .map(|i| self.line.evaluate(i as f64 / last))
            .collect()
    }

    /// `ExportPathPovray`: the text of the include file.
    pub fn povray(&self) -> Option<String> {
        write_curve_povray(
            self.path(),
            &self.name,
            Self::POVRAY_RADIUS,
            Self::POVRAY_COLOR,
        )
    }
}
