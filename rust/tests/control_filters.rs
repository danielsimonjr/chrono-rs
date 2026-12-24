//! Replay the filters of ChFilters.h against Chrono. The tolerance is 1e-11
//! absolute: each filter is a short difference equation, and the logger metrics
//! add sums of at most 2500 terms of size about one.
//! The generator emits the crest factor and the severity only when the C++ value is
//! finite: both are 0 divided by 0 while the start ramp holds the input at zero, and the
//! port returns 0 there (a unit test in `vibration` covers it).
//! Rows that the C++ classes compute from stale or phantom data are skipped by
//! index: the running average standard deviation before the span is full, and
//! both values in the four rows after a reset.
use chrono_rs::{
    filters::{
        moving_average, AbsorbedPowerVertical, AnalogueFilter, AvTransition, Butterworth,
        DerivativeFilter, IntegralFilter, MotionFilter, MotionFilterSecondOrder,
        MotionFilterThirdOrder, Pd1Filter, Pdt1Filter, Pt1Filter, Response, RunningAverage,
        UpwardStep,
    },
    math::Vec3,
    shock::{weight_vertical, HorizontalWeighting, ShockLogger},
    vibration::{Filter as Iso, SeatLogger, Weighting},
};

const TOLERANCE: f64 = 1e-11;
const STEP: f64 = 0.002;

// One value lives at a time, so the size of the largest variant does not matter.
#[allow(clippy::large_enum_variant)]
enum Scalar {
    /// ChFilterI, ChFilterD, ChFilterPT1, ChFilterPD1 and ChFilterPDT1
    /// through the ChAnalogueFilter interface.
    Analogue(Box<dyn AnalogueFilter>),
    Butterworth(Butterworth),
    Transition(AvTransition),
    Upward(UpwardStep),
    Iso(Iso),
    Power(AbsorbedPowerVertical),
    Horizontal(HorizontalWeighting),
}

impl Scalar {
    fn make(kind: u32) -> Option<Self> {
        Some(match kind {
            1 => Self::Analogue(Box::new(IntegralFilter::new(STEP, 1.7)?)),
            2 => Self::Analogue(Box::new(DerivativeFilter::new(STEP, 0.3)?)),
            3 => Self::Analogue(Box::new(Pt1Filter::new(STEP, 0.05, 2.)?)),
            4 => Self::Analogue(Box::new(Pd1Filter::new(STEP, 0.2, 1.5)?)),
            5 => Self::Analogue(Box::new(Pdt1Filter::new(STEP, 0.3, 0.15, 0.4)?)),
            11..=16 => {
                Self::Butterworth(Butterworth::new(Response::Lowpass, kind - 10, STEP, 12.)?)
            }
            21..=26 => {
                Self::Butterworth(Butterworth::new(Response::Highpass, kind - 20, STEP, 12.)?)
            }
            30 => Self::Transition(AvTransition::new(STEP, 2.0, 0.63)?),
            31 => Self::Transition(AvTransition::with_f3(STEP, 1.5, 2.5, 0.7)?),
            32 => Self::Upward(UpwardStep::new(STEP, 2.37, 3.35, 0.91, 0.91)?),
            33 => Self::Iso(Iso::new(Weighting::Wk, STEP)?),
            34 => Self::Iso(Iso::new(Weighting::Wd, STEP)?),
            35 => Self::Iso(Iso::new(Weighting::Wf, STEP)?),
            36 => Self::Power(AbsorbedPowerVertical::new(STEP)?),
            37 => Self::Horizontal(HorizontalWeighting::new()),
            _ => return None,
        })
    }

    fn filter(&mut self, u: f64) -> f64 {
        match self {
            Self::Analogue(f) => f.filter(u),
            Self::Butterworth(f) => f.filter(u),
            Self::Transition(f) => f.filter(u),
            Self::Upward(f) => f.filter(u),
            Self::Iso(f) => f.filter(u),
            Self::Power(f) => f.filter(u),
            Self::Horizontal(f) => f.filter(u),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Analogue(f) => f.reset(),
            Self::Butterworth(f) => f.reset(),
            Self::Transition(f) => f.reset(),
            Self::Upward(f) => f.reset(),
            Self::Iso(f) => f.reset(),
            Self::Power(f) => f.reset(),
            Self::Horizontal(f) => f.reset(),
        }
    }
}

#[test]
fn filters_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("control-filters.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut worst = 0.0_f64;
    let mut compare = |kind: u32, i: usize, what: &str, value: f64, reference: f64| {
        let error = (value - reference).abs();
        worst = worst.max(error);
        assert!(
            error < TOLERANCE,
            "kind {kind} index {i} {what}: {value} vs {reference}"
        );
    };
    let mut scalar: Option<(u32, Scalar)> = None;
    let mut average = RunningAverage::new(5).unwrap();
    let mut second = MotionFilterSecondOrder::new(2., 4., STEP).unwrap();
    let mut third = MotionFilterThirdOrder::new(2., 4., 20., STEP).unwrap();
    let mut seat = SeatLogger::new(0.001).unwrap();
    let mut shock = ShockLogger::new(0.002).unwrap();
    let mut series: Vec<f64> = Vec::new();
    let mut references: Vec<f64> = Vec::new();
    let mut counts = [0usize; 8];
    for row in &rows {
        assert_eq!(row.len(), 12);
        let (kind, i) = (row[0] as u32, row[1] as usize);
        let (u, y) = (&row[2..6], &row[6..12]);
        match kind {
            1..=37 => {
                if i == 0 {
                    scalar = Some((kind, Scalar::make(kind).unwrap()));
                }
                let (_, f) = scalar.as_mut().unwrap();
                if i == 150 {
                    f.reset();
                }
                compare(kind, i, "output", f.filter(u[0]), y[0]);
                counts[0] += 1;
            }
            40 => {
                if i == 40 {
                    average.reset();
                }
                let mean = average.add(u[0]);
                if !(40..44).contains(&i) {
                    compare(kind, i, "mean", mean, y[0]);
                    if i >= 4 {
                        compare(kind, i, "std", average.std_dev(), y[1]);
                    }
                }
                counts[1] += 1;
            }
            41 => {
                series.push(u[0]);
                references.push(y[0]);
                if series.len() == 50 {
                    let out = moving_average(&series, u[1] as usize).unwrap();
                    for (k, (a, b)) in out.iter().zip(&references).enumerate() {
                        compare(kind, k, "average", *a, *b);
                    }
                    series.clear();
                    references.clear();
                }
                counts[2] += 1;
            }
            50 => {
                second.filter(u[0], u[1]).unwrap();
                // Read back through the ChMotionFilter interface.
                let m: &dyn MotionFilter = &second;
                for (k, (a, b)) in [m.filtered_pos(), m.filtered_vel(), m.filtered_acc()]
                    .into_iter()
                    .zip(y)
                    .enumerate()
                {
                    compare(kind, i, &format!("state {k}"), a, *b);
                }
                counts[3] += 1;
            }
            51 => {
                third.filter(u[0], u[1], u[2]).unwrap();
                let s = third.state();
                for (k, (a, b)) in [s.position, s.velocity, s.acceleration, third.jerk()]
                    .into_iter()
                    .zip(y)
                    .enumerate()
                {
                    compare(kind, i, &format!("state {k}"), a, *b);
                }
                counts[3] += 1;
            }
            60 => {
                series.push(u[0]);
                references.push(y[0]);
                if series.len() == 300 {
                    let out = weight_vertical(&series).unwrap();
                    for (k, (a, b)) in out.iter().zip(&references).enumerate() {
                        compare(kind, k, "weighted", *a, *b);
                    }
                    series.clear();
                    references.clear();
                }
                counts[4] += 1;
            }
            70 => {
                seat.add(u[0], Vec3::new(u[1], u[2], u[3])).unwrap();
                if (i + 1) % 100 == 0 {
                    let m = seat.metrics();
                    let first = [
                        m.input_rms.x,
                        m.input_rms.y,
                        m.input_rms.z,
                        m.weighted_rms.x,
                        m.weighted_rms.y,
                        m.weighted_rms.z,
                    ];
                    for (k, (a, b)) in first.into_iter().zip(y).enumerate() {
                        compare(kind, i, &format!("metric {k}"), a, *b);
                    }
                }
                counts[5] += 1;
            }
            71 => {
                let m = seat.metrics();
                let second = [
                    m.combined_rms,
                    m.crest_factor,
                    m.vdv,
                    m.mean_speed,
                    m.severity,
                    m.absorbed_power,
                ];
                for (k, (a, b)) in second.into_iter().zip(y).enumerate() {
                    compare(kind, i, &format!("metric {}", k + 6), a, *b);
                }
            }
            80 => {
                shock.add([u[0], u[1], u[2]]).unwrap();
                counts[6] += 1;
            }
            81 => {
                compare(kind, i, "Se", shock.se(), y[0]);
                compare(kind, i, "legacy Az", shock.legacy_az(), y[1]);
                counts[7] += 1;
            }
            _ => panic!("unknown kind {kind}"),
        }
    }
    println!(
        "{} rows; largest error {worst:e}; counts {counts:?}",
        rows.len()
    );
}

#[test]
fn invalid_filters_are_rejected() {
    assert!(Scalar::make(99).is_none());
    assert!(IntegralFilter::new(f64::NAN, 1.).is_none());
    assert!(Butterworth::new(Response::Highpass, 4, 0., 10.).is_none());
    assert!(MotionFilterThirdOrder::new(1., 1., 0., 0.01).is_none());
    assert!(RunningAverage::new(0).is_none());
    assert!(ShockLogger::new(f64::INFINITY).is_none());
    assert!(weight_vertical(&[f64::NAN]).is_none());
    let mut f = Butterworth::new(Response::Lowpass, 3, 0.001, 5.).unwrap();
    let y = f.filter(1.);
    assert!(f.filter(f64::INFINITY).is_nan());
    assert_eq!(f.filter(1.), {
        let mut g = Butterworth::new(Response::Lowpass, 3, 0.001, 5.).unwrap();
        g.filter(1.);
        g.filter(1.)
    });
    assert!(y > 0.);
}

#[test]
fn motion_filter_reset_clears_the_state() {
    let mut second = MotionFilterSecondOrder::new(2., 4., STEP).unwrap();
    let mut third = MotionFilterThirdOrder::new(2., 4., 20., STEP).unwrap();
    second.filter(1., 0.).unwrap();
    third.filter(1., 0., 0.).unwrap();
    for f in [&mut second as &mut dyn MotionFilter, &mut third] {
        assert!(f.filtered_vel() != 0. || f.filtered_acc() != 0.);
        f.reset();
        assert_eq!(
            [f.filtered_pos(), f.filtered_vel(), f.filtered_acc()],
            [0.; 3]
        );
    }
}
