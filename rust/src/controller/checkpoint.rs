//! PID checkpoints preserve cached contributions even after gain changes.

use super::Pid;
use crate::archive::{Reader, Writer};

const TAG: [u8; 4] = *b"PIDS";

impl Pid {
    // Retuning preserves the previous terms, so multiplying the current gains
    // by the saved error and integral cannot reconstruct the last output.
    fn valid_checkpoint(&self) -> bool {
        self.time >= 0.0
            && self.output().is_finite()
            && (self.error != 0.0 || self.terms[0] == 0.0)
            && (self.integral != 0.0 || self.terms[1] == 0.0)
            && (self.time != 0.0
                || (self.error == 0.0 && self.integral == 0.0 && self.terms == [0.0; 3]))
    }

    /// Save gains, absolute time, input history and the last weighted terms.
    pub fn checkpoint(&self) -> Option<Vec<u8>> {
        if !self.valid_checkpoint() {
            return None;
        }
        let mut w = Writer::new(TAG);
        for value in self
            .gains
            .into_iter()
            .chain([self.time, self.error, self.integral])
            .chain(self.terms)
        {
            w.f64(value)?;
        }
        Some(w.finish())
    }

    /// Resume a PID, rejecting invalid histories and trailing data.
    pub fn from_checkpoint(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, TAG)?;
        let pid = Self {
            gains: [r.f64()?, r.f64()?, r.f64()?],
            time: r.f64()?,
            error: r.f64()?,
            integral: r.f64()?,
            terms: [r.f64()?, r.f64()?, r.f64()?],
        };
        (r.done() && pid.valid_checkpoint()).then_some(pid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retuned_controller_replays_exactly() {
        let mut pid = Pid::new(2., 3., 4.).unwrap();
        pid.update(2., 0.5).unwrap();
        pid.update(-1., 2.).unwrap();
        assert!(pid.set_gains(-2., 0.1, 0.5));
        let bytes = pid.checkpoint().unwrap();
        let mut restored = Pid::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for (error, time) in [(8., 2.), (3., 2.1), (1., 3.), (0., 1.), (4., 1.)] {
            assert_eq!(restored.update(error, time), pid.update(error, time));
            assert_eq!(restored.terms(), pid.terms());
        }
    }

    #[test]
    fn reset_and_corrupt_archives() {
        let bytes = Pid::default().checkpoint().unwrap();
        assert_eq!(Pid::from_checkpoint(&bytes).unwrap().output(), 0.);
        for len in 0..bytes.len() {
            assert!(Pid::from_checkpoint(&bytes[..len]).is_none());
        }
        let mut trailing = bytes;
        trailing.push(0);
        assert!(Pid::from_checkpoint(&trailing).is_none());
        let invalid = Pid {
            integral: f64::NAN,
            ..Pid::default()
        };
        assert!(invalid.checkpoint().is_none());
    }

    #[test]
    fn rejects_impossible_history_even_in_a_valid_envelope() {
        for history in [
            [-1., 0., 0., 0., 0., 0.],
            [0., 1., 0., 0., 0., 0.],
            [0., 0., 0., 0., 0., 1.],
            [1., 0., 1., 2., 1., 0.],
            [1., 1., 0., 1., 2., 0.],
            [1., 1., 1., f64::MAX, f64::MAX, 0.],
        ] {
            let mut w = Writer::new(TAG);
            for value in [1.; 3].into_iter().chain(history) {
                w.f64(value).unwrap();
            }
            assert!(Pid::from_checkpoint(&w.finish()).is_none());
        }
    }
}
