//! Monotone C1 cubic interpolation of unchanged taught waypoints.
//! Units: encoder counts and milliseconds. Endpoint velocities are zero.
use super::hold::{count, wire_count};
use std::error::Error;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
pub const TICK_MS: u64 = 10;
pub const MAX_STEP: u16 = 8;
pub const MAX_ADVANCE_MS: u64 = 20;

pub struct Path {
    pub points: Vec<Vec<u16>>,
    pub durations_ms: Vec<f64>,
    slopes: Vec<Vec<f64>>,
}
impl Path {
    pub fn new(points: Vec<Vec<u16>>, durations_ms: Vec<f64>) -> Result<Self> {
        let n = points.first().map_or(0, Vec::len);
        if points.len() < 2
            || durations_ms.len() + 1 != points.len()
            || n == 0
            || points.iter().any(|p| p.len() != n || p.contains(&0x8000))
            || durations_ms.iter().any(|d| !d.is_finite() || *d <= 0.0)
        {
            return Err("invalid smooth path dimensions/range/duration".into());
        }
        let mut slopes = vec![vec![0.0; n]; points.len()];
        for i in 1..points.len() - 1 {
            let (h0, h1) = (durations_ms[i - 1], durations_ms[i]);
            for j in 0..n {
                let d0 = (f64::from(count(points[i][j])) - f64::from(count(points[i - 1][j]))) / h0;
                let d1 = (f64::from(count(points[i + 1][j])) - f64::from(count(points[i][j]))) / h1;
                // Weighted harmonic mean: flat sections/reversals get zero velocity.
                if d0 * d1 > 0.0 {
                    let (w0, w1) = (2.0 * h1 + h0, h1 + 2.0 * h0);
                    slopes[i][j] = (w0 + w1) / (w0 / d0 + w1 / d1);
                }
            }
        }
        Ok(Self {
            points,
            durations_ms,
            slopes,
        })
    }
    pub fn value(&self, i: usize, j: usize, u: f64) -> f64 {
        let (a, b) = (
            f64::from(count(self.points[i][j])),
            f64::from(count(self.points[i + 1][j])),
        );
        let (u2, u3) = (u * u, u * u * u);
        let h = self.durations_ms[i];
        (2.0 * u3 - 3.0 * u2 + 1.0) * a
            + (u3 - 2.0 * u2 + u) * h * self.slopes[i][j]
            + (-2.0 * u3 + 3.0 * u2) * b
            + (u3 - u2) * h * self.slopes[i + 1][j]
    }
    pub fn positions(&self, i: usize, u: f64) -> Vec<u16> {
        if u >= 1.0 {
            return self.points[i + 1].clone();
        }
        (0..self.points[i].len())
            .map(|j| wire_count(self.value(i, j, u).round() as i32))
            .collect()
    }
    /// Slow virtual time when the denser step cap binds; never skip ahead to catch up.
    pub fn advance(&self, i: usize, u: f64, dt_ms: f64, previous: &[u16]) -> (f64, Vec<u16>) {
        let desired = (u + dt_ms.min(MAX_ADVANCE_MS as f64) / self.durations_ms[i]).min(1.0);
        let fits = |v: f64| {
            self.positions(i, v)
                .iter()
                .zip(previous)
                .all(|(a, b)| count(*a).abs_diff(count(*b)) <= u32::from(MAX_STEP))
        };
        let next = if fits(desired) {
            desired
        } else {
            let (mut lo, mut hi) = (u, desired);
            for _ in 0..30 {
                let mid = (lo + hi) / 2.0;
                if fits(mid) { lo = mid } else { hi = mid }
            }
            lo
        };
        (next, self.positions(i, next))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_invalid_shapes_values_and_durations() {
        for (p, d) in [
            (vec![], vec![]),
            (vec![vec![0]], vec![]),
            (vec![vec![0], vec![0x8000]], vec![10.0]),
            (vec![vec![0], vec![1, 2]], vec![10.0]),
            (vec![vec![0], vec![1]], vec![f64::NAN]),
            (vec![vec![0], vec![1]], vec![0.0]),
        ] {
            assert!(Path::new(p, d).is_err());
        }
    }
    #[test]
    fn monotone_bounded_exact_and_c1_for_flat_reversing_and_unequal_segments() {
        let p = Path::new(
            vec![
                vec![0, 4095, 40],
                vec![0, 4000, 40],
                vec![128, 3000, 41],
                vec![256, 3200, 41],
                vec![256, 3200, 40],
            ],
            vec![10.0, 260.0, 130.0, 520.0],
        )
        .unwrap();
        for i in 0..p.durations_ms.len() {
            assert_eq!(p.positions(i, 0.0), p.points[i]);
            assert_eq!(p.positions(i, 1.0), p.points[i + 1]);
            for j in 0..3 {
                let (a, b) = (f64::from(p.points[i][j]), f64::from(p.points[i + 1][j]));
                let mut last = a;
                for k in 0..=1000 {
                    let v = p.value(i, j, k as f64 / 1000.0);
                    assert!(v >= a.min(b) - 1e-8 && v <= a.max(b) + 1e-8);
                    assert!((v - last) * (b - a) >= -1e-8);
                    last = v;
                }
                if i > 0 {
                    let eps = 1e-6;
                    let left = (p.value(i - 1, j, 1.0) - p.value(i - 1, j, 1.0 - eps))
                        / (eps * p.durations_ms[i - 1]);
                    let right =
                        (p.value(i, j, eps) - p.value(i, j, 0.0)) / (eps * p.durations_ms[i]);
                    assert!((left - right).abs() < 1e-4);
                }
            }
        }
        assert!(p.slopes.first().unwrap().iter().all(|v| *v == 0.0));
        assert!(p.slopes.last().unwrap().iter().all(|v| *v == 0.0));
    }
    #[test]
    fn dense_steps_reach_endpoint_without_catchup_after_delay() {
        let p = Path::new(vec![vec![1000, 2000], vec![1128, 1872]], vec![260.0]).unwrap();
        let mut u = 0.0;
        let mut previous = p.points[0].clone();
        let mut frames = 0;
        while u < 1.0 {
            let (v, next) = p.advance(0, u, if frames == 3 { 1000.0 } else { 10.0 }, &previous);
            assert!(v > u && v - u <= 20.0 / 260.0 + 1e-9);
            assert!(previous.iter().zip(&next).all(|(a, b)| a.abs_diff(*b) <= 8));
            u = v;
            previous = next;
            frames += 1;
            assert!(frames < 100);
        }
        assert_eq!(previous, vec![1128, 1872]);
        assert!(frames > 16);
    }
}
