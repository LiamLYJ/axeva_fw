use crate::command::Twist;
use axeva_core::{
    io::{RobotIo, Sensors},
    model::{HOME_POSITION, JOINT_LIMITS, NUM_JOINTS},
};
use serde::Serialize;
use std::{error::Error, time::Instant};

pub const OBS_LEN: usize = 3 + 3 + 3 * NUM_JOINTS + 3;
pub type Observation = [f32; OBS_LEN];
pub type Action = [f32; NUM_JOINTS];

#[derive(Serialize)]
pub struct ControlSample {
    command: Twist,
    command_stale: bool,
    actions: Action,
    targets_rad: [f64; NUM_JOINTS],
    clamped_joints: usize,
    inference_us: u128,
    write_us: Option<u128>,
}

pub struct PolicyState {
    action_scale: f64,
    previous_action: Action,
    previous_sample: Option<([f64; NUM_JOINTS], Instant)>,
}

impl PolicyState {
    pub fn new(action_scale: f64) -> Self {
        Self {
            action_scale,
            previous_action: [0.0; NUM_JOINTS],
            previous_sample: None,
        }
    }

    pub fn step(
        &mut self,
        servo_output: Option<&mut dyn RobotIo>,
        sensors: &Sensors,
        sampled_at: Instant,
        command: (Twist, bool),
        infer: impl FnOnce(&Observation) -> Result<Action, Box<dyn Error>>,
    ) -> Result<ControlSample, Box<dyn Error>> {
        let (command, command_stale) = command;
        let observation = self.observation(sensors, sampled_at, command)?;
        let infer_start = Instant::now();
        let actions = infer(&observation)?;
        let inference_us = infer_start.elapsed().as_micros();
        if !actions.iter().all(|value| value.is_finite()) {
            return Err("non-finite policy action".into());
        }
        let mut clamped_joints = 0;
        let targets_rad = std::array::from_fn(|i| {
            let [lo, hi] = JOINT_LIMITS[i];
            let target = HOME_POSITION[i] + self.action_scale * f64::from(actions[i]);
            let clamped = target.clamp(lo, hi);
            clamped_joints += usize::from(clamped != target);
            clamped
        });
        let write_us = if let Some(io) = servo_output {
            let write_start = Instant::now();
            io.write_positions(&targets_rad)?;
            Some(write_start.elapsed().as_micros())
        } else {
            None
        };
        self.previous_action = actions;
        self.previous_sample = Some((sensors.joints.positions_rad, sampled_at));
        Ok(ControlSample {
            command,
            command_stale,
            actions,
            targets_rad,
            clamped_joints,
            inference_us,
            write_us,
        })
    }

    fn observation(
        &self,
        sensors: &Sensors,
        sampled_at: Instant,
        command: Twist,
    ) -> Result<Observation, Box<dyn Error>> {
        sensors.imu.validate()?;
        sensors.joints.validate()?;
        let [w, x, y, z] = sensors
            .imu
            .orientation_wxyz
            .ok_or("policy requires a valid body-to-world IMU orientation")?;
        // Inverse-rotate world down by the body-to-world quaternion.
        let gravity = [
            2.0 * (w * y - x * z),
            -2.0 * (w * x + y * z),
            x * x + y * y - w * w - z * z,
        ];
        let norm = gravity.iter().map(|v| v * v).sum::<f64>().sqrt();
        let positions = sensors.joints.positions_rad;
        let velocities = sensors.joints.velocities_rad_s.unwrap_or_else(|| {
            // FakeIo only reports position. Use the measured interval between samples.
            self.previous_sample
                .and_then(|(previous, at)| {
                    let dt = sampled_at.checked_duration_since(at)?.as_secs_f64();
                    (dt > 0.0).then(|| std::array::from_fn(|i| (positions[i] - previous[i]) / dt))
                })
                .unwrap_or([0.0; NUM_JOINTS])
        });
        let mut obs = [0.0; OBS_LEN];
        obs[0..3].copy_from_slice(&sensors.imu.angular_velocity_rad_s.map(|v| v as f32));
        obs[3..6].copy_from_slice(&gravity.map(|v| (v / norm) as f32));
        let relative: [f32; NUM_JOINTS] =
            std::array::from_fn(|i| (positions[i] - HOME_POSITION[i]) as f32);
        obs[6..20].copy_from_slice(&relative);
        obs[20..34].copy_from_slice(&velocities.map(|v| v as f32));
        obs[34..48].copy_from_slice(&self.previous_action);
        obs[48..51].copy_from_slice(&command.values());
        if !obs.iter().all(|value| value.is_finite()) {
            return Err("non-finite policy observation".into());
        }
        Ok(obs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use axeva_core::fake::fake_io;
    use std::{f64::consts::FRAC_1_SQRT_2, time::Duration};

    #[test]
    fn observation_order_and_feedback_match_axevas_policy() {
        let mut io = fake_io();
        io.set_torque(true).unwrap();
        let mut state = PolicyState::new(
            crate::config::RuntimeConfig::test_config()
                .policy
                .action_scale,
        );
        let mut sample = io.read().unwrap();
        sample.imu.angular_velocity_rad_s = [1.0, 2.0, 3.0];
        sample.imu.orientation_wxyz = Some([FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0, 0.0]);
        let at = Instant::now();
        let command = Twist {
            vx: 0.2,
            vy: -0.1,
            wz: 0.3,
        };
        let mut action = [0.01; NUM_JOINTS];
        action[0] = 100.0; // Position guard clamps the goal, while history keeps the raw action.
        let first = state
            .step(Some(&mut io), &sample, at, (command, false), |obs| {
                assert_eq!(&obs[0..6], &[1.0, 2.0, 3.0, 0.0, -1.0, 0.0]);
                assert_eq!(&obs[6..48], &[0.0; 42]);
                assert_eq!(&obs[48..], &command.values());
                Ok(action)
            })
            .unwrap();
        assert_eq!(first.clamped_joints, 1);
        assert_eq!(first.targets_rad[0], JOINT_LIMITS[0][1]);
        let sample = io.read().unwrap();
        state
            .step(
                Some(&mut io),
                &sample,
                at + Duration::from_millis(20),
                (Twist::default(), true),
                |obs| {
                    assert_eq!(&obs[34..48], &action);
                    assert_eq!(obs[7], 0.01f32);
                    assert!((obs[21] - 0.5).abs() < 1e-6);
                    assert_eq!(&obs[48..], &[0.0; 3]);
                    Ok([0.0; NUM_JOINTS])
                },
            )
            .unwrap();
    }

    #[test]
    fn unarmed_policy_produces_a_target_without_a_write() {
        let sample = fake_io().read().unwrap();
        let control = PolicyState::new(
            crate::config::RuntimeConfig::test_config()
                .policy
                .action_scale,
        )
        .step(
            None,
            &sample,
            Instant::now(),
            (Twist::default(), true),
            |_| Ok([0.01; NUM_JOINTS]),
        )
        .unwrap();
        assert_eq!(control.write_us, None);
        assert!((control.targets_rad[0] - 0.01).abs() < 1e-9);
    }

    #[test]
    fn invalid_inference_does_not_write_joints() {
        let mut io = fake_io();
        let sample = io.read().unwrap();
        let mut state = PolicyState::new(
            crate::config::RuntimeConfig::test_config()
                .policy
                .action_scale,
        );
        assert!(
            state
                .step(
                    Some(&mut io),
                    &sample,
                    Instant::now(),
                    (Twist::default(), true),
                    |_| { Ok([f32::NAN; NUM_JOINTS]) }
                )
                .is_err()
        );
        assert_eq!(io.into_parts().1.writes, 0);
    }
}
