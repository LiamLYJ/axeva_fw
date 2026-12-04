use crate::command::Command;
use axeva_core::{
    io::{RobotIo, Sensors},
    model::{HOME_POSITION, JOINT_LIMITS, NUM_JOINTS},
};
use serde::Serialize;
use std::{error::Error, time::Instant};

const COMMON_OBS_LEN: usize = 3 + 3 + 3 * NUM_JOINTS;
pub const VELOCITY_OBS_LEN: usize = COMMON_OBS_LEN + 3;
pub const TRANSITION_OBS_LEN: usize = COMMON_OBS_LEN + 1;
pub type Action = [f32; NUM_JOINTS];

#[derive(Serialize)]
pub struct ControlSample {
    command: Command,
    command_stale: bool,
    actions: Action,
    targets_rad: [f64; NUM_JOINTS],
    estimated_linear_acceleration_body_m_s2: [f64; 3],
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
        command: (Command, bool),
        infer: impl FnOnce(&[f32]) -> Result<Action, Box<dyn Error>>,
    ) -> Result<ControlSample, Box<dyn Error>> {
        let (command, command_stale) = command;
        let mut observation = self.observation(sensors, sampled_at)?;
        let observation = match command {
            Command::Velocity(twist) => {
                observation[COMMON_OBS_LEN..].copy_from_slice(&twist.values());
                &observation[..]
            }
            Command::Transition(transition) => {
                observation[COMMON_OBS_LEN] = f32::from(transition.val);
                &observation[..TRANSITION_OBS_LEN]
            }
        };
        if !observation.iter().all(|value| value.is_finite()) {
            return Err("non-finite policy observation".into());
        }
        let infer_start = Instant::now();
        let actions = infer(observation)?;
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
        // Transition previews before arming must not become applied-action history.
        if write_us.is_some() || matches!(command, Command::Velocity(_)) {
            self.previous_action = actions;
        }
        self.previous_sample = Some((sensors.joints.positions_rad, sampled_at));
        Ok(ControlSample {
            command,
            command_stale,
            actions,
            targets_rad,
            estimated_linear_acceleration_body_m_s2: sensors
                .imu
                .estimated_linear_acceleration_body_m_s2,
            clamped_joints,
            inference_us,
            write_us,
        })
    }

    fn observation(
        &self,
        sensors: &Sensors,
        sampled_at: Instant,
    ) -> Result<[f32; VELOCITY_OBS_LEN], Box<dyn Error>> {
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
        let mut obs = [0.0; VELOCITY_OBS_LEN];
        obs[0..3].copy_from_slice(&sensors.imu.angular_velocity_rad_s.map(|v| v as f32));
        obs[3..6].copy_from_slice(&gravity.map(|v| (v / norm) as f32));
        let relative: [f32; NUM_JOINTS] =
            std::array::from_fn(|i| (positions[i] - HOME_POSITION[i]) as f32);
        obs[6..20].copy_from_slice(&relative);
        obs[20..34].copy_from_slice(&velocities.map(|v| v as f32));
        obs[34..48].copy_from_slice(&self.previous_action);
        Ok(obs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::{CommandMode, Transition, Twist};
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
            .step(
                Some(&mut io),
                &sample,
                at,
                (Command::Velocity(command), false),
                |obs| {
                    assert_eq!(&obs[0..6], &[1.0, 2.0, 3.0, 0.0, -1.0, 0.0]);
                    assert_eq!(&obs[6..48], &[0.0; 42]);
                    assert_eq!(&obs[48..], &command.values());
                    Ok(action)
                },
            )
            .unwrap();
        assert_eq!(first.clamped_joints, 1);
        assert_eq!(first.targets_rad[0], JOINT_LIMITS[0][1]);
        let sample = io.read().unwrap();
        state
            .step(
                Some(&mut io),
                &sample,
                at + Duration::from_millis(20),
                (CommandMode::Velocity.idle(), true),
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
            (CommandMode::Velocity.idle(), true),
            |_| Ok([0.01; NUM_JOINTS]),
        )
        .unwrap();
        assert_eq!(control.write_us, None);
        assert!((control.targets_rad[0] - HOME_POSITION[0] - 0.01).abs() < 1e-9);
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
                    (CommandMode::Velocity.idle(), true),
                    |_| { Ok([f32::NAN; NUM_JOINTS]) }
                )
                .is_err()
        );
        assert_eq!(io.into_parts().1.writes, 0);
    }

    #[test]
    fn transition_obs_has_one_command_and_tracks_only_applied_actions() {
        let mut io = fake_io();
        io.set_torque(true).unwrap();
        let sample = io.read().unwrap();
        let mut state = PolicyState::new(1.0);
        let now = Instant::now();
        let rise = (Command::Transition(Transition { val: 1 }), false);
        let seat = (Command::Transition(Transition { val: -1 }), false);
        for output in [None, Some(&mut io as &mut dyn RobotIo)] {
            state
                .step(output, &sample, now, rise, |obs| {
                    assert_eq!(obs.len(), 49);
                    assert_eq!(obs[48], 1.0);
                    assert_eq!(obs[34..48], [0.0; NUM_JOINTS]);
                    Ok([0.1; NUM_JOINTS])
                })
                .unwrap();
        }
        state
            .step(None, &sample, now, seat, |obs| {
                assert_eq!(obs[48], -1.0);
                assert_eq!(obs[34..48], [0.1; NUM_JOINTS]);
                Ok([0.0; NUM_JOINTS])
            })
            .unwrap();
    }
}
