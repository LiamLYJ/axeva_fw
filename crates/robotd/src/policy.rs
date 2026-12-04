use crate::{
    command::CommandMode,
    config::PolicyConfig,
    control::{Action, TRANSITION_OBS_LEN, VELOCITY_OBS_LEN},
};
use axeva_core::model::{HOME_POSITION, JOINT_NAMES, NUM_JOINTS};
use ort::{
    session::Session,
    tensor::TensorElementType,
    value::{Outlet, TensorRef, ValueType},
};
use std::{
    error::Error,
    io,
    path::{Path, PathBuf},
};

pub struct OnnxPolicy {
    session: Session,
    command_mode: CommandMode,
}

impl OnnxPolicy {
    pub fn load(
        model: &Path,
        runtime: Option<&Path>,
        settings: &PolicyConfig,
    ) -> Result<Self, Box<dyn Error>> {
        let library = runtime
            .map(Path::to_owned)
            .or_else(|| std::env::var_os("ORT_DYLIB_PATH").map(PathBuf::from))
            .unwrap_or_else(|| {
                if cfg!(target_os = "macos") {
                    settings.ort_library_macos.clone()
                } else {
                    settings.ort_library_linux.clone()
                }
            });
        ort::init_from(&library)
            .map_err(|error| {
                io::Error::other(format!(
                    "loading ONNX Runtime from {}: {error}",
                    library.display()
                ))
            })?
            .commit();
        let session = Session::builder()?
            .with_intra_threads(settings.intra_threads.get())?
            .commit_from_file(model)
            .map_err(|error| io::Error::other(format!("loading {}: {error}", model.display())))?;
        let ([input], [output]) = (session.inputs(), session.outputs()) else {
            return Err("expected one ONNX input (obs) and one output (actions)".into());
        };
        let width = tensor_width(input, "obs")?;
        let command_mode = match width {
            VELOCITY_OBS_LEN => CommandMode::Velocity,
            TRANSITION_OBS_LEN => CommandMode::Transition,
            _ => {
                return Err(format!(
                    "unsupported ONNX obs width {width}. Expected {TRANSITION_OBS_LEN} (val) or {VELOCITY_OBS_LEN} (vx, vy, wz)"
                )
                .into());
            }
        };
        let action_width = tensor_width(output, "actions")?;
        if action_width != NUM_JOINTS {
            return Err(
                format!("expected ONNX actions width {NUM_JOINTS}, got {action_width}").into(),
            );
        }

        check_metadata(&session, settings.action_scale, command_mode)?;
        let mut policy = Self {
            session,
            command_mode,
        };
        policy.infer(&[0.0; VELOCITY_OBS_LEN][..width])?;
        Ok(policy)
    }

    pub fn command_mode(&self) -> CommandMode {
        self.command_mode
    }

    pub fn infer(&mut self, obs: &[f32]) -> Result<Action, Box<dyn Error>> {
        let input = TensorRef::from_array_view(([1usize, obs.len()], obs))?;
        let output = self.session.run(ort::inputs!["obs" => input])?;
        let (shape, values) = output
            .get("actions")
            .ok_or("ONNX inference did not produce actions")?
            .try_extract_tensor::<f32>()?;
        if **shape != [1, NUM_JOINTS as i64] || !values.iter().all(|value| value.is_finite()) {
            return Err("ONNX inference must return float32[1,14] with finite actions".into());
        }
        Ok(values.try_into()?)
    }
}

fn check_metadata(
    session: &Session,
    action_scale: f64,
    command_mode: CommandMode,
) -> Result<(), Box<dyn Error>> {
    const OBS_TERMS: [&str; 6] = [
        "base_ang_vel",
        "projected_gravity",
        "joint_pos",
        "joint_vel",
        "actions",
        "command",
    ];
    // Axeva's exporter records these fields. Shape-only test models may omit them.
    let metadata = session.metadata()?;
    let keys = metadata.custom_keys()?;
    let declared_value = |key: &str| {
        keys.iter()
            .any(|name| name == key)
            .then(|| metadata.custom(key).unwrap_or_default())
    };
    if command_mode == CommandMode::Transition
        && let Some(names) = declared_value("command_names")
        && names.trim() != "val"
    {
        return Err("49-input ONNX command_names must be val when declared".into());
    }
    for (key, expected) in [
        ("joint_names", JOINT_NAMES.as_slice()),
        ("observation_names", OBS_TERMS.as_slice()),
    ] {
        if let Some(values) = declared_value(key)
            && !values
                .split(',')
                .map(str::trim)
                .eq(expected.iter().copied())
        {
            return Err(format!("ONNX {key} does not match the Axeva policy contract").into());
        }
    }
    if let Some(values) = declared_value("default_joint_pos") {
        let home = values
            .split(',')
            .map(|v| v.trim().parse::<f64>())
            .collect::<Result<Vec<_>, _>>()?;
        // The mjlab exporter serializes angles to three decimal places.
        if home.len() != NUM_JOINTS
            || !home
                .iter()
                .zip(HOME_POSITION)
                .all(|(value, expected)| (value - expected).abs() <= 0.000501)
        {
            return Err("ONNX default_joint_pos differs from the firmware HOME frame".into());
        }
    }
    if let Some(values) = declared_value("action_scale") {
        let scales = values
            .split(',')
            .map(|value| value.trim().parse::<f64>())
            .collect::<Result<Vec<_>, _>>()?;
        if !matches!(scales.len(), 1 | NUM_JOINTS)
            || scales.iter().any(|scale| *scale != action_scale)
        {
            return Err(format!(
                "ONNX action_scale must match the configured scale {action_scale}"
            )
            .into());
        }
    }
    Ok(())
}

fn tensor_width(outlet: &Outlet, name: &str) -> Result<usize, Box<dyn Error>> {
    if outlet.name() == name
        && let ValueType::Tensor { ty, shape, .. } = outlet.dtype()
        && *ty == TensorElementType::Float32
        && let [1 | -1, width] = &**shape
        && *width > 0
    {
        return Ok(usize::try_from(*width)?);
    }
    Err(format!(
        "expected ONNX {name}: a float32 tensor with batch 1 or dynamic and a fixed feature width, got {}: {:?}",
        outlet.name(),
        outlet.dtype()
    )
    .into())
}
