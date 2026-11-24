use crate::{
    config::PolicyConfig,
    control::{Action, OBS_LEN, Observation},
};
use axeva_core::model::{JOINT_NAMES, NUM_JOINTS};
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

pub struct OnnxPolicy(Session);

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
        check_tensor(input, "obs", OBS_LEN)?;
        check_tensor(output, "actions", NUM_JOINTS)?;

        check_metadata(&session, settings.action_scale)?;
        let mut policy = Self(session);
        policy.infer(&[0.0; OBS_LEN])?;
        Ok(policy)
    }

    pub fn infer(&mut self, obs: &Observation) -> Result<Action, Box<dyn Error>> {
        let input = TensorRef::from_array_view(([1usize, OBS_LEN], obs.as_slice()))?;
        let output = self.0.run(ort::inputs!["obs" => input])?;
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

fn check_metadata(session: &Session, action_scale: f64) -> Result<(), Box<dyn Error>> {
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
    for (key, expected) in [
        ("joint_names", JOINT_NAMES.as_slice()),
        ("observation_names", OBS_TERMS.as_slice()),
    ] {
        if let Some(values) = metadata.custom(key)
            && !values
                .split(',')
                .map(str::trim)
                .eq(expected.iter().copied())
        {
            return Err(format!("ONNX {key} does not match the Axeva policy contract").into());
        }
    }
    if let Some(values) = metadata.custom("action_scale") {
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

fn check_tensor(outlet: &Outlet, name: &str, width: usize) -> Result<(), Box<dyn Error>> {
    if outlet.name() == name
        && let ValueType::Tensor { ty, shape, .. } = outlet.dtype()
        && *ty == TensorElementType::Float32
        && matches!(&**shape, [1 | -1, n] if *n == width as i64)
    {
        return Ok(());
    }
    Err(format!(
        "expected ONNX {name}: float32[1,{width}], got {}: {:?}",
        outlet.name(),
        outlet.dtype()
    )
    .into())
}
