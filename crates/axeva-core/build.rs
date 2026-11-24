use serde_json::Value;
use std::{env, fs, path::PathBuf};

fn main() {
    let source = "../../config/axeva-model.json";
    println!("cargo:rerun-if-changed={source}");
    let model: Value = serde_json::from_slice(&fs::read(source).expect("read Axeva model config"))
        .expect("parse Axeva model config");
    let servo_model = model["servo_model"].as_str().expect("servo model");
    let joints = model["joints"].as_array().expect("model joints");
    let names: Vec<_> = joints
        .iter()
        .map(|joint| joint["name"].as_str().expect("joint name"))
        .collect();
    let home: Vec<_> = joints
        .iter()
        .map(|joint| joint["home_rad"].as_f64().expect("joint home angle"))
        .collect();
    let limits: Vec<_> = joints
        .iter()
        .map(|joint| {
            let [lo, hi] = joint["limits_rad"]
                .as_array()
                .expect("joint limits")
                .as_slice()
            else {
                panic!("expected minimum and maximum joint limit");
            };
            let lo = lo.as_f64().expect("joint minimum");
            let hi = hi.as_f64().expect("joint maximum");
            assert!(
                lo.is_finite() && hi.is_finite() && lo < hi,
                "invalid joint limits"
            );
            [lo, hi]
        })
        .collect();
    let generated = format!(
        "pub const SERVO_MODEL: &str = {servo_model:?};\n\
         pub const JOINT_NAMES: [&str; NUM_JOINTS] = {names:?};\n\
         pub const HOME_POSITION: [f64; NUM_JOINTS] = {home:?};\n\
         pub const JOINT_LIMITS: [[f64; 2]; NUM_JOINTS] = {limits:?};\n"
    );
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo output directory"));
    fs::write(out.join("axeva_model.rs"), generated).expect("generate Axeva model constants");
}
