use super::*;
use serde_json::{json, Value};
use std::f64::consts::{FRAC_PI_2, PI};

fn arm() -> Value {
    json!({
        "schema": SCHEMA_P15,
        "body": {
            "schema": SCHEMA_P1,
            "cargo": {"host": 0, "u": 0.4, "side": -1},
            "rods": [
                {"x": 0, "y": 0, "angle": 0, "length": 0.8, "layer": 0},
                {"x": 0.6, "y": 0, "angle": FRAC_PI_2, "length": 0.5, "layer": 1}
            ],
            "joints": [
                {"a": 0, "b": 1, "u": 0.75, "v": 0, "kind": "motor", "rate": 3, "torque": 1.5}
            ]
        },
        "controls": [{"mode": "speed", "second": -2.0}]
    })
}

fn parse(value: &Value) -> Result<Machine, String> {
    Machine::from_json(&value.to_string())
}

#[test]
fn both_versions_validate_before_indexing_or_assembly() {
    let v = arm();
    assert_eq!(parse(&v).unwrap().layout().sensors, 1);
    let legacy = parse(&v["body"]).unwrap();
    assert!(matches!(legacy.controls(), [Control::Constant {}]));
    assert_eq!(legacy.layout().sensors, 0);
    for (pointer, invalid, expected) in [
        ("/cargo/host", json!(2), "cargo_host"),
        ("/cargo/side", json!(0), "cargo_mount"),
        ("/joints/0/b", json!(2), "joint_index"),
        ("/joints/0/kind", json!({"motor": null}), "joint_kind"),
        ("/joints/0/v", json!(1), "anchor_mismatch"),
        ("/joints/0/torque", json!(5), "motor_range"),
        ("/joints/0/rate", json!(0), "motor_range"),
        ("/rods/1/layer", json!(0), "same_layer_pivot"),
        ("/schema", json!("wrong"), "bad_schema"),
    ] {
        let mut changed = v.clone();
        *changed["body"].pointer_mut(pointer).unwrap() = invalid;
        assert_eq!(parse(&changed).unwrap_err(), expected);
        assert_eq!(parse(&changed["body"]).unwrap_err(), expected);
    }
}

#[test]
fn controls_and_records_have_strict_shapes() {
    let mut v = arm();
    for control in [
        json!({"mode":"bogus"}),
        json!({"mode":"constant","side":0}),
        json!({"mode":"speed","second":9}),
        json!({"mode":"speed","second":0}),
        json!({"mode":"contact","second":2}),
        json!({"mode":"contact","second":2,"side":2}),
        json!({"mode":"periodic","second":2,"period":7,"phase":0}),
        json!({"mode":"hybrid","second":2,"period":8,"phase":4,"side":0}),
    ] {
        v["controls"][0] = control;
        assert!(parse(&v).is_err(), "{}", v["controls"][0]);
    }
    v["controls"] = json!([]);
    assert_eq!(parse(&v).unwrap_err(), "motor_count_mismatch");
    let mut v = arm();
    v["body"]["rods"][0] = json!([0, 0, 0, 0.8, 0]);
    assert!(parse(&v).is_err());
    let mut v = arm();
    v["body"]["joints"][0]["extra"] = json!(0);
    assert!(parse(&v).is_err());
}

fn rectangle() -> Value {
    let mut g = arm()["body"].take();
    g["rods"][1]["x"] = json!(0.8);
    g["rods"].as_array_mut().unwrap().extend([
        json!({"x":0.8, "y":0.5, "angle":PI, "length":0.8, "layer":0}),
        json!({"x":0, "y":0.5, "angle":-FRAC_PI_2, "length":0.5, "layer":1}),
    ]);
    g["joints"] = Value::Array(
        (0..4)
            .map(|i| {
                json!({
                    "a":i, "b":(i+1)%4, "u":1, "v":0, "kind":"pin", "rate":0, "torque":0
                })
            })
            .collect(),
    );
    g
}

#[test]
fn four_bar_mobility_is_checked_after_welds() {
    let mut g = rectangle();
    assert_eq!(parse(&g).unwrap().layout().body_count, 4);
    for (i, code) in ["locked_hinge", "parallel_hinges", "internal_hinge"]
        .iter()
        .enumerate()
    {
        g["joints"][i]["kind"] = json!("weld");
        assert_eq!(parse(&g).unwrap_err(), *code);
    }
    g["joints"][3]["kind"] = json!("weld");
    assert_eq!(parse(&g).unwrap().layout().body_count, 1);
    let mut g = rectangle();
    for (i, x) in [0.0, 0.8, 1.3, 0.5].iter().enumerate() {
        let r = &mut g["rods"][i];
        r["x"] = json!(x);
        r["y"] = json!(0);
        r["angle"] = json!(if i < 2 { 0.0 } else { PI });
    }
    assert_eq!(parse(&g).unwrap_err(), "singular_loop");
}

#[test]
fn weld_only_exempts_the_local_intersection() {
    let mut g = arm()["body"].take();
    g["rods"][1]["layer"] = json!(0);
    g["joints"][0]["kind"] = json!("weld");
    g["joints"][0]["torque"] = json!(0);
    g["joints"][0]["rate"] = json!(0);
    assert_eq!(parse(&g).unwrap().layout().body_count, 1);
    g["rods"][1]["angle"] = json!(PI);
    assert_eq!(parse(&g).unwrap_err(), "rod_overlap");
    g["rods"][1]["angle"] = json!(-FRAC_PI_2);
    g["cargo"]["u"] = json!(0.75);
    assert_eq!(parse(&g).unwrap_err(), "cargo_overlap");
}

#[test]
fn installed_sensor_counts_towards_stock() {
    // Three 1.2 m bars per row. Offsetting alternate rows folds the chain
    // inside the allowed span without letting same-layer rectangles overlap.
    let mut v = arm();
    let mut rods = Vec::new();
    let mut joints = Vec::new();
    let mut x = 0.0;
    let mut y = 0.0;
    // 0.7 * (9 * 1.2 + 2 * 0.21) + 9 * 0.04 + 0.18 = 8.394 kg.
    for i in 0..11 {
        let (angle, length) = match i {
            3 | 7 => (FRAC_PI_2, 0.21),
            4..=6 => (PI, 1.2),
            _ => (0.0, 1.2),
        };
        rods.push(json!({"x":x,"y":y,"angle":angle,"length":length,"layer":i%2}));
        x += length * angle.cos();
        y += length * angle.sin();
        if i > 0 {
            joints.push(json!({"a":i-1,"b":i,"u":1,"v":0,"kind":"pin","rate":0,"torque":0}));
        }
    }
    v["body"]["rods"] = Value::Array(rods);
    v["body"]["joints"] = Value::Array(joints);
    let j = &mut v["body"]["joints"][0];
    j["kind"] = json!("motor");
    j["rate"] = json!(1);
    j["torque"] = json!(1);
    assert!(parse(&v["body"]).is_ok());
    assert_eq!(parse(&v).unwrap_err(), "over_budget");
}

#[test]
fn window_median_includes_both_middle_values() {
    assert_eq!(median(&mut [2.0, -1.0, 10.0, 3.0]), 2.5);
    assert_eq!(median(&mut [-3.0, -1.0, -2.0]), -2.0);
    assert_eq!(median(&mut [0.0; 480]), 0.0);
}
