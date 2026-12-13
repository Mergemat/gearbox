use super::*;

fn file(layers: &[(usize, usize, Vec<f32>, Vec<f32>)], mean: f32, std: f32) -> Vec<u8> {
    file_as(FORMAT, layers, mean, std)
}

fn file_as(format: u32, layers: &[(usize, usize, Vec<f32>, Vec<f32>)], mean: f32, std: f32) -> Vec<u8> {
    let mut out = MAGIC.to_vec();
    let words = [format, observe::VERSION, observe::LEN as u32, PERIOD, STEER.len() as u32];
    for w in words {
        out.extend(w.to_le_bytes());
    }
    let header = STEER.iter().copied().chain([mean; observe::LEN]).chain([std; observe::LEN]);
    for v in header {
        out.extend(v.to_le_bytes());
    }
    out.extend((layers.len() as u32).to_le_bytes());
    for (inputs, outputs, weights, bias) in layers {
        out.extend((*inputs as u32).to_le_bytes());
        out.extend((*outputs as u32).to_le_bytes());
        for v in weights.iter().chain(bias) {
            out.extend(v.to_le_bytes());
        }
    }
    out
}

fn values(count: usize, seed: u32) -> Vec<f32> {
    let mut bits = seed;
    (0..count)
        .map(|_| {
            bits = bits.wrapping_mul(1664525).wrapping_add(1013904223);
            ((bits >> 8) as f32 / 16777216.0 - 0.5) * 0.2
        })
        .collect()
}

fn two_layers() -> Vec<(usize, usize, Vec<f32>, Vec<f32>)> {
    layers_to(OUTPUTS)
}

fn layers_to(outputs: usize) -> Vec<(usize, usize, Vec<f32>, Vec<f32>)> {
    let hidden = 24;
    vec![
        (observe::LEN, hidden, values(observe::LEN * hidden, 3), values(hidden, 5)),
        (hidden, outputs, values(hidden * outputs, 7), values(outputs, 11)),
    ]
}

#[test]
fn eval_normalises_inputs_and_matches_a_plain_layer_by_layer_sum() {
    let layers = two_layers();
    let net = Net::read(&file(&layers, 0.5, 2.0)).unwrap();
    assert_eq!(net.period(), Some(PERIOD));
    let obs = values(observe::LEN, 13).iter().map(|v| v * 40.0).collect::<Vec<_>>();
    let mut x: Vec<f64> = obs.iter().map(|&v| (f64::from(v) - 0.5) / 2.0).collect();
    for (k, (inputs, outputs, weights, bias)) in layers.iter().enumerate() {
        x = (0..*outputs)
            .map(|o| {
                let sum = (0..*inputs).map(|i| x[i] * f64::from(weights[i * outputs + o])).sum::<f64>();
                let y = f64::from(bias[o]) + sum;
                if k == 0 { y.max(0.0) } else { y }
            })
            .collect();
    }
    let verdict = net.eval(&obs);
    let got: Vec<f32> = verdict.steer_logits.iter().copied().chain([verdict.gas, verdict.brake]).collect();
    for (a, b) in got.iter().zip(&x) {
        assert!((f64::from(*a) - b).abs() < 1e-5, "{a} vs {b}");
    }
}

#[test]
fn controls_take_the_first_best_steering_bin_and_independent_pedals() {
    for bin in 0..STEER.len() {
        for (gas, brake, pedals) in
            [(-1.0, 0.0, [0.0, 0.0]), (0.01, -1.0, [1.0, 0.0]), (1.0, 2.0, [1.0, 1.0])]
        {
            let mut verdict =
                Verdict { steer_logits: [0.0; STEER.len()], gas, brake, respawn_logits: [0.0; RESPAWNS] };
            verdict.steer_logits[bin] = 1.0;
            verdict.steer_logits[(bin + 3) % STEER.len()] = 1.0;
            let controls = verdict.controls();
            assert_eq!(controls.steer, STEER[bin.min((bin + 3) % STEER.len())]);
            assert_eq!([controls.gas, controls.brake], pedals);
        }
    }
}

#[test]
fn a_respawn_head_adds_three_outputs_and_networks_without_it_never_respawn() {
    let obs = values(observe::LEN, 13).iter().map(|v| v * 40.0).collect::<Vec<_>>();
    let plain = Net::read(&file(&two_layers(), 0.5, 2.0)).unwrap();
    assert!(!plain.respawns());
    assert_eq!(plain.eval(&obs).respawn(), Respawn::None);
    let mut layers = layers_to(OUTPUTS + RESPAWNS);
    let head = Net::read(&file_as(FORMAT_RESPAWN, &layers, 0.5, 2.0)).unwrap();
    assert!(head.respawns() && head.widen().respawns());
    assert_eq!(Net::read(&head.write()).unwrap().write(), head.write());
    let driving = |v: &Verdict| (v.steer_logits, v.gas, v.brake);
    let first = driving(&head.eval(&obs));
    for (choice, respawn) in Respawn::ALL.into_iter().enumerate() {
        for (k, bias) in layers[1].3[OUTPUTS..].iter_mut().enumerate() {
            *bias = if k == choice { 1e4 } else { -1e4 };
        }
        let verdict = Net::read(&file_as(FORMAT_RESPAWN, &layers, 0.5, 2.0)).unwrap().eval(&obs);
        assert_eq!(verdict.respawn(), respawn);
        assert_eq!(driving(&verdict), first);
    }
    assert!(Net::read(&file_as(FORMAT_RESPAWN, &two_layers(), 0.5, 2.0)).is_err());
    assert!(Net::read(&file(&layers, 0.5, 2.0)).is_err());
}

#[test]
fn a_widened_v8_network_reads_v9_and_decides_as_before() {
    let net = Net::read(&file(&two_layers(), 0.5, 2.0)).unwrap();
    let wide = net.widen();
    assert_eq!([wide.version(), wide.inputs() as u32], [9, observe::LEN_V9 as u32]);
    let again = Net::read(&wide.write()).unwrap();
    assert_eq!(again.write(), wide.write());
    let obs = values(observe::LEN_V9, 17).iter().map(|v| v * 40.0).collect::<Vec<_>>();
    let verdict = net.eval(&obs);
    assert_eq!(verdict, net.eval(&obs[..observe::LEN]));
    assert_eq!(verdict, again.eval(&obs));
}

#[test]
fn other_formats_versions_shapes_and_damaged_files_are_refused() {
    let valid = file(&two_layers(), 0.0, 1.0);
    assert!(Net::read(&valid).is_ok());
    for offset in [0, 4, 8, 12, 20, 24] {
        let mut bytes = valid.clone();
        bytes[offset] ^= 1;
        assert!(Net::read(&bytes).is_err(), "byte {offset}");
    }
    assert!(Net::read(&file(&two_layers(), 0.0, 0.0)).is_err());
    let mut short = two_layers();
    short.pop();
    assert!(Net::read(&file(&short, 0.0, 1.0)).is_err());
    for end in [0, 4, 20, valid.len() - 1] {
        assert!(Net::read(&valid[..end]).is_err());
    }
    let mut trailing = valid;
    trailing.push(0);
    assert!(Net::read(&trailing).is_err());
}

fn plan_file(respawns: u32, layers: &[(usize, usize, Vec<f32>, Vec<f32>)], given: &[f32]) -> Vec<u8> {
    let len = observe::LEN as u32;
    let words = [FORMAT_PLAN, observe::VERSION, len, respawns, HOLD, COMPONENTS, len];
    let mut out = MAGIC.to_vec();
    out.extend(words.iter().flat_map(|w| w.to_le_bytes()));
    out.extend([0.5f32; observe::LEN].iter().chain(&[2.0f32; observe::LEN]).flat_map(|v| v.to_le_bytes()));
    out.extend(0u32.to_le_bytes());
    out.extend((layers.len() as u32).to_le_bytes());
    for (inputs, outputs, weights, bias) in layers {
        out.extend([*inputs as u32, *outputs as u32].iter().flat_map(|w| w.to_le_bytes()));
        out.extend(weights.iter().chain(bias).flat_map(|v| v.to_le_bytes()));
    }
    out.extend(given.iter().flat_map(|v| v.to_le_bytes()));
    out
}

#[test]
fn plans_decode_steering_and_hold_with_explicit_options() {
    let (h, c) = (HOLD as usize, COMPONENTS as usize);
    let mut layers = layers_to(h + 3 * c + 2 + RESPAWNS);
    layers[1].2.iter_mut().for_each(|w| *w = 0.0);
    let bias = &mut layers[1].3;
    bias.iter_mut().for_each(|b| *b = -1.0);
    bias[36] = 2.0;
    bias[h..h + 2 * c].copy_from_slice(&[0.2, 0.7, -0.4, 1.8]);
    bias[h + 3 * c] = 0.5;
    bias[h + 3 * c + 2 + 2] = 5.0;
    let mut given = vec![0.0; HOLD_GIVEN * h];
    given[2 * h + 9] = 4.0;
    given[3 * h + 70] = 100.0;
    let bytes = plan_file(1, &layers, &given);
    let net = Net::read_with(&bytes, Decode { mean_steer: false, max_hold: usize::MAX }).unwrap();
    assert_eq!((net.period(), net.hold()), (None, Some(HOLD)));
    assert_eq!(Net::read(&net.write()).unwrap().write(), net.write());
    let plan = net.plan(&values(observe::LEN, 13));
    assert_eq!(plan.controls, vec![Controls { steer: 1.0, gas: 1.0, brake: 0.0 }; 10]);
    assert_eq!(plan.respawn, Respawn::Standing);
    let mean = Net::read_with(&bytes, Decode { mean_steer: true, max_hold: 1 }).unwrap();
    let short = mean.plan(&values(observe::LEN, 13));
    assert_eq!(short.controls.len(), 1);
    assert!((short.controls[0].steer - 0.4714431).abs() < 1e-6);
    assert_eq!(short.respawn, plan.respawn);
    assert_eq!(mean.write(), bytes);
    assert!(Net::read(&plan_file(0, &layers, &given)).is_err());
    assert!(Net::read(&plan_file(1, &layers, &given[1..])).is_err());
    let binned = Net::read(&file(&two_layers(), 0.5, 2.0)).unwrap();
    let obs = values(observe::LEN, 17);
    let verdict = binned.eval(&obs);
    assert_eq!(binned.plan(&obs).controls, vec![verdict.controls(); PERIOD as usize]);
}
