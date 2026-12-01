//! ASM-04 Done-when 3: every residual block's analytic Jacobian matches central finite
//! differences on random poses and random (non-zero) increments.

use amg_core::{Quat, Transform, Vec3};
use amg_sketch::ParamId;
use amg_sketch::solve::Residual;

use super::rows::{Block, Rows, Side};
use super::{JointAxis, JointEval, JointKind, ValueSel};

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        #[allow(clippy::cast_precision_loss, reason = "53 random bits")]
        let u = (self.next() >> 11) as f64 / (1u64 << 53) as f64;
        lo + (hi - lo) * u
    }
    fn vec(&mut self, r: f64) -> Vec3 {
        Vec3::new(self.range(-r, r), self.range(-r, r), self.range(-r, r))
    }
    fn frame(&mut self, reach: f64) -> Transform {
        let q = Quat::from_xyzw(
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
        )
        .normalize();
        Transform::from_rotation_translation(q, self.vec(reach))
    }
}

fn slide(kind: JointKind) -> Vec3 {
    let j = JointEval {
        kind,
        motion_axis: JointAxis::Z,
        slide_axis: Some(JointAxis::X),
        a_path: Vec::new(),
        a: Transform::IDENTITY,
        b_path: Vec::new(),
        b: Transform::IDENTITY,
        limits: Vec::new(),
    };
    j.slide_dir()
}

/// Worst relative error of the block's Jacobian vs central differences at `x`.
fn fd_error(b: &Block, x: &[f64]) -> f64 {
    let m = b.rows();
    let n = b.params().len();
    let mut jac = vec![f64::NAN; m * n];
    b.jacobian(x, &mut jac);
    let mut worst = 0.0f64;
    for (c, p) in b.params().iter().enumerate() {
        let h = 1e-5;
        let mut xp = x.to_vec();
        let mut xm = x.to_vec();
        xp[p.index()] += h;
        xm[p.index()] -= h;
        let mut fp = vec![0.0; m];
        let mut fm = vec![0.0; m];
        b.eval(&xp, &mut fp);
        b.eval(&xm, &mut fm);
        for r in 0..m {
            let fd = (fp[r] - fm[r]) / (2.0 * h);
            let an = jac[r * n + c];
            let err = (fd - an).abs() / an.abs().max(1.0);
            worst = worst.max(err);
        }
    }
    worst
}

fn block(rng: &mut Rng, rows: Rows, sides: usize, fixed_first: bool) -> (Block, Vec<f64>) {
    // Two slots; sides alternate between them (side 0 fixed if asked).
    let sides: Vec<Side> = (0..sides)
        .map(|i| Side {
            slot: if fixed_first && i == 0 {
                None
            } else {
                Some(i % 2)
            },
            frame: rng.frame(50.0),
        })
        .collect();
    let params: Vec<ParamId> = (0..12).map(ParamId).collect();
    let centres = vec![rng.vec(40.0), rng.vec(40.0)];
    let x: Vec<f64> = (0..12)
        .map(|i| {
            if i % 6 < 3 {
                rng.range(-5.0, 5.0)
            } else {
                rng.range(-0.6, 0.6)
            }
        })
        .collect();
    (
        Block {
            rows,
            sides,
            params,
            centres,
            l: 73.0,
        },
        x,
    )
}

#[test]
fn every_residual_jacobian_matches_finite_differences_on_random_poses() {
    let mut rng = Rng(7);
    let mut worst = 0.0f64;
    let mut blocks = 0;
    for pose in 0..100 {
        let fixed = pose % 4 == 3;
        for kind in JointKind::ALL {
            let (b, x) = block(
                &mut rng,
                Rows::Joint {
                    kind,
                    slide: slide(kind),
                },
                2,
                fixed,
            );
            worst = worst.max(fd_error(&b, &x));
            blocks += 1;
            for &sel in kind.values() {
                let (b, x) = block(
                    &mut rng,
                    Rows::Value {
                        sel,
                        slide: slide(kind),
                        target: 0.3,
                    },
                    2,
                    fixed,
                );
                worst = worst.max(fd_error(&b, &x));
                blocks += 1;
            }
        }
        for (va, vb) in [
            (ValueSel::Rotation, ValueSel::Rotation),
            (ValueSel::Rotation, ValueSel::Slide),
            (ValueSel::SlideX, ValueSel::Yaw),
        ] {
            let (b, x) = block(
                &mut rng,
                Rows::Link {
                    a: (va, Vec3::Z, 0.0),
                    b: (vb, Vec3::X, 0.0),
                    k: -1.7,
                    c: 0.4,
                },
                4,
                fixed,
            );
            worst = worst.max(fd_error(&b, &x));
            blocks += 1;
        }
    }
    println!("ASM-04 FD check: {blocks} blocks, worst relative Jacobian error {worst:e}");
    assert!(worst < 1e-6, "worst relative error {worst:e}");
}
