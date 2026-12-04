//! S17 MAT-02 Done-when (c), golden: a per-face appearance override on a fillet face survives
//! an upstream sketch edit through DOC-06 persistent naming, and a save / load.
//!
//! The case is `tests/golden/materials/face_override_fillet.json`; it is run with the DOC-13
//! corpus harness (`tnp_common`: `sketch`, `EXT`, `FIL`, `sketch_edit`, `saveload` macros on
//! the real S04 features). The override is stored as `BodyProps::face_appearances`
//! (`FaceSelector::Face`), exactly as the UI stores it, and read back with
//! `amg_doc::resolve_face_appearances`.
//!
//! Needs OCCT: `cargo nextest run -p amg-features --features occt --test materials_face_override`.
//! Without it only the case file is parsed.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test harness")]

mod tnp_common;

use std::path::Path;

use serde_json::Value;

fn case() -> Value {
    tnp_common::read_json(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/golden/materials/face_override_fillet.json"),
    )
}

#[test]
fn case_file_parses() {
    let c = case();
    for key in ["id", "script", "override", "before", "edit", "expect"] {
        assert!(c.get(key).is_some(), "missing {key}");
    }
    assert!(
        c["edit"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s.get("sketch_edit").is_some()),
        "the edit is an upstream sketch edit"
    );
}

#[cfg(feature = "occt")]
mod occt {
    use std::sync::Arc;

    use amg_doc::naming::{GeomSource, KernelGeom, default_kernel};
    use amg_doc::{
        BodyId, Evaluated, FaceSelector, MatchQuality, TopoKind, TopoRef, apply_command,
        assign_appearance, assign_face_appearance, resolve_face_appearances,
    };
    use amg_materials::{AppearanceId, builtin};
    use serde_json::Value;

    use super::case;
    use super::tnp_common::{Run, class_name, entity_ok, vec3};

    fn appearance(id: &Value) -> Arc<amg_materials::Appearance> {
        let id = AppearanceId::parse(id.as_str().unwrap()).unwrap();
        Arc::clone(builtin().appearance(&id).unwrap())
    }

    /// The face of `kind`/`class` of `body` whose centroid is nearest to `near` (unique).
    fn pick_face(state: &Evaluated, body: BodyId, p: &Value) -> (u32, TopoRef) {
        let near = amg_core::Point3::from_array(vec3(&p["near"]));
        let class = p["class"].as_str().unwrap();
        let geom = KernelGeom::new(state, default_kernel());
        let mut found: Vec<(f64, u32)> = geom
            .all(body, TopoKind::Face)
            .into_iter()
            .filter(|(_, fp)| class_name(fp) == class)
            .map(|(i, fp)| ((fp.centroid - near).length(), i))
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(!found.is_empty(), "pick {p}: nothing found");
        if found.len() > 1 {
            assert!(found[1].0 - found[0].0 > 1e-6, "pick {p}: tie");
        }
        let i = found[0].1;
        let r = amg_doc::topo_ref_at(state, default_kernel(), body, TopoKind::Face, i).unwrap();
        (i, r)
    }

    fn check_entity(state: &Evaluated, body: BodyId, index: u32, e: &Value) {
        let fp = KernelGeom::new(state, default_kernel())
            .fingerprint(body, TopoKind::Face, index)
            .expect("face fingerprint");
        entity_ok(e, &fp).unwrap_or_else(|m| panic!("{m}"));
    }

    #[test]
    fn c_fillet_face_override_survives_an_upstream_sketch_edit() {
        let c = case();
        let tmp = std::env::temp_dir().join(format!("amg-mat02-fillet-{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut run = Run::new(tmp.clone());
        for s in c["script"].as_array().unwrap() {
            run.step(s);
        }
        let ov = &c["override"];
        let body = BodyId {
            origin: run.feature(ov["body"]["origin"].as_str().unwrap()),
            slot: u32::try_from(ov["body"]["slot"].as_u64().unwrap()).unwrap(),
        };

        // Pick the fillet face and assign the override, as the UI does (one transaction).
        let base = run.eval_at(None);
        let (index_before, r) = pick_face(&base, body, &ov["pick"]);
        check_entity(&base, body, index_before, &c["before"]);
        let red = appearance(&ov["appearance"]);
        let grey = appearance(&ov["body_appearance"]);
        let mut cmds = assign_appearance(&run.design, &[body], &grey);
        for cmd in cmds.drain(..) {
            apply_command(&mut run.design, cmd).unwrap();
        }
        for cmd in assign_face_appearance(&run.design, body, &[FaceSelector::Face(r.clone())], &red)
        {
            apply_command(&mut run.design, cmd).unwrap();
        }
        let fa = resolve_face_appearances(&run.design, &base, default_kernel(), body);
        assert!(fa.problems.is_empty() && fa.warnings.is_empty(), "{fa:?}");
        assert_eq!(
            fa.faces.keys().copied().collect::<Vec<_>>(),
            vec![index_before]
        );

        // Upstream sketch edit (and save / load), then recompute.
        for s in c["edit"].as_array().unwrap() {
            run.step(s);
        }
        let after = run.eval_at(None);
        assert!(
            super::tnp_common::first_error(&after).is_none(),
            "{:?}",
            super::tnp_common::first_error(&after)
        );
        let exp = &c["expect"];

        // The stored reference resolves exactly…
        let rec =
            amg_doc::naming::resolve(&after, default_kernel(), &run.design.meta().tolerance, &r);
        let hit = rec.first().expect("the stored face reference resolves");
        assert_eq!(
            format!("{:?}", hit.quality),
            exp["quality"].as_str().unwrap()
        );
        assert_eq!(hit.quality, MatchQuality::Exact);
        assert_eq!(hit.warning, None);

        // …and the override lands on the fillet face of the edited body, nowhere else.
        let props = run.design.body_props(body);
        assert_eq!(
            props.face_appearances.len(),
            1,
            "the override survived save/load"
        );
        let fa = resolve_face_appearances(&run.design, &after, default_kernel(), body);
        assert!(fa.problems.is_empty(), "{:?}", fa.problems);
        assert!(fa.warnings.is_empty(), "{:?}", fa.warnings);
        assert_eq!(
            fa.faces.len() as u64,
            exp["faces_with_override"].as_u64().unwrap()
        );
        let (&index_after, a) = fa.faces.iter().next().unwrap();
        assert_eq!(a.id, red.id);
        check_entity(&after, body, index_after, &exp["entity"]);
        // The rest of the body keeps the body appearance.
        assert_eq!(run.design.body_appearance(body).unwrap().id, grey.id);
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
