//! MAT-02 (S17): the full appearance model (emissive, transmission / IOR, clear coat, texture
//! references), its TOML form, the built-in appearance entries and the 3MF display mapping.
//!
//! Done-when (a): MAT-01 appearance files still load unchanged (`a_*` tests).
//! Done-when (b): `to_3mf` → `from_3mf` keeps the colour exactly and metallic / roughness
//! within 1/255 (`b_*` tests).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    missing_docs,
    reason = "tests"
)]

use amg_materials::{
    Appearance, AppearanceId, Clearcoat, DEFAULT_IOR, Library, LibraryMeta, MaterialError, Srgba8,
    TRANSLUCENT_REFERENCE_MM, TextureSet, ThreeMfDisplay, ThreeMfTranslucent, builtin,
};
use proptest::prelude::*;

const MAT01_FILE: &str = include_str!("fixtures/mat01_appearances.toml");
const FULL_V1: &str = include_str!("fixtures/full.toml");

fn aid(local: &str) -> AppearanceId {
    AppearanceId::new("user.mat02", local).unwrap()
}

/// The MAT-01 content hash: blake3 over the JSON of exactly these four fields.
fn mat01_hash(a: &Appearance) -> [u8; 32] {
    #[derive(serde::Serialize)]
    struct View<'a> {
        name: &'a str,
        base_color: Srgba8,
        metallic: f32,
        roughness: f32,
    }
    let json = serde_json::to_vec(&View {
        name: &a.name,
        base_color: a.base_color,
        metallic: a.metallic,
        roughness: a.roughness,
    })
    .unwrap();
    *blake3::hash(&json).as_bytes()
}

/// An appearance using every MAT-02 extension, with awkward floats.
fn full() -> Appearance {
    let mut a = Appearance::new(aid("everything"), "Everything", Srgba8([12, 200, 99, 0xEE]));
    a.metallic = 0.25;
    a.roughness = 0.1 + 0.2;
    a.emissive = [0.5, 2.0, 1.0 / 3.0];
    a.transmission = 0.7;
    a.ior = 1.585;
    a.clearcoat = Some(Clearcoat {
        factor: 0.9,
        roughness: 0.03,
    });
    a.textures = Some(TextureSet {
        base_color: Some("textures/wood \"oak\".png".into()),
        normal: Some("textures/wood_n.png".into()),
        orm: None,
        scale_mm: 25.4,
        triplanar: true,
    });
    a
}

fn lib_with(apps: impl IntoIterator<Item = Appearance>) -> Library {
    let mut lib = Library::new(LibraryMeta {
        id: "user.mat02".into(),
        name: "MAT-02".into(),
        version: "1".into(),
        data_licence: None,
        description: None,
    });
    for a in apps {
        lib.upsert_appearance(a).unwrap();
    }
    lib
}

// ---- (a) MAT-01 files load unchanged --------------------------------------------------------

#[test]
fn a_mat01_appearance_file_loads_with_defaults_and_saves_byte_identical() {
    let lib = Library::from_toml_str(MAT01_FILE, "mat01").unwrap();
    assert_eq!(lib.appearances().count(), 3);
    for a in lib.appearances() {
        a.validate().unwrap();
        assert!(!a.has_extensions(), "{}", a.id);
        assert_eq!(a.emissive, [0.0; 3]);
        assert_eq!(a.transmission, 0.0);
        assert_eq!(a.ior, DEFAULT_IOR);
        assert_eq!(a.clearcoat, None);
        assert_eq!(a.textures, None);
    }
    let red = lib
        .appearance(&AppearanceId::parse("user.mat01/red").unwrap())
        .unwrap();
    assert_eq!(red.revision, 4);
    assert_eq!(red.base_color, Srgba8([0xCC, 0x22, 0x11, 0xFF]));
    assert_eq!((red.metallic, red.roughness), (0.0, 0.65));
    // The file was written by the MAT-01 writer: the MAT-02 writer reproduces it byte for byte.
    assert_eq!(lib.to_toml_string(), MAT01_FILE);
}

#[test]
fn a_mat01_fixture_library_still_loads() {
    // The MAT-01 "every property kind" fixture (appearances without MAT-02 keys).
    let lib = Library::from_toml_str(FULL_V1, "full").unwrap();
    assert_eq!(lib.appearances().count(), 2);
    assert!(lib.appearances().all(|a| !a.has_extensions()));
    let again = Library::from_toml_str(&lib.to_toml_string(), "again").unwrap();
    assert_eq!(again.to_toml_string(), lib.to_toml_string());
}

#[test]
fn a_mat01_hashes_and_json_are_unchanged() {
    // Content hashes of appearances without extensions are the MAT-01 hashes, so documents
    // holding MAT-05 appearance copies see no drift.
    let lib = Library::from_toml_str(MAT01_FILE, "mat01").unwrap();
    let builtin_core = builtin().appearances().filter(|a| !a.has_extensions());
    let mut n = 0;
    for a in lib.appearances().chain(builtin_core) {
        assert_eq!(a.content_hash(), mat01_hash(a), "{}", a.id);
        // `design.json` copies (MAT-06) keep exactly the MAT-01 keys.
        let v = serde_json::to_value(&**a).unwrap();
        let mut keys: Vec<&str> = v.as_object().unwrap().keys().map(String::as_str).collect();
        keys.sort_unstable();
        assert_eq!(
            keys,
            [
                "base_color",
                "id",
                "metallic",
                "name",
                "revision",
                "roughness"
            ],
            "{}",
            a.id
        );
        n += 1;
    }
    assert!(n >= 3 + 18, "{n} appearances checked");
}

#[test]
fn a_mat01_document_json_deserializes() {
    // An appearance copy as MAT-06 wrote it into design.json.
    let json = r##"{"id":"amg.builtin/resin.clear","revision":1,"name":"Resin - clear","base_color":"#E6EEF2B3","metallic":0.0,"roughness":0.1}"##;
    let a: Appearance = serde_json::from_str(json).unwrap();
    assert!(!a.has_extensions());
    assert_eq!(a.ior, DEFAULT_IOR);
    assert_eq!(serde_json::to_string(&a).unwrap(), json);
}

// ---- MAT-02 fields: TOML, JSON, validation ------------------------------------------------------

#[test]
fn extensions_round_trip_through_toml_and_json() {
    let lib = lib_with([
        full(),
        Appearance::new(aid("plain"), "Plain", Srgba8([1, 2, 3, 4])),
    ]);
    let text = lib.to_toml_string();
    assert!(text.contains("emissive = [0.5, 2.0, 0.33333334]"), "{text}");
    assert!(text.contains("transmission = 0.7"), "{text}");
    assert!(text.contains("ior = 1.585"), "{text}");
    assert!(
        text.contains("clearcoat = { factor = 0.9, roughness = 0.03 }"),
        "{text}"
    );
    assert!(
        text.contains("scale_mm = 25.4, triplanar = true }"),
        "{text}"
    );
    // The plain appearance has no MAT-02 key.
    let plain = text.split("id = \"plain\"").nth(1).unwrap();
    assert!(!plain.contains("ior"), "{plain}");

    let back = Library::from_toml_str(&text, "rt").unwrap();
    for a in lib.appearances() {
        assert_eq!(**back.appearance(&a.id).unwrap(), **a, "{}", a.id);
    }
    assert_eq!(back.to_toml_string(), text, "second save is byte-identical");

    let a = full();
    let json = serde_json::to_string(&a).unwrap();
    let b: Appearance = serde_json::from_str(&json).unwrap();
    assert_eq!(a, b);
    assert_ne!(a.content_hash(), mat01_hash(&a));
}

#[test]
fn every_extension_changes_the_content_hash() {
    let base = Appearance::new(aid("h"), "H", Srgba8([9, 9, 9, 255]));
    let mut seen = vec![base.content_hash()];
    let edits: [fn(&mut Appearance); 5] = [
        |a| a.emissive = [0.0, 0.0, 0.1],
        |a| a.transmission = 0.1,
        |a| a.ior = 1.49,
        |a| {
            a.clearcoat = Some(Clearcoat {
                factor: 1.0,
                roughness: 0.0,
            });
        },
        |a| {
            a.textures = Some(TextureSet {
                base_color: None,
                normal: None,
                orm: Some("orm.png".into()),
                scale_mm: 10.0,
                triplanar: false,
            });
        },
    ];
    for e in edits {
        let mut a = base.clone();
        e(&mut a);
        a.validate().unwrap();
        let h = a.content_hash();
        assert!(!seen.contains(&h));
        seen.push(h);
    }
}

fn load_err(app: &str) -> String {
    let src = format!(
        "format_version = 1\n[library]\nid = \"user.bad\"\nname = \"Bad\"\nversion = \"1\"\n\
         [[appearance]]\nid = \"a\"\nname = \"A\"\nbase_color = \"#FFFFFF\"\n{app}\n"
    );
    match Library::from_toml_str(&src, "bad.toml") {
        Err(MaterialError::Invalid { property, .. }) => property,
        other => panic!("{app}: expected Invalid, got {other:?}"),
    }
}

#[test]
fn invalid_extensions_name_their_key_path() {
    let cases = [
        ("transmission = 1.5", "appearance[0].transmission"),
        ("ior = 0.5", "appearance[0].ior"),
        ("ior = 7.0", "appearance[0].ior"),
        ("emissive = [0.0, -1.0, 0.0]", "appearance[0].emissive.1"),
        ("emissive = [1.0, 1.0]", "appearance[0].emissive"),
        (
            "clearcoat = { factor = 1.0 }",
            "appearance[0].clearcoat.roughness",
        ),
        (
            "clearcoat = { factor = 1.0, roughness = 2.0 }",
            "appearance[0].clearcoat.roughness",
        ),
        (
            "clearcoat = { factor = 1.0, roughness = 0.1, gloss = 1 }",
            "appearance[0].clearcoat.gloss",
        ),
        (
            "textures = { scale_mm = 0.0, triplanar = true }",
            "appearance[0].textures.scale_mm",
        ),
        (
            "textures = { normal = \"\", scale_mm = 5.0 }",
            "appearance[0].textures.normal",
        ),
        (
            "textures = { triplanar = true }",
            "appearance[0].textures.scale_mm",
        ),
        (
            "textures = { scale_mm = 5.0, triplanar = 1 }",
            "appearance[0].textures.triplanar",
        ),
        ("sheen = 1.0", "appearance[0].sheen"),
    ];
    for (app, path) in cases {
        assert_eq!(load_err(app), path, "{app}");
    }
}

// ---- built-in appearance entries --------------------------------------------------------------

#[test]
fn builtin_has_mat02_entries_that_validate() {
    let lib = builtin();
    let find = |local: &str| {
        lib.appearance(&AppearanceId::new("amg.builtin", local).unwrap())
            .unwrap_or_else(|| panic!("{local}"))
    };
    for a in lib.appearances() {
        a.validate().unwrap();
    }
    let glass = find("glass.clear");
    assert_eq!((glass.transmission, glass.ior), (1.0, 1.52));
    assert!(find("plastic.pc-clear").transmission > 0.9);
    assert_eq!(find("plastic.pc-clear").ior, 1.585);
    assert!(find("paint.gloss-red").clearcoat.is_some());
    assert_eq!(find("emissive.white").emissive, [1.0; 3]);
    assert_eq!(find("metal.gold").metallic, 1.0);
    let ext = lib.appearances().filter(|a| a.has_extensions()).count();
    assert!(ext >= 10, "{ext} appearances use MAT-02 extensions");
    // The MAT-05 entries are untouched (still 18 without extensions).
    assert!(lib.appearances().filter(|a| !a.has_extensions()).count() >= 18);
}

// ---- (b) 3MF display mapping ----------------------------------------------------------------

/// What S12 writes: numbers as decimal text with 6 significant digits, colour as hex.
fn through_text(d: &ThreeMfDisplay) -> ThreeMfDisplay {
    let t = |v: f32| format!("{v:.6}").parse::<f32>().unwrap();
    ThreeMfDisplay {
        displaycolor: d.displaycolor.clone(),
        pbmetallic: d.pbmetallic.map(|(m, r)| (t(m), t(r))),
        translucent: d.translucent.map(|x| ThreeMfTranslucent {
            attenuation: x.attenuation.map(t),
            refractive_index: x.refractive_index.map(t),
            roughness: t(x.roughness),
        }),
    }
}

fn check_round_trip(a: &Appearance) {
    for d in [a.to_3mf(), through_text(&a.to_3mf())] {
        let b = Appearance::from_3mf(a.id.clone(), &a.name, &d);
        b.validate().unwrap();
        assert_eq!(b.base_color, a.base_color, "{}: colour exact", a.id);
        assert!(
            (b.metallic - a.metallic).abs() <= 1.0 / 255.0,
            "{}: metallic {} vs {}",
            a.id,
            b.metallic,
            a.metallic
        );
        assert!(
            (b.roughness - a.roughness).abs() <= 1.0 / 255.0,
            "{}: roughness {} vs {}",
            a.id,
            b.roughness,
            a.roughness
        );
        if a.transmission > 0.0 {
            assert!(
                (b.transmission - a.transmission).abs() <= 1.0 / 255.0,
                "{}: transmission {} vs {}",
                a.id,
                b.transmission,
                a.transmission
            );
            if a.ior > 1.0 {
                assert!((b.ior - a.ior).abs() <= 1e-5, "{}: ior", a.id);
            }
        } else {
            assert_eq!(b.transmission, 0.0);
        }
    }
}

#[test]
fn b_builtin_appearances_round_trip_through_3mf() {
    for a in builtin().appearances() {
        check_round_trip(a);
    }
}

#[test]
fn b_mapping_values() {
    let mut a = Appearance::new(
        aid("g"),
        "Green glass",
        Srgba8::from_hex("#40C060").unwrap(),
    );
    a.metallic = 0.0;
    a.roughness = 0.05;
    a.transmission = 0.8;
    a.ior = 1.52;
    let d = a.to_3mf();
    assert_eq!(d.displaycolor, "#40C060FF");
    assert_eq!(d.pbmetallic, Some((0.0, 0.05)));
    let t = d.translucent.unwrap();
    assert_eq!(t.refractive_index, [1.52; 3]);
    assert_eq!(t.roughness, 0.05);
    // Green passes best: the smallest attenuation; T(10 mm) = transmission × linear green.
    let lin = a.base_color.to_linear_f32();
    let expect_g = -(0.8 * f64::from(lin[1])).ln() / f64::from(TRANSLUCENT_REFERENCE_MM);
    assert!((f64::from(t.attenuation[1]) - expect_g).abs() < 1e-6);
    assert!(t.attenuation[1] < t.attenuation[0] && t.attenuation[1] < t.attenuation[2]);

    // An opaque appearance has no translucent group; 3MF defaults come back as defaults.
    let opaque = Appearance::new(aid("o"), "O", Srgba8([1, 2, 3, 255]));
    let d = opaque.to_3mf();
    assert_eq!(d.translucent, None);
    assert_eq!(d.pbmetallic, Some((0.0, 1.0)));
    let plain = ThreeMfDisplay {
        displaycolor: "#102030".into(),
        pbmetallic: None,
        translucent: None,
    };
    let b = Appearance::from_3mf(aid("p"), "P", &plain);
    assert_eq!(b.base_color, Srgba8([0x10, 0x20, 0x30, 0xFF]));
    assert_eq!((b.metallic, b.roughness, b.transmission), (0.0, 1.0, 0.0));

    // Foreign files: out-of-range and non-finite values are clamped, the result validates.
    let wild = ThreeMfDisplay {
        displaycolor: "not a colour".into(),
        pbmetallic: Some((7.0, f32::NAN)),
        translucent: Some(ThreeMfTranslucent {
            attenuation: [f32::INFINITY, -1.0, 0.0],
            refractive_index: [1.0; 3],
            roughness: -3.0,
        }),
    };
    let w = Appearance::from_3mf(aid("w"), "W", &wild);
    w.validate().unwrap();
    assert_eq!(w.metallic, 1.0);
    assert_eq!(w.ior, DEFAULT_IOR);
}

fn arb_appearance() -> impl Strategy<Value = Appearance> {
    (
        any::<[u8; 4]>(),
        0.0f32..=1.0,
        0.0f32..=1.0,
        prop_oneof![Just(0.0f32), 0.0f32..=1.0],
        1.0f32..=3.0,
    )
        .prop_map(|(c, m, r, t, ior)| {
            let mut a = Appearance::new(aid("p"), "P", Srgba8(c));
            a.metallic = m;
            a.roughness = r;
            a.transmission = t;
            a.ior = ior;
            a
        })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2000))]

    #[test]
    fn b_random_appearances_round_trip_through_3mf(a in arb_appearance()) {
        // Transmission through a nearly black tint, below the writer's 1e-4 floor, cannot
        // come back; the colour and the PBR factors always do.
        let lin = a.base_color.to_linear_f32();
        let tint = lin[0].max(lin[1]).max(lin[2]);
        if a.transmission * tint >= 2e-4 || a.transmission == 0.0 {
            check_round_trip(&a);
        } else {
            let b = Appearance::from_3mf(a.id.clone(), &a.name, &a.to_3mf());
            prop_assert_eq!(b.base_color, a.base_color);
            prop_assert!((b.metallic - a.metallic).abs() <= 1.0 / 255.0);
            prop_assert!((b.roughness - a.roughness).abs() <= 1.0 / 255.0);
        }
    }
}
