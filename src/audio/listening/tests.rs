use super::*;

fn layouts() -> [AperturePositions; 6] {
    [
        AperturePositions::front_engine_single(),
        AperturePositions::front_engine_dual(),
        AperturePositions::mid_engine_dual(),
        AperturePositions::rear_engine_dual(),
        AperturePositions::rotary(),
        AperturePositions::dyno_headers(),
    ]
}

#[test]
fn every_named_position_is_valid_in_every_environment_or_says_why_not() {
    use ListeningPosition as At;
    for apertures in layouts() {
        for env_name in AcousticEnvironment::available() {
            let environment = AcousticEnvironment::load(&env_name).expect("env loads");
            for position in At::NAMED {
                let listening = Listening {
                    position,
                    environment: environment.clone(),
                };
                let allowed = match env_name.as_str() {
                    "asphalt" | "grass" | "garage" | "street" => true,
                    // The cell is 7 m wide.
                    "dyno" => position != At::Trackside,
                    "cabin" => position == At::Driver,
                    _ => true,
                };
                match listening.listener(&apertures) {
                    Ok(listener) => {
                        assert!(allowed, "{position} in {environment} was accepted");
                        assert_eq!(listener.position, position.point(&apertures));
                    }
                    Err(error) => {
                        assert!(!allowed, "{error}");
                        let text = error.to_string();
                        assert!(text.contains(&environment.to_string()), "{text}");
                        assert!(text.contains(&position.to_string()), "{text}");
                    }
                }
            }
        }
    }
}

#[test]
fn positions_follow_the_cars_own_apertures() {
    let apertures = AperturePositions::front_engine_dual();
    let at = |p: ListeningPosition| p.point(&apertures);
    let pipe = [0.0, -2.4, 0.35];
    assert_eq!(
        at(ListeningPosition::Tailpipe),
        [pipe[0], pipe[1] - 1.0, pipe[2]]
    );
    assert_eq!(at(ListeningPosition::Chase), [0.0, pipe[1] - 5.0, 1.2]);
    assert_eq!(at(ListeningPosition::Trackside), [7.5, 0.0, 1.2]);
    assert_eq!(at(ListeningPosition::EngineBay), [0.0, 0.8, 1.0]);
}

#[test]
fn the_default_is_the_listener_the_synth_always_had() {
    let listener = Listening::default()
        .listener(&AperturePositions::default())
        .expect("the default must exist");
    assert_eq!(listener, Listener::default());
}

#[test]
fn impossible_points_are_refused() {
    let apertures = AperturePositions::default();
    let asphalt = AcousticEnvironment::load("asphalt").unwrap();
    let dyno = AcousticEnvironment::load("dyno").unwrap();
    let cabin = AcousticEnvironment::load("cabin").unwrap();
    for (position, environment) in [
        ([0.0, 0.0, -1.0], asphalt.clone()),
        ([100.0, 0.0, 1.0], asphalt.clone()),
        ([f32::NAN, 0.0, 1.0], asphalt),
        ([0.0, 20.0, 1.0], dyno),
        ([0.0, 5.0, 1.0], cabin),
    ] {
        let listening = Listening {
            position: ListeningPosition::Custom(position),
            environment,
        };
        assert!(listening.listener(&apertures).is_err(), "{listening:?}");
    }
}

#[test]
fn names_and_coordinates_parse_back_to_what_they_print() {
    for position in ListeningPosition::NAMED
        .into_iter()
        .chain([ListeningPosition::Custom([1.5, -2.0, 1.0])])
    {
        assert_eq!(position.to_string().parse(), Ok(position));
    }
    for name in AcousticEnvironment::available() {
        let environment = AcousticEnvironment::load(&name).unwrap();
        assert_eq!(environment.to_string().parse(), Ok(environment));
    }
    assert!("1,2".parse::<ListeningPosition>().is_err());
    assert!("nowhere".parse::<ListeningPosition>().is_err());
    assert!("moon".parse::<AcousticEnvironment>().is_err());
}

#[test]
fn an_engine_file_can_say_where_it_is_heard_from() {
    use crate::bench::EnginePreset;
    let preset = EnginePreset::cross_plane_v8();
    let plain = preset.to_toml().expect("serialises");
    assert!(!plain.contains("[listening]"), "the default is not written");

    let garage = AcousticEnvironment::load("garage").unwrap();
    for position in ["\"chase\"", "[0.0, -4.0, 1.5]"] {
        let file =
            format!("{plain}\n[listening]\nposition = {position}\nenvironment = \"garage\"\n");
        let read = EnginePreset::from_toml(&file).expect("parses");
        assert_eq!(read.listening.environment, garage);
        assert_ne!(read.listening.position, ListeningPosition::Beside);
        let written = read.to_toml().expect("serialises");
        let again = EnginePreset::from_toml(&written).expect("parses again");
        assert_eq!(again.listening, read.listening);
    }
    let bad = format!("{plain}\n[listening]\nposition = \"moon\"\n");
    assert!(EnginePreset::from_toml(&bad).is_err());
}

#[test]
fn an_open_bonnet_and_the_cabin_are_not_behind_the_body() {
    let heard = |position, environment| {
        Listening {
            position,
            environment,
        }
        .behind_body()
    };
    let open = AcousticEnvironment::load("asphalt").unwrap();
    let cabin = AcousticEnvironment::load("cabin").unwrap();
    let garage = AcousticEnvironment::load("garage").unwrap();
    assert!(!heard(ListeningPosition::EngineBay, open.clone()));
    assert!(!heard(ListeningPosition::Driver, open.clone()));
    assert!(!heard(ListeningPosition::Driver, cabin));
    assert!(heard(ListeningPosition::Tailpipe, open));
    assert!(heard(ListeningPosition::Beside, garage));
}

#[test]
fn open_headers_on_a_bench_have_no_body() {
    assert!(AperturePositions::dyno_headers().car_body().is_none());
    assert!(AperturePositions::front_engine_dual().car_body().is_some());
}

#[test]
fn invalid_environment_files_name_file_field_and_reason() {
    let dir = std::env::temp_dir().join(format!("engine_sim_env_{}", std::process::id()));
    let _ = fs::create_dir_all(&dir);

    let write_and_err = |file: &str, body: &str| {
        let path = dir.join(file);
        fs::write(&path, body).unwrap();
        AcousticEnvironment::load(path.to_str().unwrap())
            .unwrap_err()
            .to_string()
    };

    let err = write_and_err(
        "unknown_field.toml",
        "kind = \"open\"\n[ground]\ntype = \"rigid\"\nextra = 1\n",
    );
    assert!(
        err.contains("unknown_field.toml") && err.contains("extra"),
        "{err}"
    );

    let err = write_and_err(
        "unknown_surface.toml",
        "kind = \"box\"\nlo = [-5.0, -5.0, 0.0]\nhi = [5.0, 5.0, 3.0]\n\
         [faces]\nneg_x = \"unobtainium\"\npos_x = \"concrete\"\nneg_y = \"concrete\"\n\
         pos_y = \"concrete\"\nfloor = \"concrete\"\nceiling = \"concrete\"\n",
    );
    assert!(
        err.contains("unknown_surface.toml")
            && err.contains("faces.neg_x")
            && err.contains("unobtainium"),
        "{err}"
    );

    let err = write_and_err(
        "bad_shares.toml",
        "kind = \"box\"\nlo = [-5.0, -5.0, 0.0]\nhi = [5.0, 5.0, 3.0]\n\
         [faces]\nneg_x = [{ surface = \"brick\", share = 0.6 }, { surface = \"concrete\", share = 0.6 }]\n\
         pos_x = \"concrete\"\nneg_y = \"concrete\"\npos_y = \"concrete\"\n\
         floor = \"concrete\"\nceiling = \"concrete\"\n",
    );
    assert!(
        err.contains("bad_shares.toml") && err.contains("faces.neg_x") && err.contains("1.2"),
        "{err}"
    );

    let err = write_and_err(
        "inf_solid.toml",
        "kind = \"box\"\nlo = [-5.0, -inf, 0.0]\nhi = [5.0, inf, 3.0]\n\
         [faces]\nneg_x = \"concrete\"\npos_x = \"concrete\"\nneg_y = \"concrete\"\n\
         pos_y = \"open\"\nfloor = \"concrete\"\nceiling = \"concrete\"\n",
    );
    assert!(
        err.contains("inf_solid.toml") && err.contains("faces.neg_y"),
        "{err}"
    );

    let tiny_path = dir.join("tiny_room.toml");
    fs::write(
        &tiny_path,
        "kind = \"box\"\nlo = [-0.5, -0.5, 0.0]\nhi = [0.5, 0.5, 2.0]\n\
         [faces]\nneg_x = \"concrete\"\npos_x = \"concrete\"\nneg_y = \"concrete\"\n\
         pos_y = \"concrete\"\nfloor = \"concrete\"\nceiling = \"concrete\"\n",
    )
    .unwrap();
    let tiny = AcousticEnvironment::load(tiny_path.to_str().unwrap()).unwrap();
    let listening = Listening {
        position: ListeningPosition::Custom([0.0, 0.0, 1.0]),
        environment: tiny,
    };
    let err = listening
        .listener(&AperturePositions::front_engine_dual())
        .unwrap_err()
        .to_string();
    assert!(err.contains("car does not fit"), "{err}");

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn one_surface_room_file_matches_surface_absorption_exactly() {
    let dir = std::env::temp_dir().join(format!("engine_sim_one_surf_{}", std::process::id()));
    let _ = fs::create_dir_all(&dir);
    let room_path = dir.join("all_brick.toml");
    fs::write(
        &room_path,
        "kind = \"box\"\nlo = [-5.0, -5.0, 0.0]\nhi = [5.0, 5.0, 3.0]\n\
         [faces]\nneg_x = \"brick\"\npos_x = \"brick\"\nneg_y = \"brick\"\n\
         pos_y = \"brick\"\nfloor = \"brick\"\nceiling = \"brick\"\n",
    )
    .unwrap();
    let expected = crate::audio::room::load_surface("brick").unwrap();
    let env = AcousticEnvironment::load(room_path.to_str().unwrap()).unwrap();
    let room = env.room().expect("box room");
    for (i, face) in room.faces.iter().enumerate() {
        let actual = face.expect("non-open face");
        for band in 0..expected.len() {
            assert_eq!(
                actual[band].to_bits(),
                expected[band].to_bits(),
                "face {i} band {band} differed"
            );
        }
    }
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cabin_rejects_open_faces_and_infinite_bounds() {
    let dir = std::env::temp_dir().join(format!("engine_sim_cabin_bad_{}", std::process::id()));
    let _ = fs::create_dir_all(&dir);

    let cabin_tail = "\n[cabin]\nleak = 1.0e-4\n[cabin.faces]\n\
        neg_x = [[0.6, 11.0], [0.4, 10.0]]\n\
        pos_x = [[0.6, 11.0], [0.4, 10.0]]\n\
        neg_y = [[0.5, 9.0], [0.5, 8.75]]\n\
        pos_y = [[0.5, 12.0], [0.5, 12.5]]\n\
        floor = [[0.5, 10.0], [0.5, 10.0]]\n\
        ceiling = [[0.5, 9.0], [0.5, 9.0]]\n";

    let open_face = dir.join("open_face.toml");
    fs::write(
        &open_face,
        format!(
            "kind = \"box\"\nlo = [-0.725, -1.4, 0.25]\nhi = [0.725, 0.6, 1.45]\n\
             [faces]\nneg_x = \"window_glass\"\npos_x = \"window_glass\"\n\
             neg_y = \"open\"\npos_y = \"window_glass\"\n\
             floor = \"carpet_on_concrete\"\nceiling = \"carpet_on_foam\"{cabin_tail}"
        ),
    )
    .unwrap();
    let err = AcousticEnvironment::load(open_face.to_str().unwrap())
        .unwrap_err()
        .to_string();
    assert!(err.contains("cabin box cannot have an open face"), "{err}");

    let inf_bound = dir.join("inf_bound.toml");
    fs::write(
        &inf_bound,
        format!(
            "kind = \"box\"\nlo = [-0.725, -inf, 0.25]\nhi = [0.725, 0.6, 1.45]\n\
             [faces]\nneg_x = \"window_glass\"\npos_x = \"window_glass\"\n\
             neg_y = \"open\"\npos_y = \"window_glass\"\n\
             floor = \"carpet_on_concrete\"\nceiling = \"carpet_on_foam\"{cabin_tail}"
        ),
    )
    .unwrap();
    let err = AcousticEnvironment::load(inf_bound.to_str().unwrap())
        .unwrap_err()
        .to_string();
    assert!(
        err.contains("cabin box requires finite lo/hi on axis 1"),
        "{err}"
    );

    let _ = fs::remove_dir_all(&dir);
}

/// Every number the shipped surface and environment files hold, against the
/// constants the code had at 4aa8fc6, before they became files.
#[test]
fn shipped_surfaces_and_environments_keep_their_values() {
    use crate::audio::listening::{AcousticEnvironment, GroundSpec};
    use crate::audio::room::{load_surface, Body, Room, Spectrum};

    const CONCRETE: Spectrum = [0.01, 0.01, 0.015, 0.02, 0.02, 0.02];
    const COARSE_BLOCK: Spectrum = [0.36, 0.44, 0.31, 0.29, 0.39, 0.25];
    const PAINTED_BLOCK: Spectrum = [0.10, 0.05, 0.06, 0.07, 0.09, 0.08];
    const BRICK: Spectrum = [0.03, 0.03, 0.03, 0.04, 0.05, 0.07];
    const WINDOW_GLASS: Spectrum = [0.35, 0.25, 0.18, 0.12, 0.07, 0.04];
    const GLASS_FIBRE_50MM: Spectrum = [0.22, 0.82, 0.99, 0.99, 0.99, 0.99];
    const CARPET_ON_CONCRETE: Spectrum = [0.02, 0.06, 0.14, 0.37, 0.60, 0.65];
    const CARPET_ON_FOAM: Spectrum = [0.08, 0.24, 0.57, 0.69, 0.71, 0.73];
    const FABRIC_SEATS: Spectrum = [0.49, 0.66, 0.80, 0.88, 0.82, 0.70];
    const PLYWOOD_PANEL: Spectrum = [0.28, 0.22, 0.17, 0.09, 0.10, 0.11];

    // By path, so that no local file can stand in.
    let shipped =
        |dir: &str, name: &str| format!("{}/{dir}/{name}.toml", env!("CARGO_MANIFEST_DIR"));
    for (name, expected) in [
        ("concrete", CONCRETE),
        ("coarse_block", COARSE_BLOCK),
        ("painted_block", PAINTED_BLOCK),
        ("brick", BRICK),
        ("window_glass", WINDOW_GLASS),
        ("glass_fibre_50mm", GLASS_FIBRE_50MM),
        ("carpet_on_concrete", CARPET_ON_CONCRETE),
        ("carpet_on_foam", CARPET_ON_FOAM),
        ("fabric_seats", FABRIC_SEATS),
        ("plywood_panel", PLYWOOD_PANEL),
    ] {
        let loaded = load_surface(&shipped("surfaces", name)).unwrap();
        assert_eq!(loaded, expected, "{name}");
    }

    let load = |name: &str| AcousticEnvironment::load(&shipped("environments", name)).unwrap();
    let mix = |parts: &[(f32, Spectrum)]| -> Spectrum {
        std::array::from_fn(|band| parts.iter().map(|(share, a)| share * a[band]).sum())
    };

    assert_eq!(load("asphalt").ground(), Some(&GroundSpec::Rigid));
    assert_eq!(
        load("grass").ground(),
        Some(&GroundSpec::Porous {
            flow_resistivity: 200_000.0
        })
    );

    let [coarse, concrete] = [Some(COARSE_BLOCK), Some(CONCRETE)];
    assert_eq!(
        load("garage").room(),
        Some(&Room {
            lo: [-10.0, -15.0, 0.0],
            hi: [10.0, 15.0, 2.5],
            faces: [coarse, coarse, coarse, coarse, concrete, concrete],
        })
    );

    let wall = Some(mix(&[(0.6, GLASS_FIBRE_50MM), (0.4, PAINTED_BLOCK)]));
    assert_eq!(
        load("dyno").room(),
        Some(&Room {
            lo: [-3.5, -8.0, 0.0],
            hi: [3.5, 6.0, 4.5],
            faces: [wall, wall, wall, wall, concrete, Some(GLASS_FIBRE_50MM)],
        })
    );

    let facade = Some(mix(&[(0.7, BRICK), (0.3, WINDOW_GLASS)]));
    assert_eq!(
        load("street").room(),
        Some(&Room {
            lo: [-10.0, f32::NEG_INFINITY, 0.0],
            hi: [10.0, f32::INFINITY, f32::INFINITY],
            faces: [facade, facade, None, None, concrete, None],
        })
    );

    let side = Some(mix(&[(0.5, WINDOW_GLASS), (0.5, PLYWOOD_PANEL)]));
    let back = Some(mix(&[(0.7, FABRIC_SEATS), (0.3, WINDOW_GLASS)]));
    let floor = Some(mix(&[(0.5, CARPET_ON_CONCRETE), (0.5, FABRIC_SEATS)]));
    let cabin = load("cabin");
    assert_eq!(
        cabin.room(),
        Some(&Room {
            lo: [-0.725, -1.4, 0.25],
            hi: [0.725, 0.6, 1.45],
            faces: [side, side, back, side, floor, Some(CARPET_ON_FOAM)],
        })
    );
    let door = [(0.6, 11.0), (0.4, 10.0)];
    assert_eq!(
        cabin.cabin_body(),
        Some(&Body {
            faces: [
                door,
                door,
                [(0.5, 9.0), (0.5, 8.75)],
                [(0.5, 12.0), (0.5, 12.5)],
                [(0.5, 10.0), (0.5, 10.0)],
                [(0.5, 9.0), (0.5, 9.0)],
            ],
            leak: 1.0e-4,
        })
    );
    for open in ["garage", "dyno", "street"] {
        assert_eq!(load(open).cabin_body(), None, "{open}");
    }
}
