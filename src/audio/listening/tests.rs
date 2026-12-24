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
    use AcousticEnvironment as Env;
    use ListeningPosition as At;
    for apertures in layouts() {
        for environment in Env::ALL {
            for position in At::NAMED {
                let listening = Listening {
                    position,
                    environment,
                };
                let allowed = match environment {
                    Env::Asphalt | Env::Grass | Env::Garage | Env::Street => true,
                    // The cell is 7 m wide.
                    Env::Dyno => position != At::Trackside,
                    Env::Cabin => position == At::Driver,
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
    for (position, environment) in [
        ([0.0, 0.0, -1.0], AcousticEnvironment::Asphalt),
        ([100.0, 0.0, 1.0], AcousticEnvironment::Asphalt),
        ([f32::NAN, 0.0, 1.0], AcousticEnvironment::Asphalt),
        ([0.0, 20.0, 1.0], AcousticEnvironment::Dyno),
        ([0.0, 5.0, 1.0], AcousticEnvironment::Cabin),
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
    for environment in AcousticEnvironment::ALL {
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

    for position in ["\"chase\"", "[0.0, -4.0, 1.5]"] {
        let file =
            format!("{plain}\n[listening]\nposition = {position}\nenvironment = \"garage\"\n");
        let read = EnginePreset::from_toml(&file).expect("parses");
        assert_eq!(read.listening.environment, AcousticEnvironment::Garage);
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
    let open = AcousticEnvironment::Asphalt;
    assert!(!heard(ListeningPosition::EngineBay, open));
    assert!(!heard(ListeningPosition::Driver, open));
    assert!(!heard(
        ListeningPosition::Driver,
        AcousticEnvironment::Cabin
    ));
    assert!(heard(ListeningPosition::Tailpipe, open));
    assert!(heard(ListeningPosition::Beside, AcousticEnvironment::Garage));
}

#[test]
fn open_headers_on_a_bench_have_no_body() {
    assert!(AperturePositions::dyno_headers().car_body().is_none());
    assert!(AperturePositions::front_engine_dual().car_body().is_some());
}
