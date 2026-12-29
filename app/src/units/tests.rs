use super::*;

#[test]
#[ignore = "piece: document"]
fn moving_the_point_is_exact() {
    for (text, places, moved) in [
        ("0.03", -3, "0.00003"),
        ("92", -3, "0.092"),
        ("1", -6, "0.000001"),
        ("0.092", 3, "92"),
        ("0.0920", 3, "92"),
        ("0.000001", 6, "1"),
        ("-2.3", 3, "-2300"),
        ("12.5", 0, "12.5"),
        ("44_000_000.0", 0, "44000000"),
        ("0", -3, "0"),
    ] {
        assert_eq!(
            shift(text, places).as_deref(),
            Some(moved),
            "{text} {places}"
        );
    }
    for bad in ["", "abc", "1e-3", "1.2.3", "-", "nan", "inf"] {
        assert_eq!(shift(bad, 3), None, "{bad}");
    }
}

#[test]
#[ignore = "piece: document"]
fn there_and_back_adds_no_noise_to_any_two_decimals() {
    for hundredths in 1..20_000 {
        let typed = format!("{}.{:02}", hundredths / 100, hundredths % 100);
        let trimmed = typed.trim_end_matches('0').trim_end_matches('.');
        let metres = shift(&typed, -3).expect("a decimal");
        assert_eq!(shift(&metres, 3).as_deref(), Some(trimmed), "{typed}");
    }
}
