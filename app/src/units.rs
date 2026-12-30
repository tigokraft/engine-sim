//! Showing a value in another unit without arithmetic: the decimal point is
//! moved in its text, so 0.03 mm is 0.00003 m and nothing else.

/// The plain decimal `text` with its point moved `places` to the right
/// (negative: to the left), in the shortest form: no leading or trailing
/// zeros beyond one before the point, no point where nothing follows it.
/// `None` where `text` is not a plain decimal with an optional sign; an
/// exponent is not one. `_` between digits is allowed and dropped.
pub fn shift(text: &str, places: i32) -> Option<String> {
    let (sign, number) = match text.strip_prefix('-') {
        Some(rest) => ("-", rest),
        None => ("", text.strip_prefix('+').unwrap_or(text)),
    };
    let (whole, fraction) = match number.split_once('.') {
        Some((whole, fraction)) => (whole, Some(fraction)),
        None => (number, None),
    };
    let mut digits = digits_of(whole)?;
    // Where the point sits, counted in digits from the left.
    let point = digits.len() as i64 + i64::from(places);
    if let Some(fraction) = fraction {
        digits.push_str(&digits_of(fraction)?);
    }

    // Zeros on whichever side the point has moved past the digits.
    let lead = usize::try_from(-point).unwrap_or(0);
    let point = usize::try_from(point).unwrap_or(0);
    let mut all = "0".repeat(lead);
    all.push_str(&digits);
    all.push_str(&"0".repeat(point.saturating_sub(all.len())));

    let (whole, fraction) = all.split_at(point);
    let whole = whole.trim_start_matches('0');
    let fraction = fraction.trim_end_matches('0');
    let sign = if whole.is_empty() && fraction.is_empty() {
        ""
    } else {
        sign
    };
    let whole = if whole.is_empty() { "0" } else { whole };
    let dot = if fraction.is_empty() { "" } else { "." };
    Some(format!("{sign}{whole}{dot}{fraction}"))
}

/// The digits of `run`, which is digits with single `_` between them.
fn digits_of(run: &str) -> Option<String> {
    run.split('_')
        .all(|group| !group.is_empty() && group.bytes().all(|b| b.is_ascii_digit()))
        .then(|| run.replace('_', ""))
}

#[cfg(test)]
mod tests;
