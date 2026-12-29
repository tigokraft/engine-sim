//! Showing a value in another unit without arithmetic: the decimal point is
//! moved in its text, so 0.03 mm is 0.00003 m and nothing else.

/// The plain decimal `text` with its point moved `places` to the right
/// (negative: to the left), in the shortest form: no leading or trailing
/// zeros beyond one before the point, no point where nothing follows it.
/// `None` where `text` is not a plain decimal with an optional sign; an
/// exponent is not one. `_` between digits is allowed and dropped.
pub fn shift(text: &str, places: i32) -> Option<String> {
    let _ = (text, places);
    todo!("piece: document")
}

#[cfg(test)]
mod tests;
