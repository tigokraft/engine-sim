//! Where a value sits in an engine file.
//!
//! One form, 0-based, for edits, for errors and for whatever picks a part on
//! screen: `exhaust.primaries[0].sections[1].length`.

use std::fmt;

/// One step into a file: a key of a table, or a place in a list.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum Seg {
    Key(String),
    Index(usize),
}

/// The steps from the top of a file to a table or a value.
#[derive(Debug, Clone, Default, PartialEq, Eq, Hash)]
pub struct Path(Vec<Seg>);

impl Path {
    /// The file itself.
    pub fn root() -> Self {
        Self::default()
    }

    /// This path, then the key `name`.
    pub fn key(&self, name: &str) -> Self {
        let mut next = self.clone();
        next.0.push(Seg::Key(name.to_string()));
        next
    }

    /// This path, then place `i` of a list, counted from 0.
    pub fn index(&self, i: usize) -> Self {
        let mut next = self.clone();
        next.0.push(Seg::Index(i));
        next
    }

    pub fn segments(&self) -> &[Seg] {
        &self.0
    }

    /// The path without its last step; the root has none.
    pub fn parent(&self) -> Option<Self> {
        let (_, rest) = self.0.split_last()?;
        Some(Self(rest.to_vec()))
    }

    /// The path with every place in a list left blank: `a.b[].c`.
    pub fn pattern(&self) -> String {
        self.written(false)
    }

    /// Reads what [`Path`] displays. `None` for anything else.
    pub fn parse(text: &str) -> Option<Self> {
        let mut path = Self::root();
        for part in text.split('.') {
            let (name, mut places) = part.split_at(part.find('[').unwrap_or(part.len()));
            if name.is_empty() {
                return None;
            }
            path = path.key(name);
            while !places.is_empty() {
                let (place, rest) = places.strip_prefix('[')?.split_once(']')?;
                path = path.index(place.parse().ok()?);
                places = rest;
            }
        }
        Some(path)
    }

    fn written(&self, places: bool) -> String {
        let mut text = String::new();
        for seg in &self.0 {
            match seg {
                Seg::Key(name) => {
                    if !text.is_empty() {
                        text.push('.');
                    }
                    text.push_str(name);
                }
                Seg::Index(i) if places => text.push_str(&format!("[{i}]")),
                Seg::Index(_) => text.push_str("[]"),
            }
        }
        text
    }
}

impl fmt::Display for Path {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.written(true))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_path_is_written_from_zero_and_read_back() {
        let path = Path::root()
            .key("exhaust")
            .key("primaries")
            .index(0)
            .key("sections")
            .index(1);
        assert_eq!(path.to_string(), "exhaust.primaries[0].sections[1]");
        assert_eq!(path.pattern(), "exhaust.primaries[].sections[]");
        assert_eq!(Path::parse(&path.to_string()), Some(path));
        assert_eq!(Path::parse("a..b"), None);
        assert_eq!(Path::parse("a[x]"), None);
    }
}
