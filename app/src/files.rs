//! Where engine files are, and writing the user's own without losing one.

use std::io::Write;
use std::path::{Path, PathBuf};

/// The system the user's folder is chosen for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Os {
    Linux,
    Mac,
}

/// One engine file as the picker lists it.
#[derive(Debug, Clone, PartialEq)]
pub struct Listed {
    pub path: PathBuf,
    /// `identity.name`, or the file's stem where it cannot be read.
    pub name: String,
    /// Why the file cannot be read.
    pub error: Option<String>,
    /// Shipped with the program: never written.
    pub shipped: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SaveError {
    /// The path is in the shipped folder.
    Shipped,
    /// The file is no longer what was read.
    ChangedOutside,
    /// A new file was asked for and there is one.
    Exists,
    Io(String),
}

/// The folder for the user's own engines: `engines` in the user data root.
/// `env` reads an environment variable. The root is `ENGINE_SIM_USER_DIR`
/// where set, else on Linux `$XDG_DATA_HOME/engine-sim` or
/// `$HOME/.local/share/engine-sim`, on a Mac
/// `$HOME/Library/Application Support/engine-sim`. An empty variable is an
/// unset one.
pub fn own_dir(os: Os, env: impl Fn(&str) -> Option<String>) -> Option<PathBuf> {
    let set = |name| {
        env(name)
            .filter(|value| !value.is_empty())
            .map(PathBuf::from)
    };
    let root = match set("ENGINE_SIM_USER_DIR") {
        Some(root) => root,
        None => match os {
            Os::Linux => set("XDG_DATA_HOME")
                .or_else(|| Some(set("HOME")?.join(".local/share")))?
                .join("engine-sim"),
            Os::Mac => set("HOME")?.join("Library/Application Support/engine-sim"),
        },
    };
    Some(root.join("engines"))
}

/// `local` if it is a folder, else `source`; neither gives both, searched.
pub fn shipped_dir(local: &Path, source: &Path) -> Result<PathBuf, Vec<PathBuf>> {
    [local, source]
        .into_iter()
        .find(|dir| dir.is_dir())
        .map(Path::to_path_buf)
        .ok_or_else(|| vec![local.to_path_buf(), source.to_path_buf()])
}

/// Every `.toml` of the two folders, shipped first, each by file name. A
/// folder that is not there holds nothing.
pub fn list(shipped: &Path, own: &Path) -> Vec<Listed> {
    let mut listed = list_folder(shipped, true);
    listed.extend(list_folder(own, false));
    listed
}

fn list_folder(dir: &Path, shipped: bool) -> Vec<Listed> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.path())
        .filter(|path| path.extension().is_some_and(|end| end == "toml"))
        .collect();
    paths.sort();
    paths
        .into_iter()
        .map(|path| {
            let read = std::fs::read_to_string(&path)
                .map_err(|why| why.to_string())
                .and_then(|text| {
                    text.parse::<toml_edit::DocumentMut>()
                        .map_err(|why| why.to_string())
                });
            let (name, error) = match read {
                Ok(file) => (
                    file.get("identity")
                        .and_then(|identity| identity.get("name"))
                        .and_then(|name| name.as_str())
                        .map(str::to_string),
                    None,
                ),
                Err(why) => (None, Some(why)),
            };
            let name = name.unwrap_or_else(|| {
                let stem = path.file_stem().unwrap_or_default();
                stem.to_string_lossy().into_owned()
            });
            Listed {
                path,
                name,
                error,
                shipped,
            }
        })
        .collect()
}

/// A file name, without `.toml`, for an engine called `name`: letters and
/// digits of any alphabet in lower case, every run of anything else one `_`,
/// none at either end; `engine` if nothing is left.
pub fn slug(name: &str) -> String {
    let words: Vec<String> = name
        .split(|c: char| !c.is_alphanumeric())
        .filter(|word| !word.is_empty())
        .map(str::to_lowercase)
        .collect();
    if words.is_empty() {
        "engine".to_string()
    } else {
        words.join("_")
    }
}

/// `<slug>.toml` in `dir`, or `<slug>-2.toml` and so on: the first name no
/// file there has in any case of letters.
pub fn free_path(dir: &Path, name: &str) -> PathBuf {
    let taken: Vec<String> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.file_name().to_string_lossy().to_lowercase())
        .collect();
    let stem = slug(name);
    let mut file = format!("{stem}.toml");
    let mut number = 1;
    while taken.contains(&file) {
        number += 1;
        file = format!("{stem}-{number}.toml");
    }
    dir.join(file)
}

/// `text` as the user's own copy of the file named `source`: its first line
/// becomes `# Own engine saved from <source>. [user] marks a changed value;
/// older comments may describe the old one.`, unless the file already starts
/// `# Own engine saved from`.
pub fn own_copy_text(text: &str, source: &str) -> String {
    const HEADER: &str = "# Own engine saved from";
    if text.starts_with(HEADER) {
        return text.to_string();
    }
    format!(
        "{HEADER} {source}. [user] marks a changed value; \
         older comments may describe the old one.\n{text}"
    )
}

/// Writes `text` to `path` whole or not at all: a temporary file beside it,
/// synced, then renamed. `expected` is what was read from `path`, or `None`
/// for a file that must not exist yet. Makes the folder. Nothing under
/// `shipped` is written.
pub fn save(
    path: &Path,
    text: &str,
    expected: Option<&str>,
    shipped: &Path,
) -> Result<(), SaveError> {
    save_with(path, text, expected, shipped, |file, text| {
        file.write_all(text.as_bytes())
    })
}

/// [`save`] with the writing of the temporary file handed in, so that a
/// failure part way can be made.
fn save_with(
    path: &Path,
    text: &str,
    expected: Option<&str>,
    shipped: &Path,
    write: impl FnOnce(&mut std::fs::File, &str) -> std::io::Result<()>,
) -> Result<(), SaveError> {
    let _ = (path, text, expected, shipped, write);
    todo!("piece: files")
}

#[cfg(test)]
mod tests;
