use std::sync::atomic::{AtomicU32, Ordering};

use super::*;

/// A folder of its own for one test, gone again with it.
pub(crate) struct Folder(pub PathBuf);

impl Folder {
    pub fn new() -> Self {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let number = COUNT.fetch_add(1, Ordering::Relaxed);
        let name = format!("engine-tab-{}-{number}", std::process::id());
        let path = std::env::temp_dir().join(name);
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(path.join("shipped")).expect("a folder");
        std::fs::create_dir_all(path.join("own")).expect("a folder");
        Self(path)
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Wrong version: the two folders are compared as written, so a link to the
/// program's files, or a folder under one, is taken for the user's own.
#[test]
fn an_own_folder_among_the_shipped_sources_is_no_own_folder() {
    let root = Folder::new();
    let source = root.0.join("shipped");
    let link = root.0.join("link");
    std::os::unix::fs::symlink(&source, &link).expect("a link");
    let roundabout = root.0.join("own/../shipped");
    for own in [
        source.clone(),
        link.clone(),
        link.join("not/made/yet"),
        roundabout,
    ] {
        let why = own_folder(Some(own.clone()), &source).expect_err("refused");
        assert!(why.contains("inside"), "{own:?}: {why}");
    }
    let own = root.0.join("own");
    assert_eq!(own_folder(Some(own.clone()), &source), Ok(own));
    // With no sources to protect, nothing is refused.
    let missing = root.0.join("no such folder");
    let own = missing.join("engines");
    assert_eq!(own_folder(Some(own.clone()), &missing), Ok(own));
    assert!(own_folder(None, &source).is_err());
}
