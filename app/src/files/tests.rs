use std::fs;

use super::*;

/// A folder of this test's own, empty.
fn scratch(test: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("engine-bench-{}-{test}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a folder");
    dir
}

/// An environment holding just these.
fn env<'a>(set: &'a [(&'a str, &'a str)]) -> impl Fn(&str) -> Option<String> + 'a {
    move |name| {
        set.iter()
            .find(|(key, _)| *key == name)
            .map(|(_, value)| value.to_string())
    }
}

fn shipped_engines() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../engines")
}

#[test]
fn linux_keeps_own_engines_in_the_data_folder() {
    let at = |set| own_dir(Os::Linux, env(set));
    assert_eq!(
        at(&[("HOME", "/h"), ("XDG_DATA_HOME", "/d")]),
        Some("/d/engine-sim/engines".into())
    );
    let home = Some("/h/.local/share/engine-sim/engines".into());
    assert_eq!(at(&[("HOME", "/h")]), home);
    assert_eq!(at(&[("HOME", "/h"), ("XDG_DATA_HOME", "")]), home);
    assert_eq!(
        at(&[("HOME", "/h"), ("ENGINE_SIM_USER_DIR", "/o")]),
        Some("/o/engines".into()),
        "it names the data root, not the engines' folder"
    );
    assert_eq!(at(&[("HOME", "/h"), ("ENGINE_SIM_USER_DIR", "")]), home);
    assert_eq!(at(&[]), None);
}

#[test]
fn a_mac_keeps_them_in_application_support() {
    assert_eq!(
        own_dir(Os::Mac, env(&[("HOME", "/h"), ("XDG_DATA_HOME", "/d")])),
        Some("/h/Library/Application Support/engine-sim/engines".into())
    );
}

#[test]
fn a_name_cannot_leave_the_folder() {
    for (name, file) in [
        ("BMW S65", "bmw_s65"),
        ("a/../b", "a_b"),
        ("..", "engine"),
        ("", "engine"),
        ("  -  ", "engine"),
        ("Мотор V8", "мотор_v8"),
    ] {
        assert_eq!(slug(name), file, "{name:?}");
    }
}

#[test]
fn a_name_taken_in_another_case_is_not_reused() {
    let dir = scratch("clash");
    assert_eq!(free_path(&dir, "My V8"), dir.join("my_v8.toml"));
    fs::write(dir.join("My_V8.toml"), "x").expect("a file");
    assert_eq!(free_path(&dir, "My V8"), dir.join("my_v8-2.toml"));
    fs::write(dir.join("my_v8-2.toml"), "x").expect("a file");
    assert_eq!(free_path(&dir, "My V8"), dir.join("my_v8-3.toml"));
}

#[test]
fn a_shipped_file_is_never_written() {
    let shipped = scratch("shipped");
    let path = shipped.join("a.toml");
    fs::write(&path, "old").expect("a file");
    fs::create_dir(shipped.join("sub")).expect("a folder");
    let link = scratch("shipped-link").join("engines");
    std::os::unix::fs::symlink(&shipped, &link).expect("a link");
    for target in [
        path.clone(),
        shipped.join("sub/../a.toml"),
        link.join("a.toml"),
    ] {
        assert_eq!(
            save(&target, "new", Some("old"), &shipped),
            Err(SaveError::Shipped),
            "{}",
            target.display()
        );
    }
    // A new file in a folder that is not there yet, by either way in.
    for target in [shipped.join("new/b.toml"), link.join("new/b.toml")] {
        assert_eq!(
            save(&target, "new", None, &shipped),
            Err(SaveError::Shipped),
            "{}",
            target.display()
        );
    }
    assert!(!shipped.join("new").exists(), "no folder was made");
    assert_eq!(fs::read_to_string(path).expect("a file"), "old");
}

#[test]
fn a_write_that_fails_part_way_leaves_the_old_file_and_nothing_else() {
    let dir = scratch("partial");
    let path = dir.join("a.toml");
    fs::write(&path, "old").expect("a file");
    let failed = save_with(
        &path,
        "newer",
        Some("old"),
        &dir.join("none"),
        |file, text| {
            file.write_all(&text.as_bytes()[..2])?;
            Err(std::io::Error::other("disk full"))
        },
    );
    assert!(matches!(failed, Err(SaveError::Io(_))), "{failed:?}");
    assert_eq!(fs::read_to_string(&path).expect("a file"), "old");
    assert_eq!(fs::read_dir(&dir).expect("the folder").count(), 1);
}

#[test]
fn a_file_changed_outside_is_not_written_over() {
    let dir = scratch("outside");
    let path = dir.join("own/a.toml");
    let shipped = dir.join("none");
    assert_eq!(
        save(&path, "one", None, &shipped),
        Ok(()),
        "makes the folder"
    );
    assert_eq!(save(&path, "two", None, &shipped), Err(SaveError::Exists));
    fs::write(&path, "ony").expect("a change of the same length");
    assert_eq!(
        save(&path, "two", Some("one"), &shipped),
        Err(SaveError::ChangedOutside)
    );
    assert_eq!(fs::read_to_string(&path).expect("a file"), "ony");
    assert_eq!(save(&path, "two", Some("ony"), &shipped), Ok(()));
    assert_eq!(fs::read_to_string(&path).expect("a file"), "two");
}

#[test]
fn the_list_holds_every_shipped_file_the_s65_among_them() {
    let own = scratch("list-own");
    let listed = list(&shipped_engines(), &own);
    let count = fs::read_dir(shipped_engines()).expect("engines").count();
    assert_eq!(listed.len(), count);
    let s65 = listed
        .iter()
        .find(|l| l.path.ends_with("bmw_s65.toml"))
        .expect("the S65");
    assert_eq!(s65.name, "BMW S65");
    assert!(s65.shipped && s65.error.is_none());
}

#[test]
fn a_broken_file_is_listed_with_its_error() {
    let own = scratch("broken");
    fs::write(own.join("bad.toml"), "[identity\n").expect("a file");
    fs::write(own.join("note.txt"), "x").expect("a file");
    let listed = list(&own.join("none"), &own);
    assert_eq!(listed.len(), 1, "{listed:?}");
    assert_eq!(listed[0].name, "bad");
    assert!(listed[0].error.is_some() && !listed[0].shipped);
}

#[test]
fn a_missing_engine_folder_says_where_it_looked() {
    let dir = scratch("missing");
    let (local, source) = (dir.join("here"), dir.join("there"));
    assert_eq!(
        shipped_dir(&local, &source),
        Err(vec![local.clone(), source.clone()])
    );
    fs::create_dir(&source).expect("a folder");
    assert_eq!(shipped_dir(&local, &source), Ok(source.clone()));
    fs::create_dir(&local).expect("a folder");
    assert_eq!(shipped_dir(&local, &source), Ok(local));
    assert_eq!(list(&dir.join("gone"), &dir.join("gone too")), []);
}

#[test]
fn an_own_copy_says_once_where_it_came_from() {
    let line = "# Own engine saved from a.toml. [user] marks a changed value; \
                older comments may describe the old one.";
    let copy = own_copy_text("# BMW\nx = 1\n", "a.toml");
    assert_eq!(copy, format!("{line}\n# BMW\nx = 1\n"));
    assert_eq!(own_copy_text(&copy, "b.toml"), copy);
}

#[test]
#[ignore = "piece: files"]
fn a_link_into_shipped_is_refused() {
    let dir = scratch("link-in");
    let shipped = dir.join("shipped");
    let own = dir.join("own");
    fs::create_dir(&shipped).expect("a folder");
    fs::create_dir(&own).expect("a folder");
    fs::write(shipped.join("a.toml"), "old").expect("a file");
    let link = own.join("a.toml");
    std::os::unix::fs::symlink(shipped.join("a.toml"), &link).expect("a link");
    assert_eq!(
        save(&link, "new", Some("old"), &shipped),
        Err(SaveError::Shipped)
    );
    assert!(fs::symlink_metadata(&link).expect("the link").is_symlink());
    assert_eq!(
        fs::read_to_string(shipped.join("a.toml")).expect("a file"),
        "old"
    );
}

#[test]
#[ignore = "piece: files"]
fn a_linked_own_file_is_written_through_the_link() {
    let dir = scratch("link-own");
    let real = dir.join("real");
    let own = dir.join("own");
    fs::create_dir(&real).expect("a folder");
    fs::create_dir(&own).expect("a folder");
    fs::write(real.join("b.toml"), "old").expect("a file");
    let link = own.join("b.toml");
    std::os::unix::fs::symlink(real.join("b.toml"), &link).expect("a link");
    assert_eq!(save(&link, "new", Some("old"), &dir.join("none")), Ok(()));
    assert_eq!(
        fs::read_to_string(real.join("b.toml")).expect("a file"),
        "new"
    );
    assert!(fs::symlink_metadata(&link).expect("the link").is_symlink());
}

#[test]
#[ignore = "piece: files"]
fn a_missing_folder_cannot_hide_a_link_into_shipped() {
    let dir = scratch("link-behind");
    let shipped = dir.join("shipped");
    let own = dir.join("own");
    fs::create_dir(&shipped).expect("a folder");
    fs::create_dir(&own).expect("a folder");
    fs::write(shipped.join("a.toml"), "old").expect("a file");
    std::os::unix::fs::symlink(&shipped, own.join("link")).expect("a link");
    let through = own.join("missing/../link");
    assert_eq!(
        save(&through.join("a.toml"), "new", Some("old"), &shipped),
        Err(SaveError::Shipped)
    );
    assert_eq!(
        save(&through.join("b.toml"), "new", None, &shipped),
        Err(SaveError::Shipped)
    );
    assert_eq!(
        fs::read_to_string(shipped.join("a.toml")).expect("a file"),
        "old"
    );
    assert!(!shipped.join("b.toml").exists());
    assert!(!own.join("missing").exists());
}

#[test]
#[ignore = "piece: files"]
fn an_own_copy_ends_its_line_as_the_file_does() {
    let line = "# Own engine saved from a.toml. [user] marks a changed value; \
                older comments may describe the old one.";
    assert_eq!(
        own_copy_text("x = 1\r\n", "a.toml"),
        format!("{line}\r\nx = 1\r\n")
    );
}
