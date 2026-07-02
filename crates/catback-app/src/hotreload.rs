use notify::{Event, EventKind, RecommendedWatcher, RecursiveMode, Watcher};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver};

/// Watch dirs for changes to `.ron` files (engines and cars). Dirs that don't
/// exist are skipped. The watcher must be kept alive.
pub fn watch(dirs: &[&Path]) -> anyhow::Result<(RecommendedWatcher, Receiver<PathBuf>)> {
    let (tx, rx) = mpsc::channel();
    let mut watcher = notify::recommended_watcher(move |res: notify::Result<Event>| {
        if let Ok(ev) = res {
            if matches!(ev.kind, EventKind::Create(_) | EventKind::Modify(_)) {
                for p in ev.paths {
                    if p.extension().is_some_and(|e| e == "ron") {
                        let _ = tx.send(p);
                    }
                }
            }
        }
    })?;
    for dir in dirs {
        if dir.is_dir() {
            watcher.watch(dir, RecursiveMode::NonRecursive)?;
        }
    }
    Ok((watcher, rx))
}
