// suspkin desktop shell (Tauri 2).
//
// Opens the window at once and starts the Python engine (`suspkin-server`, a PyInstaller build of
// `python -m suspkin serve`) as a sidecar on 127.0.0.1 with a random port and token. The page asks for the
// engine's address with the `engine_info` command (polled while the sidecar starts) and gets the port and token
// from the sidecar's first stdout line {"event":"listening","port":…,"token":…}; the token never appears in a URL or
// a served page. If the sidecar exits (crash, killed, failed start), `engine_info` reports it, the page shows its
// "Engine stopped" dialog, and its Restart button calls `restart_engine`, which spawns a new sidecar. The sidecar is
// killed when the app exits.
//
// Files: the native save / open / ask dialogs come from tauri-plugin-dialog (the page calls them for Save as, Compare
// with and Export report). Closing the window with unsaved changes: the close is held, the page is told
// (`suspkin://close-requested`), asks, and calls `confirm_close` to close for real.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};
use tauri::{AppHandle, Emitter, Manager, RunEvent, WebviewUrl, WebviewWindowBuilder, WindowEvent};
use tauri_plugin_shell::{process::CommandChild, process::CommandEvent, ShellExt};

#[derive(Default)]
struct Engine {
    child: Option<CommandChild>,
    port: Option<u16>,
    token: Option<String>,
    stopped: Option<String>,
    /// incremented on every spawn, so events of an old sidecar are ignored
    generation: u64,
}

struct EngineState(Mutex<Engine>);

#[derive(serde::Deserialize)]
struct Listening {
    port: u16,
    token: String,
}

#[derive(serde::Serialize)]
struct EngineInfo {
    port: Option<u16>,
    token: Option<String>,
    stopped: Option<String>,
}

fn spawn_engine(app: &AppHandle) {
    let state = app.state::<EngineState>();
    let generation = {
        let mut e = state.0.lock().unwrap();
        if let Some(child) = e.child.take() {
            let _ = child.kill();
        }
        e.generation += 1;
        e.port = None;
        e.token = None;
        e.stopped = None;
        e.generation
    };
    // the engine is a one-folder PyInstaller build shipped as a resource (engine/suspkin-server[.exe])
    let exe = if cfg!(windows) { "suspkin-server.exe" } else { "suspkin-server" };
    let spawned = match app.path().resource_dir() {
        Ok(dir) => {
            let engine = dir.join("engine");
            app.shell()
                .command(engine.join(exe))
                .current_dir(&engine)
                .args(["serve", "--port", "0", "--exit-with-stdin"])
                .spawn()
                .map_err(|e| e.to_string())
        }
        Err(e) => Err(e.to_string()),
    };
    let (mut rx, child) = match spawned {
        Ok(x) => x,
        Err(err) => {
            state.0.lock().unwrap().stopped =
                Some(format!("The engine could not be started: {err}"));
            return;
        }
    };
    state.0.lock().unwrap().child = Some(child);
    let handle = app.clone();
    tauri::async_runtime::spawn(async move {
        let mut stderr_tail = String::new();
        while let Some(ev) = rx.recv().await {
            let state = handle.state::<EngineState>();
            let mut e = state.0.lock().unwrap();
            if e.generation != generation {
                return;
            }
            match ev {
                CommandEvent::Stdout(line) => {
                    if e.port.is_none() {
                        let text = String::from_utf8_lossy(&line);
                        if let Ok(l) = serde_json::from_str::<Listening>(text.trim()) {
                            e.port = Some(l.port);
                            e.token = Some(l.token);
                        }
                    }
                }
                CommandEvent::Stderr(line) => {
                    stderr_tail.push_str(&String::from_utf8_lossy(&line));
                    if stderr_tail.len() > 4000 {
                        let mut cut = stderr_tail.len() - 2000;
                        while !stderr_tail.is_char_boundary(cut) {
                            cut += 1;
                        }
                        stderr_tail = stderr_tail[cut..].to_string();
                    }
                }
                CommandEvent::Terminated(payload) => {
                    e.child = None;
                    e.port = None;
                    e.token = None;
                    let code = payload
                        .code
                        .map(|c| c.to_string())
                        .unwrap_or_else(|| "a signal".into());
                    let tail = stderr_tail.trim();
                    e.stopped = Some(if tail.is_empty() {
                        format!("The engine exited (code {code}).")
                    } else {
                        format!("The engine exited (code {code}): {tail}")
                    });
                    return;
                }
                CommandEvent::Error(err) => {
                    e.stopped = Some(format!("The engine failed: {err}"));
                }
                _ => {}
            }
        }
    });
}

#[tauri::command]
fn engine_info(state: tauri::State<EngineState>) -> EngineInfo {
    let e = state.0.lock().unwrap();
    EngineInfo {
        port: e.port,
        token: e.token.clone(),
        stopped: e.stopped.clone(),
    }
}

#[tauri::command]
fn restart_engine(app: AppHandle) {
    spawn_engine(&app);
}

/// Set by the page once the user agreed to close (or nothing was unsaved).
static CLOSE_OK: AtomicBool = AtomicBool::new(false);
/// Set by the page once it listens for close requests; until then the window closes at once.
static GUARD: AtomicBool = AtomicBool::new(false);
/// When the last close request was handed to the page and not yet answered: a page that does not answer within
/// HUNG_AFTER (hung or crashed) cannot keep the window open, the next close goes through.
static ASKED: Mutex<Option<Instant>> = Mutex::new(None);
const HUNG_AFTER: Duration = Duration::from_secs(5);

#[tauri::command]
fn close_answered() {
    *ASKED.lock().unwrap() = None;
}

#[tauri::command]
fn close_guard(on: bool) {
    GUARD.store(on, Ordering::SeqCst);
}

#[tauri::command]
fn confirm_close(app: AppHandle) {
    CLOSE_OK.store(true, Ordering::SeqCst);
    if let Some(w) = app.get_webview_window("main") {
        let _ = w.close();
    }
}

fn main() {
    let app = tauri::Builder::default()
        .plugin(tauri_plugin_shell::init())
        .plugin(tauri_plugin_dialog::init())
        .manage(EngineState(Mutex::new(Engine::default())))
        .invoke_handler(tauri::generate_handler![engine_info, restart_engine, confirm_close, close_guard, close_answered])
        .on_window_event(|window, event| {
            if let WindowEvent::CloseRequested { api, .. } = event {
                if GUARD.load(Ordering::SeqCst) && !CLOSE_OK.load(Ordering::SeqCst) {
                    let mut asked = ASKED.lock().unwrap();
                    let hung = matches!(*asked, Some(t) if t.elapsed() > HUNG_AFTER);
                    if !hung {
                        // the page decides: it asks when there are unsaved changes, then calls confirm_close (or
                        // close_answered when the user keeps the window)
                        api.prevent_close();
                        if asked.is_none() {
                            *asked = Some(Instant::now());
                        }
                        let _ = window.emit("suspkin://close-requested", ());
                    }
                }
            }
        })
        .setup(|app| {
            spawn_engine(app.handle());
            let mut window = WebviewWindowBuilder::new(app, "main", WebviewUrl::App("index.html".into()))
                .title("suspkin")
                .inner_size(1440.0, 900.0)
                .min_inner_size(1024.0, 640.0);
            // Windows only, for the automated UI test: SUSPKIN_WEBVIEW_DEBUG_PORT opens WebView2's DevTools protocol on
            // 127.0.0.1 (Tauri passes its own browser arguments, so WebView2's environment variable is ignored)
            if let Ok(port) = std::env::var("SUSPKIN_WEBVIEW_DEBUG_PORT") {
                if let Ok(port) = port.parse::<u16>() {
                    window = window.additional_browser_args(&format!(
                        "--disable-features=msWebOOUI,msPdfOOUI,msSmartScreenProtection --remote-debugging-port={port}"
                    ));
                }
            }
            window.build()?;
            Ok(())
        })
        .build(tauri::generate_context!())
        .expect("error while building the suspkin app");
    app.run(|handle, event| {
        if let RunEvent::Exit = event {
            if let Some(child) = handle.state::<EngineState>().0.lock().unwrap().child.take() {
                let _ = child.kill();
            }
        }
    });
}
