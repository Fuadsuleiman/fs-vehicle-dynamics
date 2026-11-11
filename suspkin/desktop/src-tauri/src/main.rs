// suspkin desktop shell (Tauri 2).
//
// Starts the Python engine (`suspkin-server`, a PyInstaller build of `python -m suspkin serve`) as a sidecar on
// 127.0.0.1 with a random port and token, reads its first stdout line {"event":"listening","port":…,"token":…},
// then opens the window with that address injected as `window.SUSPKIN_SERVER` before the page loads. The sidecar
// is killed when the app exits.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::sync::Mutex;
use tauri::{Manager, RunEvent, WebviewUrl, WebviewWindowBuilder};
use tauri_plugin_shell::{process::CommandChild, process::CommandEvent, ShellExt};

struct Sidecar(Mutex<Option<CommandChild>>);

#[derive(serde::Deserialize)]
struct Listening {
    port: u16,
    token: String,
}

fn main() {
    let app = tauri::Builder::default()
        .plugin(tauri_plugin_shell::init())
        .manage(Sidecar(Mutex::new(None)))
        .setup(|app| {
            let handle = app.handle().clone();
            let (mut rx, child) = app
                .shell()
                .sidecar("suspkin-server")?
                .args(["serve", "--port", "0"])
                .spawn()?;
            app.state::<Sidecar>().0.lock().unwrap().replace(child);
            tauri::async_runtime::spawn(async move {
                let mut opened = false;
                while let Some(ev) = rx.recv().await {
                    if let CommandEvent::Stdout(line) = ev {
                        if opened {
                            continue;
                        }
                        let text = String::from_utf8_lossy(&line);
                        if let Ok(l) = serde_json::from_str::<Listening>(text.trim()) {
                            let script = format!(
                                "window.SUSPKIN_SERVER = {{ base: 'http://127.0.0.1:{}', token: {} }};",
                                l.port,
                                serde_json::to_string(&l.token).unwrap()
                            );
                            let _ = WebviewWindowBuilder::new(&handle, "main", WebviewUrl::App("index.html".into()))
                                .title("suspkin")
                                .inner_size(1440.0, 900.0)
                                .min_inner_size(1024.0, 640.0)
                                .initialization_script(&script)
                                .build();
                            opened = true;
                        }
                    }
                }
            });
            Ok(())
        })
        .build(tauri::generate_context!())
        .expect("error while building the suspkin app");
    app.run(|handle, event| {
        if let RunEvent::Exit = event {
            if let Some(child) = handle.state::<Sidecar>().0.lock().unwrap().take() {
                let _ = child.kill();
            }
        }
    });
}
