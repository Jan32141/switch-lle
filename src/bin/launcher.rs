//! switch-lle-launcher: the machine manager (see `switch_lle::launcher`).

// No console window on Windows: the launcher is a GUI program.
#![cfg_attr(windows, windows_subsystem = "windows")]

fn main() -> std::process::ExitCode {
    match switch_lle::launcher::run() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("switch-lle-launcher: {}", e);
            std::process::ExitCode::FAILURE
        }
    }
}
