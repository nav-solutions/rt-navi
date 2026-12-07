use std::{
    collections::VecDeque,
    io::{Result as IoResult, Write},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
};

/// Maximal number of log lines we keep in memory
const CAPACITY: usize = 500;

/// Log sink, shared between the logger (writer) and the terminal UI (reader).
/// While the terminal UI is not active, lines are also echoed to stdout,
/// so the (headless) behavior and early failures remain visible.
#[derive(Clone, Default)]
pub struct LogBuffer {
    lines: Arc<Mutex<VecDeque<String>>>,
    pending: Arc<Mutex<String>>,
    echo: Arc<AtomicBool>,
}

impl LogBuffer {
    pub fn new() -> Self {
        let buffer = Self::default();
        buffer.set_echo(true);
        buffer
    }

    /// Echo (or not) every line to stdout
    pub fn set_echo(&self, echo: bool) {
        self.echo.store(echo, Ordering::Relaxed);
    }

    /// Returns (up to) the `n` most recent log lines, oldest first.
    pub fn latest(&self, n: usize) -> Vec<String> {
        let lines = self.lines.lock().unwrap_or_else(|e| e.into_inner());
        let skip = lines.len().saturating_sub(n);
        lines.iter().skip(skip).cloned().collect()
    }
}

impl Write for LogBuffer {
    fn write(&mut self, buf: &[u8]) -> IoResult<usize> {
        if self.echo.load(Ordering::Relaxed) {
            std::io::stdout().write_all(buf)?;
        }

        let mut pending = self.pending.lock().unwrap_or_else(|e| e.into_inner());
        pending.push_str(&String::from_utf8_lossy(buf));

        // only complete lines are published
        if let Some(last_eol) = pending.rfind('\n') {
            let remainder = pending.split_off(last_eol + 1);
            let mut lines = self.lines.lock().unwrap_or_else(|e| e.into_inner());

            for line in pending.lines().filter(|line| !line.is_empty()) {
                if lines.len() == CAPACITY {
                    lines.pop_front();
                }
                lines.push_back(line.to_string());
            }

            *pending = remainder;
        }

        Ok(buf.len())
    }

    fn flush(&mut self) -> IoResult<()> {
        if self.echo.load(Ordering::Relaxed) {
            std::io::stdout().flush()?;
        }
        Ok(())
    }
}
