//! Terminal user interface

mod app;
mod logger;
mod ui;

pub use app::App;
pub use logger::LogBuffer;

use std::{io::Result as IoResult, time::Duration};

use ratatui::{
    DefaultTerminal,
    crossterm::event::{self, Event, KeyCode, KeyEventKind, KeyModifiers},
};

pub struct Tui {
    terminal: DefaultTerminal,
    logs: LogBuffer,
}

impl Tui {
    /// Takes control of the terminal (alternate screen, raw mode).
    /// The terminal is restored on drop, and on panic.
    pub fn new(logs: LogBuffer) -> Self {
        let terminal = ratatui::init();

        // stdout now belongs to the TUI
        logs.set_echo(false);

        Self { terminal, logs }
    }

    pub fn draw(&mut self, app: &App) -> IoResult<()> {
        self.terminal
            .draw(|frame| ui::draw(frame, app, &self.logs))?;
        Ok(())
    }

    /// Consumes all pending terminal events, without blocking
    pub fn handle_events(&mut self, app: &mut App) -> IoResult<()> {
        while event::poll(Duration::ZERO)? {
            if let Event::Key(key) = event::read()? {
                if key.kind != KeyEventKind::Press {
                    continue;
                }

                match key.code {
                    KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => {
                        app.should_quit = true;
                    },
                    KeyCode::Esc => app.should_quit = true,
                    KeyCode::Left | KeyCode::Char('h') | KeyCode::BackTab => app.previous_tab(),
                    KeyCode::Right | KeyCode::Char('l') | KeyCode::Tab => app.next_tab(),
                    KeyCode::Char(c) => app.on_key_press(c),
                    _ => {},
                }
            }
        }

        Ok(())
    }
}

impl Drop for Tui {
    fn drop(&mut self) {
        ratatui::restore();
        self.logs.set_echo(true);
    }
}
