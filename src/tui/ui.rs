use ratatui::{
    Frame,
    layout::{Constraint, Layout, Rect},
    style::{Color, Modifier, Style, Stylize},
    symbols::Marker,
    text::{Line, Span},
    widgets::{
        Axis, Block, Cell, Chart, Dataset, GraphType, LegendPosition, Paragraph, Row, Table, Tabs,
        Wrap,
        canvas::{Canvas, Circle, Context, Line as CanvasLine, Points},
    },
};

use gnss_rtk::prelude::{Constellation, Epoch, SV};

use crate::tui::{
    LogBuffer,
    app::{App, ErrorSample, TABS},
};

/// Elevation circles drawn on the compass (degrees)
const ELEVATION_CIRCLES_DEG: [f64; 3] = [0.0, 30.0, 60.0];

/// Grid color
const GRID: Color = Color::DarkGray;

pub fn draw(frame: &mut Frame, app: &App, logs: &LogBuffer) {
    let [header, body, status, logs_area] = Layout::vertical([
        Constraint::Length(3),
        Constraint::Min(12),
        Constraint::Length(1),
        Constraint::Length(8),
    ])
    .areas(frame.area());

    let tabs = Tabs::new(TABS.iter().map(|t| Line::from(*t)))
        .block(Block::bordered().title(" rt-navi ".bold()))
        .style(Style::default().fg(Color::Green))
        .highlight_style(
            Style::default()
                .fg(Color::Yellow)
                .add_modifier(Modifier::BOLD),
        )
        .select(app.tab);

    frame.render_widget(tabs, header);

    match app.tab {
        0 => draw_sky_tab(frame, app, body),
        _ => draw_error_tab(frame, app, body),
    }

    draw_status(frame, app, status);
    draw_logs(frame, logs, logs_area);
}

/// Color associated to each constellation
fn constellation_color(constellation: Constellation) -> Color {
    match constellation {
        Constellation::GPS => Color::Green,
        Constellation::Galileo => Color::Cyan,
        Constellation::QZSS => Color::Magenta,
        Constellation::BeiDou => Color::Red,
        Constellation::Glonass => Color::Yellow,
        _ => Color::Gray,
    }
}

/// Largest area of (approximately) square aspect, centered in `area`.
/// Terminal cells are about twice as high as they are wide.
fn square(area: Rect) -> Rect {
    let height = area.height.min(area.width / 2);
    let width = height * 2;

    Rect {
        x: area.x + (area.width - width) / 2,
        y: area.y + (area.height - height) / 2,
        width,
        height,
    }
}

fn draw_sky_tab(frame: &mut Frame, app: &App, area: Rect) {
    let [compass, side] =
        Layout::horizontal([Constraint::Min(30), Constraint::Length(46)]).areas(area);

    let [summary, table] =
        Layout::vertical([Constraint::Length(13), Constraint::Min(5)]).areas(side);

    draw_compass(frame, app, compass);
    draw_summary(frame, app, summary);
    draw_sv_table(frame, app, table);
}

/// Polar projection of the sky: zenith at the center, horizon on the outer circle,
/// North up and East to the right (as seen from above).
fn draw_compass(frame: &mut Frame, app: &App, area: Rect) {
    let title = format!(" Sky ({} SV) ", app.sky.len());

    let canvas = Canvas::default()
        .block(Block::bordered().title(title))
        .marker(Marker::Braille)
        .x_bounds([-1.2, 1.2])
        .y_bounds([-1.2, 1.2])
        .paint(|ctx| {
            paint_compass_grid(ctx);
            ctx.layer();

            for sat in app.sky.iter() {
                let radius = (90.0 - sat.elevation_deg.clamp(0.0, 90.0)) / 90.0;
                let (sin_az, cos_az) = sat.azimuth_deg.to_radians().sin_cos();
                let (x, y) = (radius * sin_az, radius * cos_az);

                let color = constellation_color(sat.sv.constellation);

                ctx.draw(&Points::new(&[(x, y)], color));

                ctx.print(
                    x + 0.04,
                    y,
                    Span::styled(
                        format!("{:x}", sat.sv),
                        Style::default().fg(color).add_modifier(Modifier::BOLD),
                    ),
                );
            }
        });

    frame.render_widget(canvas, square(area));
}

fn paint_compass_grid(ctx: &mut Context<'_>) {
    for elevation_deg in ELEVATION_CIRCLES_DEG {
        let radius = (90.0 - elevation_deg) / 90.0;

        ctx.draw(&Circle {
            x: 0.0,
            y: 0.0,
            radius,
            color: GRID,
        });

        if elevation_deg > 0.0 {
            ctx.print(
                0.02,
                radius + 0.03,
                Span::styled(format!("{}°", elevation_deg), Style::default().fg(GRID)),
            );
        }
    }

    ctx.draw(&CanvasLine {
        x1: -1.0,
        y1: 0.0,
        x2: 1.0,
        y2: 0.0,
        color: GRID,
    });

    ctx.draw(&CanvasLine {
        x1: 0.0,
        y1: -1.0,
        x2: 0.0,
        y2: 1.0,
        color: GRID,
    });

    for (x, y, label) in [
        (-0.02, 1.08, "N"),
        (1.07, 0.0, "E"),
        (-0.02, -1.12, "S"),
        (-1.15, 0.0, "W"),
    ] {
        ctx.print(x, y, label.bold());
    }
}

fn draw_summary(frame: &mut Frame, app: &App, area: Rect) {
    let label = |s: &'static str| Span::styled(s, Style::default().fg(Color::Yellow));

    let mut lines = vec![Line::from(Span::styled(
        "rt-navi",
        Style::default().add_modifier(Modifier::BOLD),
    ))];

    match &app.solution {
        Some(sol) => {
            let (lat, long, alt) = sol.lat_long_alt_deg_deg_m;
            lines.push(Line::from(vec![
                label(" epoch "),
                Span::raw(sol.epoch.to_string()),
            ]));
            lines.push(Line::from(vec![
                label(" lat/long "),
                Span::raw(format!("{:.7}° {:.7}°", lat, long)),
            ]));
            lines.push(Line::from(vec![
                label(" alt "),
                Span::raw(format!("{:.3} m", alt)),
            ]));
            lines.push(Line::from(vec![
                label(" dt "),
                Span::raw(format!("{:.3E} s", sol.clock_offset_s)),
                label("  gdop "),
                Span::raw(format!("{:.2}", sol.gdop)),
                label("  sv "),
                Span::raw(sol.num_sv.to_string()),
            ]));
        },
        None => lines.push(Line::from(" no solution yet".italic())),
    }

    lines.push(Line::from(Span::styled(
        "u-blox firmware",
        Style::default().add_modifier(Modifier::BOLD),
    )));

    match &app.ublox {
        Some(fix) => {
            let (lat, long, alt) = fix.lat_long_alt_deg_deg_m;
            let (h_acc, v_acc) = fix.h_v_accuracy_m;
            lines.push(Line::from(vec![
                label(" epoch "),
                Span::raw(fix.epoch.to_string()),
            ]));
            lines.push(Line::from(vec![
                label(" lat/long "),
                Span::raw(format!("{:.7}° {:.7}°", lat, long)),
            ]));
            lines.push(Line::from(vec![
                label(" alt "),
                Span::raw(format!("{:.3} m (ellipsoid)", alt)),
            ]));
            lines.push(Line::from(vec![
                label(" acc "),
                Span::raw(format!("h={:.2} m v={:.2} m", h_acc, v_acc)),
                label("  sv "),
                Span::raw(fix.num_sv.to_string()),
            ]));
        },
        None => lines.push(Line::from(" no fix yet".italic())),
    }

    if let Some(error) = app.latest_error() {
        lines.push(Line::from(vec![
            label(" error "),
            Span::raw(format!(
                "2D={:.2} m 3D={:.2} m",
                error.horizontal_m(),
                error.norm_m()
            )),
        ]));
    }

    let paragraph = Paragraph::new(lines)
        .block(Block::bordered().title(" Solutions "))
        .wrap(Wrap { trim: false });

    frame.render_widget(paragraph, area);
}

fn draw_sv_table(frame: &mut Frame, app: &App, area: Rect) {
    // every satellite we know about
    let mut satellites: Vec<SV> = app
        .tracked
        .iter()
        .chain(app.ephemerides.iter())
        .chain(app.sky.iter().map(|sat| &sat.sv))
        .copied()
        .collect();

    satellites.sort();
    satellites.dedup();

    let yes_no = |b: bool| {
        if b {
            Span::styled("✓", Style::default().fg(Color::Green))
        } else {
            Span::styled("·", Style::default().fg(GRID))
        }
    };

    let rows = satellites.iter().map(|sv| {
        let sky = app.sky.iter().find(|sat| sat.sv == *sv);

        let (elev, azim) = match sky {
            Some(sat) => (
                format!("{:5.1}", sat.elevation_deg),
                format!("{:5.1}", sat.azimuth_deg),
            ),
            None => ("    -".to_string(), "    -".to_string()),
        };

        Row::new(vec![
            Cell::from(Span::styled(
                format!("{:x}", sv),
                Style::default().fg(constellation_color(sv.constellation)),
            )),
            Cell::from(elev),
            Cell::from(azim),
            Cell::from(yes_no(app.tracked.contains(sv))),
            Cell::from(yes_no(app.ephemerides.contains(sv))),
            Cell::from(yes_no(sky.is_some())),
        ])
    });

    let table = Table::new(
        rows,
        [
            Constraint::Length(5),
            Constraint::Length(7),
            Constraint::Length(7),
            Constraint::Length(7),
            Constraint::Length(5),
            Constraint::Length(5),
        ],
    )
    .header(
        Row::new(vec!["SV", "Elev°", "Azim°", "Track", "Eph", "Used"])
            .style(Style::default().fg(Color::Yellow)),
    )
    .block(Block::bordered().title(" Satellites "));

    frame.render_widget(table, area);
}

fn draw_error_tab(frame: &mut Frame, app: &App, area: Rect) {
    if app.errors.is_empty() {
        let text = vec![
            Line::from(""),
            Line::from(" Waiting for our solution and the u-blox solution at the same epoch.."),
            Line::from(""),
            Line::from(" Note: the u-blox firmware only resolves one solution every"),
            Line::from(" `nav_rate` measurements (UBX-CFG-RATE)."),
        ];

        let paragraph =
            Paragraph::new(text).block(Block::bordered().title(" Error vs u-blox (ENU) "));

        frame.render_widget(paragraph, area);
        return;
    }

    let [chart, bottom] =
        Layout::vertical([Constraint::Percentage(60), Constraint::Min(8)]).areas(area);

    let [scatter, stats] =
        Layout::horizontal([Constraint::Percentage(50), Constraint::Min(30)]).areas(bottom);

    draw_error_chart(frame, app, chart);
    draw_horizontal_scatter(frame, app, scatter);
    draw_error_statistics(frame, app, stats);
}

/// Axis labels: min, mean, max
fn labels(bounds: [f64; 2], unit: &str) -> Vec<Line<'static>> {
    vec![
        Line::from(format!("{:.1}{}", bounds[0], unit)),
        Line::from(format!("{:.1}{}", (bounds[0] + bounds[1]) / 2.0, unit)),
        Line::from(format!("{:.1}{}", bounds[1], unit)),
    ]
}

/// Error series (E, N, U, 3D), in seconds since the oldest sample
fn draw_error_chart(frame: &mut Frame, app: &App, area: Rect) {
    let t0 = app.errors[0].epoch;
    let elapsed = |epoch: Epoch| (epoch - t0).to_seconds();

    let series = |f: fn(&ErrorSample) -> f64| -> Vec<(f64, f64)> {
        app.errors
            .iter()
            .map(|e| (elapsed(e.epoch), f(e)))
            .collect()
    };

    let east = series(|e| e.east_m);
    let north = series(|e| e.north_m);
    let up = series(|e| e.up_m);
    let norm = series(|e| e.norm_m());

    let t_max = elapsed(app.errors[app.errors.len() - 1].epoch);
    let x_bounds = if t_max > 0.0 {
        [0.0, t_max]
    } else {
        [-1.0, 1.0]
    };

    let max_abs = east
        .iter()
        .chain(north.iter())
        .chain(up.iter())
        .chain(norm.iter())
        .fold(1.0_f64, |max, (_, y)| max.max(y.abs()))
        * 1.1;

    let y_bounds = [-max_abs, max_abs];

    let datasets = vec![
        dataset("East", Color::Cyan, &east),
        dataset("North", Color::Yellow, &north),
        dataset("Up", Color::Magenta, &up),
        dataset("3D", Color::Red, &norm),
    ];

    let title = match app.latest_error() {
        Some(e) => format!(
            " Error vs u-blox | E={:.2}m N={:.2}m U={:.2}m 3D={:.2}m ",
            e.east_m,
            e.north_m,
            e.up_m,
            e.norm_m()
        ),
        None => " Error vs u-blox ".to_string(),
    };

    let chart = Chart::new(datasets)
        .block(Block::bordered().title(title))
        .legend_position(Some(LegendPosition::TopRight))
        .x_axis(
            Axis::default()
                .title(format!("seconds since {}", t0))
                .style(Style::default().fg(Color::Gray))
                .labels(labels(x_bounds, "s"))
                .bounds(x_bounds),
        )
        .y_axis(
            Axis::default()
                .title("meters")
                .style(Style::default().fg(Color::Gray))
                .labels(labels(y_bounds, "m"))
                .bounds(y_bounds),
        );

    frame.render_widget(chart, area);
}

fn dataset<'a>(name: &'static str, color: Color, data: &'a [(f64, f64)]) -> Dataset<'a> {
    Dataset::default()
        .name(name)
        .marker(Marker::Braille)
        .graph_type(GraphType::Line)
        .style(Style::default().fg(color))
        .data(data)
}

/// Horizontal error (East, North) scatter, centered on the u-blox solution
fn draw_horizontal_scatter(frame: &mut Frame, app: &App, area: Rect) {
    let points: Vec<(f64, f64)> = app.errors.iter().map(|e| (e.east_m, e.north_m)).collect();

    let max_abs = points
        .iter()
        .fold(1.0_f64, |max, (e, n)| max.max(e.abs()).max(n.abs()))
        * 1.15;

    let stats = app.statistics();
    let rms_2d = stats[3].rms;

    let canvas = Canvas::default()
        .block(Block::bordered().title(format!(" Horizontal (2D rms={:.2}m) ", rms_2d)))
        .marker(Marker::Braille)
        .x_bounds([-max_abs, max_abs])
        .y_bounds([-max_abs, max_abs])
        .paint(|ctx| {
            ctx.draw(&CanvasLine {
                x1: -max_abs,
                y1: 0.0,
                x2: max_abs,
                y2: 0.0,
                color: GRID,
            });
            ctx.draw(&CanvasLine {
                x1: 0.0,
                y1: -max_abs,
                x2: 0.0,
                y2: max_abs,
                color: GRID,
            });
            ctx.draw(&Circle {
                x: 0.0,
                y: 0.0,
                radius: rms_2d,
                color: Color::Red,
            });

            ctx.print(0.02 * max_abs, 0.9 * max_abs, "N".bold());
            ctx.print(0.9 * max_abs, 0.02 * max_abs, "E".bold());
            ctx.print(
                -0.98 * max_abs,
                -0.95 * max_abs,
                Span::styled(format!("±{:.1}m", max_abs), Style::default().fg(GRID)),
            );

            ctx.layer();
            ctx.draw(&Points::new(&points, Color::Cyan));

            if let Some(latest) = points.last() {
                ctx.draw(&Points::new(&[*latest], Color::Yellow));
            }
        });

    frame.render_widget(canvas, square(area));
}

fn draw_error_statistics(frame: &mut Frame, app: &App, area: Rect) {
    let names = ["East", "North", "Up", "2D", "3D"];

    let rows = names.iter().zip(app.statistics()).map(|(name, stats)| {
        Row::new(vec![
            Cell::from(*name),
            Cell::from(format!("{:9.3}", stats.mean)),
            Cell::from(format!("{:9.3}", stats.rms)),
        ])
    });

    let table = Table::new(
        rows,
        [
            Constraint::Length(7),
            Constraint::Length(11),
            Constraint::Length(11),
        ],
    )
    .header(Row::new(vec!["", "mean (m)", "rms (m)"]).style(Style::default().fg(Color::Yellow)))
    .block(Block::bordered().title(format!(
        " Statistics ({} samples, 'c' to clear) ",
        app.errors.len()
    )));

    frame.render_widget(table, area);
}

fn draw_status(frame: &mut Frame, app: &App, area: Rect) {
    let mut spans = vec![
        Span::styled(" tracked ", Style::default().fg(Color::Yellow)),
        Span::raw(app.tracked.len().to_string()),
        Span::styled("  ephemerides ", Style::default().fg(Color::Yellow)),
        Span::raw(app.ephemerides.len().to_string()),
        Span::styled("  solver failures ", Style::default().fg(Color::Yellow)),
        Span::raw(app.solver_failures.to_string()),
    ];

    if let Some(failure) = &app.last_failure {
        spans.push(Span::styled(
            format!(" ({})", failure),
            Style::default().fg(Color::Red),
        ));
    }

    spans.push(Span::styled(
        "  | ←/→ tab, 1-2, c clear, q quit",
        Style::default().fg(GRID),
    ));

    frame.render_widget(Paragraph::new(Line::from(spans)), area);
}

fn draw_logs(frame: &mut Frame, logs: &LogBuffer, area: Rect) {
    let lines = logs
        .latest(area.height.saturating_sub(2) as usize)
        .into_iter()
        .map(|line| {
            let color = if line.contains("ERROR") {
                Color::Red
            } else if line.contains("WARN") {
                Color::Yellow
            } else if line.contains("DEBUG") || line.contains("TRACE") {
                Color::DarkGray
            } else {
                Color::Gray
            };

            Line::from(Span::styled(line, Style::default().fg(color)))
        })
        .collect::<Vec<_>>();

    frame.render_widget(
        Paragraph::new(lines).block(Block::bordered().title(" Logs ")),
        area,
    );
}
