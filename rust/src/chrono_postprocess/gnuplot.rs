// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChGnuPlot: the gnuplot script that the C++ class writes, as text.
//!
//! The C++ class writes the script and starts `gnuplot` when it is destroyed. [GnuPlot]
//! builds the same script, with the same data blocks and plot lines, and [GnuPlot::finish]
//! returns it. [GnuPlot::finish_run] gives what the destructor does: the file name, the
//! flushed script that it writes there and the shell command that it starts
//! ([GnuPlotRun]); the caller writes the file and runs the command. Numbers print like
//! `std::to_string(double)`, with six decimals.
//!
//! Gnuplot scripts can run shell commands, so text arguments (titles, labels, settings, file
//! names) reject control characters, and a title, label or file name stays inside its
//! quoted gnuplot string: a single quote is doubled in `'...'`, a double quote or a
//! backslash is escaped with a backslash in `"..."`, and a backquote, which runs a shell
//! command inside double quotes, is refused there. The C++ class writes these texts
//! raw, so a quote there ends the string and the rest of the line runs as commands.
//! [GnuPlot::command], the plot settings and the legend settings are gnuplot syntax and
//! are written raw: they are the caller's responsibility. Colors must lie in [0, 1].
//!
//! Differences from the C++ class:
//! - `SetColorSequence(2)` writes `set linetype 6` twice and never sets linetype 7, although
//!   the seventh color (dark red) is listed (ChGnuPlot.h:128). The Rust class sets linetype 7;
//!   [GnuPlot::set_compiled_quirks] writes 6 twice as the C++ does.
//! - `StartSubplot` with a skipped index leaves a gap in the plot map, and `FlushPlots` then
//!   throws `std::out_of_range`. The Rust class flushes the subplots in index order.
//! - The data block of plot `i` of subplot `idx` is `$x<idx><i>` (ChGnuPlot.h:145, :449),
//!   so plot 11 of subplot 1 and plot 1 of subplot 11 are both `$x111`, and a later block
//!   replaces the data of an earlier plot that gnuplot draws again (a resized window
//!   redraws a multiplot). The Rust class writes `$x<idx>_<i>` when either index has two
//!   digits or more; [GnuPlot::set_compiled_quirks] writes the C++ names.
//! - `StartSubplot` ignores an index out of range or behind the current one. The Rust method
//!   returns `None` and keeps the state.

use crate::color::Color;
use crate::cxx_text::fixed_point;
use std::collections::BTreeMap;
use std::fmt::Write;

/// Terminal name of `set terminal`: `wxt`, or `qt` on Apple platforms.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Terminal {
    #[default]
    Wxt,
    Qt,
}

impl Terminal {
    fn name(self) -> &'static str {
        match self {
            Self::Wxt => "wxt",
            Self::Qt => "qt",
        }
    }
}

#[derive(Clone, Debug)]
struct DataPlot {
    data: Vec<[f64; 2]>,
    command: String,
}

/// What `ExecuteGnuplot` does: write `script` to `file` and run `command` in a shell
/// (`windows_command` on Windows), both without waiting for gnuplot.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GnuPlotRun {
    pub file: String,
    pub script: String,
    pub command: String,
    pub windows_command: String,
}

#[derive(Clone, Debug)]
pub struct GnuPlot {
    /// The file of the constructor argument, `__tmp_gnuplot.gpl` by default.
    file: String,
    /// `SetPersist`, default true.
    persist: bool,
    script: String,
    plots: BTreeMap<usize, Vec<DataPlot>>,
    subplots: bool,
    current: usize,
    terminal: Terminal,
    compiled_quirks: bool,
}

const DEFAULT_SETTINGS: &str = " with lines ";

fn plain(text: &str) -> Option<&str> {
    text.chars().all(|c| !c.is_control()).then_some(text)
}

/// TEXT for a single-quoted gnuplot string: a quote is doubled.
fn single(text: &str) -> Option<String> {
    Some(plain(text)?.replace('\'', "''"))
}

/// TEXT for a double-quoted gnuplot string: a backslash or a quote is escaped.
/// A backquote is refused: gnuplot substitutes a backquoted shell command
/// inside double quotes, and no escape stops it.
fn double(text: &str) -> Option<String> {
    (!text.contains('`')).then_some(())?;
    Some(plain(text)?.replace('\\', "\\\\").replace('"', "\\\""))
}

fn real(value: f64) -> Option<String> {
    value.is_finite().then(|| fixed_point(value, 6))
}

fn hex(color: Color) -> Option<String> {
    let channel = |v: f32| {
        (0.0..=1.0)
            .contains(&v)
            .then(|| format!("{:02x}", (v * 255.0) as i32))
    };
    Some(format!(
        "rgb '#{}{}{}'",
        channel(color.r)?,
        channel(color.g)?,
        channel(color.b)?
    ))
}

/// The data block of plot `i` of subplot `index`: `$x<index><i>` as in C++ when both
/// indices have one digit (or under `compiled_quirks`), else `$x<index>_<i>`, so that no
/// two blocks share a name.
fn block_name(index: usize, i: usize, compiled_quirks: bool) -> String {
    if compiled_quirks || (index < 10 && i < 10) {
        format!("$x{index}{i}")
    } else {
        format!("$x{index}_{i}")
    }
}

impl GnuPlot {
    /// Largest script, in bytes.
    pub const MAX_BYTES: usize = 16 * 1024 * 1024;
    /// Most points in one plot.
    pub const MAX_POINTS: usize = 1 << 20;

    pub fn new(terminal: Terminal) -> Self {
        let mut script = String::new();
        for line in [
            "# ------------------------------------------------------------------------------",
            "# Autogenerated .gpl script that may be executed by gnuplot.exe",
            "# Created by the ChGnuPlot class of the Chrono library",
            "# ------------------------------------------------------------------------------",
        ] {
            script.push_str(line);
            script.push('\n');
        }
        script.push('\n');
        Self {
            file: "__tmp_gnuplot.gpl".into(),
            persist: true,
            script,
            plots: BTreeMap::from([(0, Vec::new())]),
            subplots: false,
            current: 0,
            terminal,
            compiled_quirks: false,
        }
    }

    /// `ChGnuPlot(filename)`: the script goes to `filename`. Rejects a name with a control
    /// character or a double quote, which would end the quoted name of the shell command,
    /// and a name with `$` or a backquote, which the shell expands inside double quotes
    /// (the C++ class writes the name raw into the command).
    pub fn with_file(terminal: Terminal, filename: &str) -> Option<Self> {
        if filename.is_empty()
            || filename
                .chars()
                .any(|c| c.is_control() || matches!(c, '"' | '$' | '`'))
        {
            return None;
        }
        let mut plot = Self::new(terminal);
        plot.file = filename.into();
        Some(plot)
    }

    /// The script file name.
    pub fn file(&self) -> &str {
        &self.file
    }

    /// `SetPersist`: keep the gnuplot window open after the plot (`-persist`).
    pub fn set_persist(&mut self, state: bool) {
        self.persist = state;
    }

    /// The setting of `SetPersist`.
    pub fn persist(&self) -> bool {
        self.persist
    }

    /// `ExecuteGnuplot(script)` with the script as it stands (without a flush): the file,
    /// its text and the commands that the C++ class passes to `system`.
    pub fn execute(&self) -> GnuPlotRun {
        let persist = if self.persist { " -persist" } else { "" };
        GnuPlotRun {
            file: self.file.clone(),
            script: self.script.clone(),
            command: format!("gnuplot \"{}\"{persist} &", self.file),
            windows_command: format!("start /b gnuplot \"{}\"{persist}", self.file),
        }
    }

    /// The destructor: `FlushPlots`, then `ExecuteGnuplot`.
    pub fn finish_run(mut self) -> Option<GnuPlotRun> {
        self.flush()?;
        Some(self.execute())
    }

    fn add(&mut self, text: &str) -> Option<()> {
        (self.script.len() + text.len() <= Self::MAX_BYTES).then(|| self.script.push_str(text))
    }

    /// Write the linetype numbers of the compiled `SetColorSequence(2)`, which sets linetype 6
    /// twice and linetype 7 never, and the data block names `$x<idx><i>` of the C++, which
    /// can collide.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// `SetCommand`: a raw gnuplot command. The text must come from a trusted source.
    pub fn command(&mut self, command: &str) -> Option<()> {
        (!command.contains('\0')).then_some(())?;
        self.add(&format!("{command}\n"))
    }

    /// `SetColorSequence`: 0 gnuplot-like, 1 Matplotlib, 2 Matlab. Other values only flush.
    pub fn set_color_sequence(&mut self, sequence: u32) -> Option<()> {
        let colors: &[&str] = match sequence {
            0 => &[
                "dark-violet",
                "sea-green",
                "cyan",
                "goldenrod",
                "dark-red",
                "blue",
                "dark-orange",
                "black",
            ],
            1 => &[
                "#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2",
                "#7f7f7f", "#bcbd22", "#17becf",
            ],
            2 => &[
                "#0072bd", "#d95319", "#edb120", "#7e2f8e", "#77ac30", "#4dbeee", "#a2142f",
            ],
            _ => &[],
        };
        let mut text = String::new();
        for (i, color) in colors.iter().enumerate() {
            let number = if self.compiled_quirks && sequence == 2 && i == 6 {
                6
            } else {
                i + 1
            };
            writeln!(text, "set linetype {number} lc rgb '{color}'").ok()?;
        }
        self.write_flush(&text, "")
    }

    fn series(&mut self, data: Vec<[f64; 2]>, title: &str, settings: &str) -> Option<()> {
        let title = single(title)?;
        plain(settings)?;
        (data.len() <= Self::MAX_POINTS && data.iter().flatten().all(|v| v.is_finite()))
            .then_some(())?;
        let current = self.current;
        let quirks = self.compiled_quirks;
        let plots = self.plots.entry(current).or_default();
        let command = format!(
            "{} using 1:2 {settings} title '{title}' ",
            block_name(current, plots.len(), quirks)
        );
        plots.push(DataPlot { data, command });
        Some(())
    }

    /// `Plot(x, y, title, settings)`: the vectors must have equal length.
    pub fn plot(&mut self, x: &[f64], y: &[f64], title: &str, settings: &str) -> Option<()> {
        (x.len() == y.len()).then_some(())?;
        self.series(
            x.iter().zip(y).map(|(&a, &b)| [a, b]).collect(),
            title,
            settings,
        )
    }

    /// `Plot(x, y, title)` with the default settings ` with lines `.
    pub fn plot_lines(&mut self, x: &[f64], y: &[f64], title: &str) -> Option<()> {
        self.plot(x, y, title, DEFAULT_SETTINGS)
    }

    /// `Plot(function, xmin, xmax, dx, ...)`: `floor((xmax - xmin) / dx)` samples, with the
    /// abscissa accumulated by repeated addition of `dx`, as in C++.
    pub fn plot_function(
        &mut self,
        f: impl Fn(f64) -> f64,
        range: (f64, f64),
        dx: f64,
        title: &str,
        settings: &str,
    ) -> Option<()> {
        let (min, max) = range;
        let count = ((max - min) / dx).floor();
        (count.is_finite() && (0.0..=Self::MAX_POINTS as f64).contains(&count)).then_some(())?;
        let mut data = Vec::with_capacity(count as usize);
        let mut x = min;
        for _ in 0..count as usize {
            data.push([x, f(x)]);
            x += dx;
        }
        self.series(data, title, settings)
    }

    /// `Plot(datfile, colX, colY, title, settings)`: a plot of columns of an existing file.
    pub fn plot_file(
        &mut self,
        file: &str,
        column_x: u32,
        column_y: u32,
        title: &str,
        settings: &str,
    ) -> Option<()> {
        let (file, title) = (double(file)?, double(title)?);
        plain(settings)?;
        let command =
            format!(" \"{file}\" using {column_x}:{column_y} {settings} title \"{title}\" ");
        self.plots.entry(self.current).or_default().push(DataPlot {
            data: Vec::new(),
            command,
        });
        Some(())
    }

    /// `StartSubplot(rows, cols, idx)`. The index must be in range and not behind the
    /// current one.
    pub fn start_subplot(&mut self, rows: usize, cols: usize, index: usize) -> Option<()> {
        let count = rows.checked_mul(cols)?;
        (index < count && index >= self.current && count <= 1024).then_some(())?;
        if index == 0 {
            self.write_flush("", &format!("set multiplot layout {rows},{cols}\n"))?;
            self.subplots = true;
        } else {
            self.flush()?;
            self.plots.insert(index, Vec::new());
        }
        self.current = index;
        Some(())
    }

    pub fn end_subplot(&mut self) -> Option<()> {
        if !self.subplots {
            return Some(());
        }
        self.write_flush("", "unset multiplot\n\n")?;
        self.subplots = false;
        self.current = 0;
        Some(())
    }

    fn label(&mut self, keyword: &str, text: &str) -> Option<()> {
        self.add(&format!("set {keyword} '{}'\n", single(text)?))
    }

    pub fn set_title(&mut self, text: &str) -> Option<()> {
        self.label("title", text)
    }

    pub fn set_label_x(&mut self, text: &str) -> Option<()> {
        self.label("xlabel", text)
    }

    pub fn set_label_y(&mut self, text: &str) -> Option<()> {
        self.label("ylabel", text)
    }

    pub fn set_label_y2(&mut self, text: &str) -> Option<()> {
        self.label("y2label", text)
    }

    pub fn set_label_z(&mut self, text: &str) -> Option<()> {
        self.label("zlabel", text)
    }

    pub fn set_legend(&mut self, settings: &str) -> Option<()> {
        self.add(&format!(" set key {}\n", plain(settings)?))
    }

    pub fn hide_legend(&mut self) -> Option<()> {
        self.add(" unset key\n")
    }

    pub fn set_grid(&mut self, dashed: bool, line_width: f64, color: Color) -> Option<()> {
        let text = format!(
            "set grid {}lw {} lc {}\n",
            if dashed { "lt 0 " } else { "lt 1 " },
            real(line_width)?,
            hex(color)?
        );
        self.add(&text)
    }

    /// `SetRangeX` and its Y, Y2 and Z variants: `axis` is `x`, `y`, `y2` or `z`. A bound
    /// that is automatic prints as `*`.
    pub fn set_range(
        &mut self,
        axis: &str,
        min: f64,
        max: f64,
        auto_min: bool,
        auto_max: bool,
    ) -> Option<()> {
        matches!(axis, "x" | "y" | "y2" | "z").then_some(())?;
        let bound = |v: f64, auto: bool| if auto { Some("*".to_owned()) } else { real(v) };
        let text = format!(
            "set {axis}range [{}:{}] \n",
            bound(min, auto_min)?,
            bound(max, auto_max)?
        );
        self.add(&text)
    }

    pub fn set_aspect_ratio(&mut self, ratio: f64) -> Option<()> {
        self.add(&format!(" set size ratio {}\n", real(ratio)?))
    }

    pub fn set_axes_square(&mut self, square: bool) -> Option<()> {
        self.add(if square {
            " set size square \n"
        } else {
            " set size nosquare \n"
        })
    }

    pub fn set_axes_equal(&mut self) -> Option<()> {
        self.add(" set view equal xy \n")
    }

    pub fn set_output_window_title(&mut self, text: &str) -> Option<()> {
        self.add(&format!(
            "set term {} title '{}'\n",
            self.terminal.name(),
            single(text)?
        ))
    }

    pub fn set_canvas_size(&mut self, width: u32, height: u32) -> Option<()> {
        self.add(&format!(
            "set term {} size {width},{height}\n",
            self.terminal.name()
        ))
    }

    pub fn replot(&mut self) -> Option<()> {
        self.add("replot \n")
    }

    /// `OutputWindow`: flush, then select the figure window. `reset_text` clears the labels.
    pub fn output_window(&mut self, window: u32, reset_text: bool) -> Option<()> {
        let mut text = format!(
            "# Figure {window}\nset terminal {} {window}\n",
            self.terminal.name()
        );
        if reset_text {
            for keyword in ["xlabel", "ylabel", "y2label", "zlabel", "title"] {
                writeln!(text, "set {keyword} ''").ok()?;
            }
        }
        self.write_flush("", &text)
    }

    pub fn output_png(&mut self, file: &str, width: u32, height: u32) -> Option<()> {
        self.write_flush(
            "",
            &format!(
                "set terminal png size {width},{height}\nset output '{}'\n",
                single(file)?
            ),
        )
    }

    pub fn output_pdf(&mut self, file: &str) -> Option<()> {
        self.write_flush(
            "",
            &format!("set terminal pdf\nset output '{}'\n", single(file)?),
        )
    }

    pub fn output_eps(
        &mut self,
        file: &str,
        width_in: f64,
        height_in: f64,
        color: bool,
    ) -> Option<()> {
        self.write_flush(
            "",
            &format!(
                "set terminal postscript eps {} size {},{}\nset output '{}'\n",
                if color { " color " } else { "" },
                real(width_in)?,
                real(height_in)?,
                single(file)?
            ),
        )
    }

    /// `OutputCustomTerminal`: the terminal setting is a raw gnuplot command.
    pub fn output_custom_terminal(&mut self, file: &str, terminal_setting: &str) -> Option<()> {
        (!terminal_setting.contains('\0')).then_some(())?;
        let text = format!("{terminal_setting}set output '{}'\n", single(file)?);
        self.write_flush("", &text)
    }

    /// `FlushPlots`: write the data blocks and the `plot` command of every subplot.
    pub fn flush(&mut self) -> Option<()> {
        self.write_flush("", "")
    }

    /// Write BEFORE, the flushed plots and AFTER as one change: a script above
    /// [GnuPlot::MAX_BYTES] keeps the script and the plots as they were.
    fn write_flush(&mut self, before: &str, after: &str) -> Option<()> {
        let mut out = String::from(before);
        for (index, plots) in &self.plots {
            for (i, plot) in plots.iter().enumerate() {
                if plot.data.is_empty() {
                    continue;
                }
                writeln!(
                    out,
                    "{} << EOD",
                    block_name(*index, i, self.compiled_quirks)
                )
                .ok()?;
                for [x, y] in &plot.data {
                    writeln!(out, "{} {} ", real(*x)?, real(*y)?).ok()?;
                }
                out.push_str("EOD\n");
            }
            if !plots.is_empty() {
                out.push_str("plot ");
            }
            for (i, plot) in plots.iter().enumerate() {
                if i > 0 {
                    out.push_str(" ,\\\n     ");
                }
                out.push_str(&plot.command);
            }
        }
        out.push('\n');
        out.push_str(after);
        self.add(&out)?;
        self.plots.values_mut().for_each(Vec::clear);
        Some(())
    }

    /// Flush and return the script, as the C++ destructor writes it.
    pub fn finish(mut self) -> Option<String> {
        self.flush()?;
        Some(self.script)
    }
}

/// Most lines of a program of [script_from_program].
pub const MAX_PROGRAM_LINES: usize = 100_000;

/// Build a script from a line program, for hosts that cannot hold a [GnuPlot] value, such
/// as the Wasm module. A line is an operation and its arguments, separated by tabs:
/// `terminal wxt|qt`, `compiled_quirks 0|1`, `command text`, `color_sequence n`, `title|xlabel|ylabel|y2label|zlabel text`,
/// `legend settings`, `hide_legend`, `grid dashed width r g b`, `range axis min max auto_min auto_max`,
/// `aspect ratio`, `square 0|1`, `equal`, `window_title text`, `canvas w h`, `replot`,
/// `output_window n reset`, `png file w h`, `pdf file`, `eps file w h color`,
/// `custom file terminal_setting` (a newline is appended to the setting), `subplot rows cols index`, `end_subplot`, `flush`,
/// `plot title settings x_values y_values` (values separated by spaces) and
/// `plot_file file column_x column_y title settings`. Flags are 0 or 1. A program of more than
/// [MAX_PROGRAM_LINES] lines is refused. `file name` (the constructor argument, first line
/// only) and `persist 0|1` set what [run_from_program] returns.
pub fn script_from_program(program: &str) -> Option<String> {
    plot_from_program(program)?.finish()
}

/// As [script_from_program], with what the destructor runs: the file name, the command,
/// the Windows command and the script, as lines in that order (the script last).
pub fn run_from_program(program: &str) -> Option<String> {
    let run = plot_from_program(program)?.finish_run()?;
    Some(format!(
        "{}\n{}\n{}\n{}",
        run.file, run.command, run.windows_command, run.script
    ))
}

fn plot_from_program(program: &str) -> Option<GnuPlot> {
    fn num<T: std::str::FromStr>(s: &str) -> Option<T> {
        s.parse().ok()
    }
    fn flag(s: &str) -> Option<bool> {
        match s {
            "0" => Some(false),
            "1" => Some(true),
            _ => None,
        }
    }
    fn list(s: &str) -> Option<Vec<f64>> {
        s.split_ascii_whitespace().map(num).collect()
    }
    let mut plot = GnuPlot::new(Terminal::Wxt);
    for (count, line) in program.lines().enumerate() {
        if count == MAX_PROGRAM_LINES {
            return None;
        }
        let fields: Vec<&str> = line.split('\t').collect();
        match fields.as_slice() {
            ["file", name] if count == 0 => plot = GnuPlot::with_file(Terminal::Wxt, name)?,
            ["persist", on] => plot.set_persist(flag(on)?),
            ["terminal", "wxt"] => plot.terminal = Terminal::Wxt,
            ["terminal", "qt"] => plot.terminal = Terminal::Qt,
            ["compiled_quirks", on] => plot.set_compiled_quirks(flag(on)?),
            ["command", text] => plot.command(text)?,
            ["color_sequence", n] => plot.set_color_sequence(num(n)?)?,
            ["title", t] => plot.set_title(t)?,
            ["xlabel", t] => plot.set_label_x(t)?,
            ["ylabel", t] => plot.set_label_y(t)?,
            ["y2label", t] => plot.set_label_y2(t)?,
            ["zlabel", t] => plot.set_label_z(t)?,
            ["legend", s] => plot.set_legend(s)?,
            ["hide_legend"] => plot.hide_legend()?,
            ["grid", dashed, w, r, g, b] => plot.set_grid(
                flag(dashed)?,
                num(w)?,
                Color::new(num(r)?, num(g)?, num(b)?),
            )?,
            ["range", axis, lo, hi, a, b] => {
                plot.set_range(axis, num(lo)?, num(hi)?, flag(a)?, flag(b)?)?
            }
            ["aspect", v] => plot.set_aspect_ratio(num(v)?)?,
            ["square", v] => plot.set_axes_square(flag(v)?)?,
            ["equal"] => plot.set_axes_equal()?,
            ["window_title", t] => plot.set_output_window_title(t)?,
            ["canvas", w, h] => plot.set_canvas_size(num(w)?, num(h)?)?,
            ["replot"] => plot.replot()?,
            ["output_window", n, reset] => plot.output_window(num(n)?, flag(reset)?)?,
            ["png", f, w, h] => plot.output_png(f, num(w)?, num(h)?)?,
            ["pdf", f] => plot.output_pdf(f)?,
            ["eps", f, w, h, c] => plot.output_eps(f, num(w)?, num(h)?, flag(c)?)?,
            // A line cannot hold the newline that ends the terminal command.
            ["custom", f, t] => plot.output_custom_terminal(f, &format!("{t}\n"))?,
            ["subplot", r, c, i] => plot.start_subplot(num(r)?, num(c)?, num(i)?)?,
            ["end_subplot"] => plot.end_subplot()?,
            ["flush"] => plot.flush()?,
            ["plot", title, settings, xs, ys] => {
                plot.plot(&list(xs)?, &list(ys)?, title, settings)?
            }
            ["plot_file", f, cx, cy, title, settings] => {
                plot.plot_file(f, num(cx)?, num(cy)?, title, settings)?
            }
            _ => return None,
        }
    }
    Some(plot)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn programs_above_the_line_limit_are_refused() {
        let program = |n: usize| "legend\tleft\n".repeat(n);
        assert!(script_from_program(&program(MAX_PROGRAM_LINES)).is_some());
        assert!(script_from_program(&program(MAX_PROGRAM_LINES + 1)).is_none());
    }

    #[test]
    fn program_builds_the_same_script() {
        let program = "title\tSpeed\nplot\tv\t with lines \t0 0.5\t1 2.25\ngrid\t1\t1\t0.5\t0\t1\n";
        let mut plot = GnuPlot::new(Terminal::Wxt);
        plot.set_title("Speed").unwrap();
        plot.plot_lines(&[0., 0.5], &[1., 2.25], "v").unwrap();
        plot.set_grid(true, 1., Color::new(0.5, 0., 1.)).unwrap();
        assert_eq!(script_from_program(program), plot.finish());
        assert!(script_from_program("bogus\tx\n").is_none());
        assert!(script_from_program("plot\tt\t\t1 x\t2\n").is_none());
    }

    #[test]
    fn script_has_the_cxx_layout() {
        let mut plot = GnuPlot::new(Terminal::Wxt);
        plot.set_title("Speed").unwrap();
        plot.set_label_x("t [s]").unwrap();
        plot.plot_lines(&[0., 0.5], &[1., 2.25], "v").unwrap();
        plot.plot(&[1.], &[3.], "w", " with points ").unwrap();
        plot.set_range("y", 0., 1., false, true).unwrap();
        plot.set_grid(true, 1., Color::new(0.5, 0., 1.)).unwrap();
        let text = plot.finish().unwrap();
        assert!(text.starts_with("# ---"));
        assert!(text.contains("set title 'Speed'\nset xlabel 't [s]'\n"));
        assert!(text.contains(
            "$x00 << EOD\n0.000000 1.000000 \n0.500000 2.250000 \nEOD\n$x01 << EOD\n1.000000 3.000000 \nEOD\n"
        ));
        assert!(text.contains(
            "plot $x00 using 1:2  with lines  title 'v'  ,\\\n     $x01 using 1:2  with points  title 'w' \n"
        ));
        assert!(text.contains("set yrange [0.000000:*] \n"));
        assert!(text.contains("set grid lt 0 lw 1.000000 lc rgb '#7f00ff'\n"));
    }

    #[test]
    fn subplots_flush_in_index_order_and_bad_input_keeps_state() {
        let mut plot = GnuPlot::new(Terminal::Qt);
        plot.start_subplot(1, 3, 0).unwrap();
        plot.plot_lines(&[0.], &[0.], "a").unwrap();
        // Skip index 1: the C++ flush throws here. The Rust flush orders by index.
        plot.start_subplot(1, 3, 2).unwrap();
        plot.plot_lines(&[1.], &[1.], "b").unwrap();
        assert!(plot.start_subplot(1, 3, 1).is_none());
        assert!(plot.start_subplot(1, 3, 3).is_none());
        plot.end_subplot().unwrap();
        plot.set_canvas_size(640, 480).unwrap();
        let text = plot.clone().finish().unwrap();
        assert!(text.contains("set multiplot layout 1,3\n"));
        assert!(text.contains("$x20 << EOD\n"));
        assert!(text.contains("unset multiplot\n\n"));
        assert!(text.contains("set term qt size 640,480\n"));
        // Rejected input leaves the script as it was.
        let before = plot.clone().finish().unwrap();
        assert!(plot.set_title("a\nsystem 'x'").is_none());
        assert!(plot.plot(&[1.], &[1., 2.], "t", "").is_none());
        assert!(plot.plot(&[f64::NAN], &[1.], "t", "").is_none());
        assert!(plot.set_grid(true, 1., Color::new(2., 0., 0.)).is_none());
        assert_eq!(plot.finish().unwrap(), before);
    }

    #[test]
    fn function_samples_use_floor_and_repeated_addition() {
        let mut plot = GnuPlot::new(Terminal::Wxt);
        plot.plot_function(|x| x * x, (0., 1.), 0.25, "sq", " with lines ")
            .unwrap();
        let text = plot.finish().unwrap();
        assert!(text.contains(
            "0.000000 0.000000 \n0.250000 0.062500 \n0.500000 0.250000 \n0.750000 0.562500 \nEOD\n"
        ));
        assert!(!text.contains("1.000000 1.000000"));
        let mut plot = GnuPlot::new(Terminal::Wxt);
        assert!(plot.plot_function(|x| x, (0., 1.), 0., "z", "").is_none());
        assert!(plot.plot_function(|x| x, (0., 1.), -1., "z", "").is_none());
    }
}
