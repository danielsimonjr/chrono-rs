//! Every ChGnuPlot command against the compiled class (gnuplot-script.sh).
//! The script text must match byte for byte.
use chrono_rs::chrono_postprocess::gnuplot::{GnuPlot, Terminal};
use chrono_rs::color::Color;

fn expected() -> Vec<String> {
    include_str!("gnuplot-script.csv")
        .lines()
        .enumerate()
        .map(|(i, row)| {
            let (number, hex) = row.split_once(',').unwrap();
            assert_eq!(number.parse::<usize>().unwrap(), i);
            let bytes: Vec<u8> = (0..hex.len())
                .step_by(2)
                .map(|k| u8::from_str_radix(&hex[k..k + 2], 16).unwrap())
                .collect();
            String::from_utf8(bytes).unwrap()
        })
        .collect()
}

/// `Plot(ChFunction, der_order, xmin, xmax, dx)` of ChFunctionPoly 1 - 2x + x²/2.
fn poly(der: u32) -> impl Fn(f64) -> f64 {
    move |x| match der {
        0 => 1. - 2. * x + 0.5 * x * x,
        1 => -2. + x,
        2 => 1.,
        _ => 0.,
    }
}

/// The command sequence of gnuplot-script.sh.
fn script(quirks: bool) -> String {
    let mut g = GnuPlot::new(Terminal::Wxt);
    g.set_compiled_quirks(quirks);
    let lines = " with lines ";
    let points = " with points ";
    g.command("set samples 50").unwrap();
    g.command("set key left").unwrap();
    g.command("set border 3").unwrap();
    g.set_color_sequence(0).unwrap();
    g.set_color_sequence(1).unwrap();
    g.set_title("All commands").unwrap();
    g.set_label_x("t [s]").unwrap();
    g.set_label_y("y [m]").unwrap();
    g.set_label_y2("v [m/s]").unwrap();
    g.set_label_z("z").unwrap();
    g.set_legend("bottom right box opaque").unwrap();
    g.hide_legend().unwrap();
    g.set_grid(false, 2.5, Color::new(0.25, 1., 0.)).unwrap();
    g.set_grid(true, 1., Color::new(0., 0., 0.)).unwrap();
    g.set_range("x", -1.5, 2.25, false, false).unwrap();
    g.set_range("y", -0.0, 1e20, true, false).unwrap();
    g.set_range("y2", 0.125, -3., false, true).unwrap();
    g.set_range("z", 0., 0., true, true).unwrap();
    g.set_aspect_ratio(-1.).unwrap();
    g.set_aspect_ratio(0.6180339887).unwrap();
    g.set_axes_square(true).unwrap();
    g.set_axes_square(false).unwrap();
    g.set_axes_equal().unwrap();
    g.set_output_window_title("Window").unwrap();
    g.set_canvas_size(800, 600).unwrap();
    g.plot(
        &[-0.0, 1e-7, 123456.7890125],
        &[-2.5e-7, 5e-7, -1.],
        "vector",
        points,
    )
    .unwrap();
    g.plot_file("data.dat", 1, 3, "file", points).unwrap();
    g.plot_lines(&[1., 2.], &[3., 4.], "").unwrap();
    g.replot().unwrap();
    g.output_window(1, false).unwrap();
    // Columns 2 and 0 of the matrix [1 2 3; 4 5 6].
    g.plot_lines(&[3., 6.], &[1., 4.], "matrix").unwrap();
    g.output_window(2, true).unwrap();
    // ChFunctionInterp keeps its points sorted by x.
    g.plot(
        &[-1., 0.5, 3.],
        &[0.25, 2., -4.],
        "table",
        " with linespoints ",
    )
    .unwrap();
    g.output_png("a.png", 640, 480).unwrap();
    g.plot_function(poly(0), (0., 1.), 0.1, "poly", lines)
        .unwrap();
    g.plot_function(poly(1), (-0.5, 0.25), 0.25, "der1", lines)
        .unwrap();
    g.plot_function(poly(2), (0., 0.3), 0.1, "der2", lines)
        .unwrap();
    g.plot_function(poly(5), (0., 0.2), 0.1, "der5", lines)
        .unwrap();
    g.plot_function(poly(0), (1., 1.), 0.5, "empty", lines)
        .unwrap();
    g.output_pdf("b.pdf").unwrap();
    g.output_eps("c.eps", 5., 2.5, false).unwrap();
    g.output_eps("d.eps", 4., 3., true).unwrap();
    g.output_custom_terminal("e.svg", "set terminal svg size 350,262\n")
        .unwrap();
    g.output_png("f.png", 400, 300).unwrap();
    g.start_subplot(2, 2, 0).unwrap();
    g.plot_lines(&[0.], &[0.], "s0").unwrap();
    g.start_subplot(2, 2, 1).unwrap();
    g.plot_lines(&[1.], &[1.], "s1").unwrap();
    g.plot_lines(&[1.], &[2.], "s1b").unwrap();
    g.start_subplot(2, 2, 2).unwrap();
    // The C++ ignores an index behind the current one or out of range.
    assert!(g.start_subplot(2, 2, 1).is_none());
    assert!(g.start_subplot(2, 2, 4).is_none());
    g.plot_lines(&[2.], &[2.], "s2").unwrap();
    g.start_subplot(2, 2, 3).unwrap();
    g.plot_lines(&[3.], &[3.], "s3").unwrap();
    g.end_subplot().unwrap();
    g.end_subplot().unwrap();
    g.set_color_sequence(2).unwrap();
    g.set_color_sequence(3).unwrap();
    // Plot 11 of subplot 1 and plot 1 of subplot 11: both $x111 in C++.
    g.start_subplot(4, 3, 0).unwrap();
    g.start_subplot(4, 3, 1).unwrap();
    for k in 0..12 {
        g.plot_lines(&[f64::from(k)], &[1.], &format!("p{k}"))
            .unwrap();
    }
    for k in 2..=11 {
        g.start_subplot(4, 3, k).unwrap();
    }
    g.plot_lines(&[0.], &[9.], "q0").unwrap();
    g.plot_lines(&[1.], &[9.], "q1").unwrap();
    g.end_subplot().unwrap();
    g.finish().unwrap()
}

/// The expected default script: the seventh Matlab linetype, and the data
/// blocks with a two-digit name get an underscore between the subplot and
/// the plot index.
fn expected_default() -> Vec<String> {
    let mut expected = expected();
    let at = expected
        .iter()
        .position(|l| l == "set linetype 6 lc rgb '#a2142f'")
        .unwrap();
    expected[at] = "set linetype 7 lc rgb '#a2142f'".into();
    // Subplot 1 ends with the plot line of p11; subplot 11 follows it.
    let start = expected
        .iter()
        .position(|l| l == "set multiplot layout 4,3")
        .unwrap();
    let split = expected
        .iter()
        .position(|l| l.contains("title 'p11'"))
        .unwrap();
    for (i, line) in expected.iter_mut().enumerate().skip(start) {
        let names = if i <= split {
            [("$x110", "$x1_10"), ("$x111", "$x1_11")]
        } else {
            [("$x110", "$x11_0"), ("$x111", "$x11_1")]
        };
        for (from, to) in names {
            *line = line.replace(from, to);
        }
    }
    expected
}

#[test]
fn compiled_quirks_match_the_compiled_script() {
    let expected = expected();
    assert_eq!(expected.len(), 232);
    let text = script(true);
    let lines: Vec<&str> = text.split('\n').collect();
    assert_eq!(lines.len(), expected.len());
    for (i, (a, b)) in lines.iter().zip(&expected).enumerate() {
        assert_eq!(a, b, "line {i}");
    }
}

#[test]
fn default_sets_the_seventh_matlab_linetype_and_unique_block_names() {
    // ChGnuPlot.h:128 writes linetype 6 for dark red, the seventh colour, and
    // ChGnuPlot.h:145, :449 name a data block $x<idx><i>.
    let text = script(false);
    assert_eq!(text.split('\n').collect::<Vec<_>>(), expected_default());
}

/// Within the 4 x 3 layout the compiled script defines $x110 and $x111
/// twice: once in subplot 1 and once in subplot 11. The default names are
/// unique there. (Blocks of different flushes outside one layout reuse
/// names in both, as the C++ does.)
#[test]
fn compiled_block_names_collide_and_default_names_do_not() {
    let blocks = |lines: &[String]| {
        let start = lines
            .iter()
            .position(|l| l == "set multiplot layout 4,3")
            .unwrap();
        let mut names: Vec<String> = lines[start..]
            .iter()
            .filter_map(|l| l.strip_suffix(" << EOD").map(str::to_owned))
            .collect();
        let all = names.len();
        names.sort();
        names.dedup();
        all - names.len()
    };
    assert_eq!(blocks(&expected()), 2);
    assert_eq!(blocks(&expected_default()), 0);
}

#[test]
fn rejected_commands_keep_the_script() {
    let mut g = GnuPlot::new(Terminal::Qt);
    g.set_label_y2("v").unwrap();
    let before = g.clone().finish().unwrap();
    assert!(g.command("a\0b").is_none());
    for text in ["a\nb", "a\rb", "\u{7}"] {
        assert!(g.set_label_x(text).is_none());
        assert!(g.set_label_y(text).is_none());
        assert!(g.set_label_y2(text).is_none());
        assert!(g.set_label_z(text).is_none());
        assert!(g.set_legend(text).is_none());
        assert!(g.set_output_window_title(text).is_none());
        assert!(g.plot_file(text, 1, 2, "t", "").is_none());
        assert!(g.plot_file("f", 1, 2, text, "").is_none());
        assert!(g.plot_file("f", 1, 2, "t", text).is_none());
    }
    assert!(g.set_range("w", 0., 1., false, false).is_none());
    assert!(g.set_range("x", f64::NAN, 1., false, false).is_none());
    assert!(g.set_aspect_ratio(f64::INFINITY).is_none());
    assert_eq!(g.clone().finish().unwrap(), before);
    // The flushing outputs reject a bad name before they write.
    for bad in [
        g.output_png("a\nb", 1, 1),
        g.output_pdf("a\nb"),
        g.output_eps("a\nb", 1., 1., true),
        g.output_eps("e", f64::NAN, 1., true),
        g.output_custom_terminal("a\nb", "set terminal svg\n"),
    ] {
        assert!(bad.is_none());
    }
    assert_eq!(g.clone().finish().unwrap(), before);
    // The Qt terminal names of the Apple build.
    g.set_output_window_title("w").unwrap();
    g.output_window(3, false).unwrap();
    let text = g.finish().unwrap();
    assert!(text.contains("set term qt title 'w'\n\n# Figure 3\nset terminal qt 3\n"));
}

/// A quote in a title, a label or a file name stays inside its gnuplot
/// string: a single quote is doubled in '...' and a double quote or a
/// backslash is escaped in "...", so no text can end the string and start a
/// command (`;` separates gnuplot commands on one line).
#[test]
fn quotes_cannot_end_a_string() {
    let mut g = GnuPlot::new(Terminal::Wxt);
    let attack = "a' ; system('touch x') ; '";
    g.set_title(attack).unwrap();
    g.set_label_x(attack).unwrap();
    g.set_output_window_title(attack).unwrap();
    g.plot_lines(&[1.], &[2.], attack).unwrap();
    g.plot_file("d\\\" ; system(\"y\") ; \"", 1, 2, "t\\", " with points ")
        .unwrap();
    g.output_png("o'k.png", 10, 10).unwrap();
    let text = g.finish().unwrap();
    let doubled = "a'' ; system(''touch x'') ; ''";
    assert!(text.contains(&format!("set title '{doubled}'\n")));
    assert!(text.contains(&format!("set xlabel '{doubled}'\n")));
    assert!(text.contains(&format!("set term wxt title '{doubled}'\n")));
    assert!(text.contains(&format!("title '{doubled}' ")));
    assert!(text.contains(r#" "d\\\" ; system(\"y\") ; \"" using 1:2  with points  title "t\\" "#));
    assert!(text.contains("set output 'o''k.png'\n"));
    // Every quoted string of every line closes on the same line.
    for line in text.lines().filter(|l| !l.starts_with('#')) {
        let (mut quote, mut chars) = (None, line.chars().peekable());
        while let Some(c) = chars.next() {
            match (quote, c) {
                (None, '\'' | '"') => quote = Some(c),
                (Some('\''), '\'') if chars.peek() == Some(&'\'') => {
                    chars.next();
                }
                (Some('"'), '\\') => {
                    chars.next();
                }
                (Some(q), c) if c == q => quote = None,
                _ => {}
            }
        }
        assert_eq!(quote, None, "{line}");
    }
}

/// Gnuplot runs a backquoted shell command inside a double-quoted string
/// (command-line substitution); only single quotes stop it. A file name or a
/// title of `plot_file` with a backquote is refused with the state unchanged.
#[test]
fn backquotes_are_refused_in_double_quoted_strings() {
    let mut g = GnuPlot::new(Terminal::Wxt);
    let before = g.clone().finish().unwrap();
    assert!(g.plot_file("`touch x`.dat", 1, 2, "t", "").is_none());
    assert!(g.plot_file("d.dat", 1, 2, "`touch x`", "").is_none());
    assert_eq!(g.clone().finish().unwrap(), before);
    // A single-quoted string keeps a backquote as text.
    g.set_title("`x`").unwrap();
    assert!(g.finish().unwrap().contains("set title '`x`'\n"));
}

/// gnuplot-run.csv: (file, gnuplot arguments, script) of each scene of gnuplot-run.sh.
fn runs() -> Vec<[String; 3]> {
    let mut out: Vec<[Vec<String>; 3]> = Vec::new();
    for row in include_str!("gnuplot-run.csv").lines() {
        let f: Vec<&str> = row.split(',').collect();
        let (scene, part): (usize, usize) = (f[0].parse().unwrap(), f[1].parse().unwrap());
        if out.len() <= scene {
            out.push(Default::default());
        }
        let bytes: Vec<u8> = (0..f[3].len())
            .step_by(2)
            .map(|k| u8::from_str_radix(&f[3][k..k + 2], 16).unwrap())
            .collect();
        assert_eq!(f[2].parse::<usize>().unwrap(), out[scene][part].len());
        out[scene][part].push(String::from_utf8(bytes).unwrap());
    }
    out.into_iter()
        .map(|parts| parts.map(|lines| lines.join("\n")))
        .collect()
}

/// The arguments that a POSIX shell passes to gnuplot for the command of ExecuteGnuplot.
fn shell_arguments(command: &str) -> String {
    let rest = command
        .strip_prefix("gnuplot \"")
        .unwrap()
        .strip_suffix(" &")
        .unwrap();
    let (file, flags) = rest.split_once('"').unwrap();
    format!("{file}{flags}")
}

/// The destructor of ChGnuPlot (FlushPlots, ExecuteGnuplot) against the compiled class run
/// with a stand-in gnuplot: file name, arguments (SetPersist) and script.
#[test]
fn destructor_run_equals_cpp() {
    let expected = runs();
    assert_eq!(expected.len(), 3);
    let mut first = GnuPlot::new(Terminal::Wxt);
    first.set_title("first").unwrap();
    first
        .plot(&[0., 1.5], &[2., -3.25], "a", " with lines")
        .unwrap();
    first.flush().unwrap();
    first.command("set grid").unwrap();
    first.plot_lines(&[4.], &[5.], "b").unwrap();
    assert!(first.persist());
    let mut second = GnuPlot::with_file(Terminal::Wxt, "run plot.gpl").unwrap();
    second.set_persist(false);
    assert!(!second.persist());
    second.output_png("out.png", 320, 200).unwrap();
    second.plot_lines(&[1., 2.], &[3., 4.], "c").unwrap();
    let mut third = GnuPlot::new(Terminal::Wxt);
    third.set_persist(false);
    third.set_persist(true);
    for (plot, [file, args, script]) in [first, second, third].into_iter().zip(&expected) {
        assert_eq!(plot.file(), file);
        let run = plot.finish_run().unwrap();
        assert_eq!(&run.file, file);
        assert_eq!(&shell_arguments(&run.command), args);
        assert_eq!(&run.script, script);
        let windows = run.windows_command.strip_prefix("start /b ").unwrap();
        assert_eq!(windows, run.command.strip_suffix(" &").unwrap());
    }
    // The program form gives the same runs.
    let program =
        "file\trun plot.gpl\npersist\t0\npng\tout.png\t320\t200\nplot\tc\t with lines \t1 2\t3 4\n";
    let text = chrono_rs::chrono_postprocess::gnuplot::run_from_program(program).unwrap();
    let [file, args, script] = &expected[1];
    let mut lines = text.splitn(4, '\n');
    assert_eq!(lines.next().unwrap(), file);
    assert_eq!(&shell_arguments(lines.next().unwrap()), args);
    lines.next();
    assert_eq!(lines.next().unwrap(), script);
}

/// FlushPlots writes the pending data blocks and plot lines once; ExecuteGnuplot alone
/// does not flush.
#[test]
fn flush_and_execute() {
    let mut plot = GnuPlot::new(Terminal::Wxt);
    plot.plot_lines(&[1.], &[2.], "p").unwrap();
    let before = plot.execute();
    assert!(!before.script.contains("EOD"));
    plot.flush().unwrap();
    let after = plot.execute();
    assert_eq!(after.script.matches("\nEOD\n").count(), 1);
    plot.flush().unwrap();
    assert_eq!(plot.execute().script.matches("\nEOD\n").count(), 1);
    assert_eq!(after.command, "gnuplot \"__tmp_gnuplot.gpl\" -persist &");
    plot.set_persist(false);
    assert_eq!(plot.execute().command, "gnuplot \"__tmp_gnuplot.gpl\" &");
    for bad in ["", "a\"b", "a\nb", "a\0b"] {
        assert!(GnuPlot::with_file(Terminal::Wxt, bad).is_none(), "{bad:?}");
    }
    let run = |p: &str| chrono_rs::chrono_postprocess::gnuplot::run_from_program(p);
    assert!(run("persist\t2\n").is_none());
    assert!(run("legend\tleft\nfile\tlate.gpl\n").is_none());
    assert!(run("file\ta\"b\n").is_none());
}

/// The Unix command puts the file name inside double quotes, where the shell still
/// expands `$` and backquotes: a name with either would run a command, so it is refused.
/// A name with spaces, a backslash or a single quote stays inside the quotes.
#[test]
fn file_names_that_the_shell_expands_are_refused() {
    for bad in ["$(touch x).gpl", "a$HOME.gpl", "`touch x`.gpl"] {
        assert!(GnuPlot::with_file(Terminal::Wxt, bad).is_none(), "{bad:?}");
        let program = format!("file\t{bad}\n");
        assert!(chrono_rs::chrono_postprocess::gnuplot::run_from_program(&program).is_none());
    }
    for good in ["run plot.gpl", "dir\\plot.gpl", "it's.gpl"] {
        let plot = GnuPlot::with_file(Terminal::Wxt, good).unwrap();
        assert_eq!(
            plot.execute().command,
            format!("gnuplot \"{good}\" -persist &")
        );
    }
}
