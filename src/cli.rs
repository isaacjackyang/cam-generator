//! Command line of both programs. All commands print JSON.

use crate::agent;
use crate::gui;
use crate::model::{Content, Format};
use crate::params::{CamSpec, Example};
use crate::render::View;
use clap::{CommandFactory, Parser, Subcommand};
use std::io::IsTerminal;
use std::path::PathBuf;
use std::process::ExitCode;

/// Cam generator: GUI, command line and MCP server.
///
/// Run without arguments to open the GUI. All commands print JSON to stdout.
#[derive(Parser)]
#[command(name = "cam-gen", version, about, long_about = None)]
struct Cli {
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Open the graphical user interface (default)
    Gui {
        /// Spec to open: JSON file path or inline JSON
        #[arg(long)]
        spec: Option<String>,
        /// Save a picture of the window to this PNG file, then quit
        #[arg(long)]
        screenshot: Option<PathBuf>,
    },
    /// Print an example spec to start from
    Example {
        #[arg(value_enum)]
        kind: Example,
    },
    /// Print the JSON schema of the spec format
    Schema,
    /// Validate a spec and print the calculated dimensions as JSON (no files)
    Info {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
    },
    /// Print positions, pressure angles and the outline for cam angles in equal steps
    Table {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Step of the cam angle in degrees
        #[arg(long, default_value_t = 10.0)]
        step: f64,
    },
    /// Put the motion of a table (CSV or text file with cam angles and positions) into a spec
    Import {
        /// File with the table
        #[arg(long)]
        motion: PathBuf,
        /// Spec whose motion is replaced: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Parameter file to write (default: print the spec)
        #[arg(long, short)]
        out: Option<PathBuf>,
    },
    /// Generate a STEP, STL, DXF, G-code or CSV file, or a page with charts, values and a drawing, from a spec
    Generate {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Output file (.step/.stp, .stl, .dxf, .nc, .csv, .pdf, .png or .svg)
        #[arg(long, short)]
        out: PathBuf,
        /// Output format (default: from the file extension, else step)
        #[arg(long, value_enum)]
        format: Option<Format>,
        /// STEP and STL: also write the follower
        #[arg(long)]
        follower: bool,
        /// PDF, PNG and SVG: charts and values on the page, separated by commas (default: all)
        #[arg(long, value_enum, value_delimiter = ',')]
        show: Vec<Content>,
        /// STL chord tolerance in mm (default: from the size of the cam)
        #[arg(long)]
        tolerance: Option<f64>,
    },
    /// Draw a shaded preview picture (PNG)
    Render {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Output PNG file
        #[arg(long, short)]
        out: PathBuf,
        /// View direction
        #[arg(long, value_enum, default_value_t)]
        view: View,
        #[arg(long, default_value_t = agent::PICTURE_SIZE.0)]
        width: usize,
        #[arg(long, default_value_t = agent::PICTURE_SIZE.1)]
        height: usize,
        /// Angle by which the cam has turned, in degrees
        #[arg(long, default_value_t = 0.0)]
        angle: f64,
        /// Leave out the follower
        #[arg(long)]
        cam_only: bool,
    },
    /// Run as an MCP (Model Context Protocol) server on stdin/stdout
    Mcp,
}

/// Prints JSON. Into a pipe or file only ASCII is written (`\uXXXX`), because programs such as
/// PowerShell decode it with the legacy code page of the console, which would break the JSON.
fn print_json(v: &serde_json::Value) {
    let mut text = serde_json::to_string_pretty(v).unwrap();
    if !std::io::stdout().is_terminal() {
        let escape = |u: &mut u16| format!("\\u{u:04x}");
        text = text
            .chars()
            .map(|c| if c.is_ascii() { c.to_string() } else { c.encode_utf16(&mut [0; 2]).iter_mut().map(escape).collect() })
            .collect();
    }
    println!("{text}");
}

fn print_result(r: Result<serde_json::Value, String>) -> ExitCode {
    match r {
        Ok(v) => {
            print_json(&v);
            ExitCode::SUCCESS
        }
        Err(e) => {
            print_json(&serde_json::json!({ "ok": false, "error": e }));
            ExitCode::FAILURE
        }
    }
}

fn run_gui(opts: gui::Options) -> ExitCode {
    match gui::run(opts) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("GUI error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Is this first argument for the command line, and not the name of a parameter file?
pub fn is_command(arg: &str) -> bool {
    arg.starts_with('-') || arg == "help" || Cli::command().find_subcommand(arg).is_some()
}

/// Runs the command given in the arguments of the program.
pub fn main() -> ExitCode {
    match Cli::parse().cmd {
        None => run_gui(Default::default()),
        Some(Cmd::Gui { spec, screenshot }) => match spec.map(|s| agent::load_spec(&s)).transpose() {
            Ok(spec) => run_gui(gui::Options { spec, screenshot }),
            Err(e) => print_result(Err(e)),
        },
        Some(Cmd::Example { kind }) => print_result(Ok(serde_json::json!(kind.spec()))),
        Some(Cmd::Schema) => print_result(Ok(agent::schema_of::<CamSpec>())),
        Some(Cmd::Info { spec }) => print_result(agent::load_spec(&spec).and_then(|s| agent::calculate(&s))),
        Some(Cmd::Table { spec, step }) => print_result(agent::load_spec(&spec).and_then(|s| agent::positions(&s, step))),
        Some(Cmd::Import { motion, spec, out }) => print_result(agent::load_spec(&spec).and_then(|s| agent::with_motion(s, &motion)).and_then(|mut v| {
            if let Some(out) = out {
                let spec: CamSpec = serde_json::from_value(v["spec"].take()).map_err(|e| e.to_string())?;
                agent::write_spec(&spec, &out)?;
                v["spec"] = out.display().to_string().into();
            }
            Ok(v)
        })),
        Some(Cmd::Generate { spec, out, format, follower, show, tolerance }) => {
            print_result(agent::load_spec(&spec).and_then(|s| agent::generate(&s, &out, format, follower, show, tolerance)))
        }
        Some(Cmd::Render { spec, out, view, width, height, angle, cam_only }) => {
            let shot = agent::Shot { view, size: (width, height), angle, follower: !cam_only };
            print_result(agent::load_spec(&spec).and_then(|s| agent::picture(&s, shot, Some(&out))).map(|(_, info)| info))
        }
        Some(Cmd::Mcp) => match agent::run_mcp() {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        },
    }
}
