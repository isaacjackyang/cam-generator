//! cam-gen: generator for plate, linear, groove, barrel, end, cone, sphere, conjugate and indexing cams with exact STEP output.

pub mod agent;
pub mod barrel;
pub mod brep;
pub mod bspline;
pub mod cli;
pub mod drawing;
pub mod forces;
pub mod geom;
pub mod gcode;
pub mod gui;
pub mod import;
pub mod kinematics;
pub mod mesh;
pub mod model;
pub mod motion;
pub mod params;
pub mod plan;
pub mod render;
pub mod solids;
pub mod spatial;
pub mod step;
mod thread;
pub mod tracks;
