//! Native DDS Drone Server. The shared runtime retains an optional local HTTP diagnostics API.
#[path = "drone_http.rs"]
mod runtime;
fn main() { runtime::main(); }
