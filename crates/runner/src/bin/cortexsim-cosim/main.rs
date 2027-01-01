//! cortexsim-cosim: a neutral test board in the hands of another program
//! (docs/COSIM.md). It is the other end of the protocol's tests; a program
//! with boards of its own serves its own list the same way.

mod board;

use std::process::ExitCode;

fn main() -> ExitCode {
    cortexsim_host::cosim::serve_command_line(board::BOARDS)
}
