//! cortexsim-cosim: one of the purifier boards in the hands of another
//! program (docs/COSIM.md).

use std::process::ExitCode;

fn main() -> ExitCode {
    cortexsim_host::cosim::serve_command_line(cortexsim_purifier::cosim::BOARDS)
}
