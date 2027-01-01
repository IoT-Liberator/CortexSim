//! The protocol on its transports: one JSON object per line in each
//! direction (docs/COSIM.md).

use super::session::Session;
use super::BoardEntry;
use std::ffi::OsString;
use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::process::ExitCode;

/// Answer the requests of `input` on `output` for the boards of `boards`,
/// until `quit`, the end of the input or a failure of the emulator. True
/// for the last.
pub fn serve(boards: &[BoardEntry], input: impl BufRead, mut output: impl Write) -> std::io::Result<bool> {
    let mut s = Session::new(boards);
    for line in input.split(b'\n') {
        let line = line?;
        if line.iter().all(u8::is_ascii_whitespace) {
            continue;
        }
        let (reply, go_on) = s.line(&String::from_utf8_lossy(&line));
        // One write per reply: the other end may be a socket.
        output.write_all(format!("{reply}\n").as_bytes())?;
        output.flush()?;
        if !go_on {
            return Ok(s.broken);
        }
    }
    Ok(false)
}

/// The file name the program was started as, for its messages.
fn program(argv0: Option<OsString>) -> String {
    argv0
        .as_deref()
        .and_then(|a| Path::new(a).file_name())
        .map_or_else(|| "cosim".into(), |n| n.to_string_lossy().into_owned())
}

/// The whole of a co-simulation program, on the boards it is given:
///
/// PROGRAM              requests on stdin, replies on stdout
/// PROGRAM --tcp PORT   the same on one connection to 127.0.0.1:PORT
///                      (0: any free port; the port is printed first)
pub fn serve_command_line(boards: &[BoardEntry]) -> ExitCode {
    let name = program(std::env::args_os().next());
    let args: Vec<String> = std::env::args().skip(1).collect();
    let done = match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        [] => serve(boards, std::io::stdin().lock(), std::io::stdout().lock()),
        ["--tcp", port] => port
            .parse::<u16>()
            .map_err(|_| std::io::Error::other("--tcp takes a port number"))
            .and_then(|p| std::net::TcpListener::bind(("127.0.0.1", p)))
            .and_then(|l| {
                println!("listening on {}", l.local_addr()?);
                std::io::stdout().flush()?;
                let (c, _) = l.accept()?;
                c.set_nodelay(true)?;
                serve(boards, BufReader::new(c.try_clone()?), c)
            }),
        _ => {
            eprintln!("usage: {name} [--tcp PORT]");
            return ExitCode::from(2);
        }
    };
    match done {
        Ok(false) => ExitCode::SUCCESS,
        Ok(true) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("{name}: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_name_the_program_by_its_file_name() {
        assert_eq!(program(Some("/some/where/board-cosim".into())), "board-cosim");
        assert_eq!(program(Some("board-cosim".into())), "board-cosim");
        assert_eq!(program(None), "cosim");
    }
}
