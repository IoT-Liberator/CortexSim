//! cortexsim-cosim: a board in the hands of another program, one JSON
//! object per line in each direction (docs/COSIM.md).
//!
//! cortexsim-cosim            requests on stdin, replies on stdout
//! cortexsim-cosim --tcp PORT the same on one connection to 127.0.0.1:PORT
//!                            (0: any free port; the port is printed first)

mod json;
mod session;

use session::Session;
use std::io::{BufRead, BufReader, Write};
use std::process::ExitCode;

fn serve(input: impl BufRead, mut output: impl Write) -> std::io::Result<bool> {
    let mut s = Session::default();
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

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let done = match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        [] => serve(std::io::stdin().lock(), std::io::stdout().lock()),
        ["--tcp", port] => port
            .parse::<u16>()
            .map_err(|_| std::io::Error::other("--tcp takes a port number"))
            .and_then(|p| std::net::TcpListener::bind(("127.0.0.1", p)))
            .and_then(|l| {
                println!("listening on {}", l.local_addr()?);
                std::io::stdout().flush()?;
                let (c, _) = l.accept()?;
                c.set_nodelay(true)?;
                serve(BufReader::new(c.try_clone()?), c)
            }),
        _ => {
            eprintln!("usage: cortexsim-cosim [--tcp PORT]");
            return ExitCode::from(2);
        }
    };
    match done {
        Ok(false) => ExitCode::SUCCESS,
        Ok(true) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("cortexsim-cosim: {e}");
            ExitCode::FAILURE
        }
    }
}
