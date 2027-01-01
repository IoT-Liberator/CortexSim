//! What a program needs to host a board built on `cortexsim-core`, whatever
//! the board is: loading firmware, reading its logs, saving pictures of its
//! displays, saying what a reset does and co-simulating it. Nothing here knows a particular
//! product.

pub mod cosim;
pub mod defmt;
pub mod elf;
pub mod png;
pub mod reset;
