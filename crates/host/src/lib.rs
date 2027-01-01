//! What a program needs to host a board built on `cortexsim-core`, whatever
//! the board is: loading firmware, reading its logs, saving pictures of its
//! displays and saying what a reset does. Nothing here knows a particular
//! product.

pub mod defmt;
pub mod elf;
pub mod png;
pub mod reset;
