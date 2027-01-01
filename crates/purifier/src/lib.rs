//! Purifier boards for cortexsim-core: device models, board wiring and the
//! MIIO host used by the headless runner and the tests.

pub mod board;
pub mod cosim;
pub mod devices;
pub mod loader4;
pub mod miio;
pub mod product;

pub use cortexsim_host::{defmt, elf};
