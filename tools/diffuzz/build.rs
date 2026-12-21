// Links the Unicorn 2 shared library from UNICORN_LIB_DIR (not vendored).
fn main() {
    let dir = std::env::var("UNICORN_LIB_DIR").expect("set UNICORN_LIB_DIR to the directory of libunicorn.2.dylib/.so");
    println!("cargo:rustc-link-search=native={dir}");
    println!("cargo:rustc-link-lib=dylib=unicorn");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
    println!("cargo:rerun-if-env-changed=UNICORN_LIB_DIR");
}
