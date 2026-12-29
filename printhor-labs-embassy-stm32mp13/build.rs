//! Exports the linker script of the runtime (`link.x`), which the build script of the final binary
//! passes to the linker, next to a `memory.x` of its own

fn main() {
    let dir = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let script = dir.join("link.x");
    println!("cargo::metadata=LINK_X={}", script.display());
    println!("cargo::rerun-if-changed=link.x");
}
