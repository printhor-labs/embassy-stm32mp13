fn main() {
    // The linker script of the HAL, with the memory.x of this directory
    println!(
        "cargo::rustc-link-search={}",
        std::env::var("CARGO_MANIFEST_DIR").unwrap()
    );
    println!(
        "cargo::rustc-link-arg-bins=-T{}",
        std::env::var("DEP_EMBASSY_STM32MP13_LINK_X").unwrap()
    );
    println!("cargo::rustc-link-arg-bins=--nmagic");
    println!("cargo::rerun-if-changed=memory.x");
}
