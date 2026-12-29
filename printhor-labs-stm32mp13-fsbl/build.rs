fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    let link_x = std::env::var("DEP_EMBASSY_STM32MP13_LINK_X").unwrap();
    println!("cargo::rustc-link-search={dir}");
    println!("cargo::rustc-link-arg-bins=-T{link_x}");
    println!("cargo::rustc-link-arg-bins=--nmagic");
    println!("cargo::rerun-if-changed=memory.x");
    println!("cargo::rerun-if-changed={link_x}");
}
