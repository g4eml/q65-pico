//! Puts memory.x where the cortex-m-rt linker script finds it.
fn main() {
    let out = std::path::PathBuf::from(std::env::var("OUT_DIR").unwrap());
    std::fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    // q65rx: its DMA ring is the top 16 KiB of main RAM (fixed, so its 16 KiB alignment wastes
    // nothing), and the stack starts below it
    println!("cargo:rustc-link-arg-bin=q65rx=--defsym=_stack_start=0x2007C000");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
}
