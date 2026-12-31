fn main() {
    #[cfg(target_os = "windows")]
    {
        println!("cargo:rerun-if-changed=assets/padwarp.ico");
        let mut res = winresource::WindowsResource::new();
        res.set_icon("assets/padwarp.ico");
        res.set("ProductName", "PadWarp");
        res.set("FileDescription", "Low-latency LAN gamepad forwarder");
        if let Err(e) = res.compile() {
            eprintln!("cargo:warning=Failed to embed Windows resources: {e}");
        }
    }
}
