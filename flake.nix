{
  description = "Maxwell.rs development flake";

  inputs = {
    nixpkgs.url      = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay.url = "github:oxalica/rust-overlay";
    flake-utils.url  = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, rust-overlay, flake-utils, ... }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        overlays = [ (import rust-overlay) ];
        pkgs = import nixpkgs {
          inherit system overlays;
        };
      in
      {
        devShells.default = with pkgs; mkShell {
          buildInputs = [
            git
            openssl
            pkg-config
            alsa-lib
            systemd
            rust-bin.stable."1.98.0".default
            # Windowing / graphics libs
            wayland
            libxkbcommon
            vulkan-loader
            libGL
            libX11
            libXcursor
            libXi
            libXrandr
          ];

          LD_LIBRARY_PATH = lib.makeLibraryPath [
            alsa-lib
            systemd
            wayland
            libxkbcommon
            vulkan-loader
            libGL
            xorg.libX11
            xorg.libXcursor
            xorg.libXi
            xorg.libXrandr
          ];

          shellHook = ''
            echo "Welcome to Maxwell.rs"
          '';
        
          RUST_SRC_PATH = "${pkgs.rust-bin.stable."1.98.0".rust-src}/lib/rustlib/src/rust/library";
        };
      }
    );
}
