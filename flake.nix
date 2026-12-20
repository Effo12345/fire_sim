{
  description = "fire_sim: tools for building and testing the simulator";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { self, nixpkgs }:
    let
      systems = [ "aarch64-darwin" "x86_64-linux" "aarch64-linux" ];
      forAllSystems = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in {
      devShells = forAllSystems (pkgs: {
        # No host compiler: Zig reads NIX_CFLAGS_COMPILE, which would leak nix paths into its builds
        default = pkgs.mkShellNoCC {
          packages = [ pkgs.zig pkgs.cmake pkgs.ninja pkgs.doctest pkgs.gcc-arm-embedded ];
        };
      });
    };
}
