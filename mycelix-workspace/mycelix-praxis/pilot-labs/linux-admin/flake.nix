{
  description = "Disposable, offline NixOS VM seed for Praxis Linux administration assessment research";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { nixpkgs, ... }:
    let
      system = "x86_64-linux";
      pkgs = import nixpkgs { inherit system; };
      lab = nixpkgs.lib.nixosSystem {
        inherit system;
        modules = [ ./configuration.nix ];
      };
      vm = lab.config.system.build.vm;
      runtimeTest = import ./runtime-test.nix { inherit pkgs; };
    in
    {
      nixosConfigurations.linux-admin-lab = lab;

      packages.${system}.linux-admin-vm = vm;

      apps.${system}.linux-admin-vm = {
        type = "app";
        program = "${vm}/bin/run-${lab.config.system.name}-vm";
      };

      checks.${system}.linux-admin-runtime = runtimeTest;
    };
}
