{
  description = "mc-panda-lirmm: flakoboros and mc-rtc-superbuild shell for mc-panda-lirmm robot module";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";
  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkMcRtcModule inputs (
      { lib, ... }:
      {
        mc-rtc-nix = {
        };
        mc-rtc-superbuild =
          { pkgs, ... }:
          {
            enable = true;
            project.pname = "";
            configurations = {
              mc-panda-lirmm-minimal = {
                extends = [ "minimal" ];
                runtime.apps = [ pkgs.mc-rtc-magnum ];
                devel.robots = [
                  pkgs.mc-panda
                  pkgs.mc-panda-lirmm
                ];
              };
            };
          };
        flakoboros = {
          overrideAttrs.mc-panda-lirmm = {
            src = lib.cleanSource ./.;
          };
        };
      }
    );
}
