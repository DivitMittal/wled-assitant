_: {
  flake.actions-nix.workflows.".github/workflows/hardware-check.yml" = {
    on = {
      push = {
        branches = ["main"];
        tags = ["v*"];
      };
      pull_request = {
        branches = ["main"];
        paths = [
          "hardware/**"
          ".github/workflows/hardware-check.yml"
        ];
      };
      workflow_dispatch = {};
    };
    jobs.hardware-check = {
      # Official KiCad image: kicad-cli plus the pcbnew Python module the
      # generators need (no Nix here: nixpkgs KiCad lags the KiCad 10 format).
      container = {
        image = "kicad/kicad:10.0";
        options = "--user root";
      };
      permissions.contents = "write";
      env.KICAD_CONFIG_HOME = "/tmp/kicad-config";
      steps = [
        {
          name = "Checkout repo";
          uses = "actions/checkout@main";
          "with" = {
            fetch-depth = 1;
            persist-credentials = false;
          };
        }
        {
          # Without global library tables ERC reports every stock library as missing.
          name = "Seed KiCad library tables";
          run = ''
            mkdir -p "$KICAD_CONFIG_HOME/10.0"
            for t in fp-lib-table sym-lib-table; do
              cp "/usr/share/kicad/template/$t" "$KICAD_CONFIG_HOME/"
              cp "/usr/share/kicad/template/$t" "$KICAD_CONFIG_HOME/10.0/"
            done
          '';
        }
        {
          # generate.py exits non-zero on any ERC, DRC or schematic-parity violation.
          name = "Regenerate boards, run ERC and DRC";
          run = ''
            for gen in hardware/*/generate.py; do
              echo "::group::$gen"
              python3 "$gen"
              echo "::endgroup::"
            done
          '';
        }
        {
          # The generators are the source of truth; committed KiCad files must match them.
          name = "Check committed KiCad files are up to date";
          run = ''
            git config --global --add safe.directory "$GITHUB_WORKSPACE"
            git diff --exit-code -- 'hardware/**/*.kicad_*' 'hardware/**/mechanical.json'
          '';
        }
        {
          name = "Upload ERC/DRC reports";
          "if" = "always()";
          uses = "actions/upload-artifact@v4";
          "with" = {
            name = "hardware-reports";
            path = ".validation/";
            if-no-files-found = "ignore";
          };
        }
        {
          name = "Export fab and 3D render bundles";
          "if" = "startsWith(github.ref, 'refs/tags/v')";
          run = ''
            mkdir -p release-assets
            for gen in hardware/*/generate.py; do
              echo "::group::export $gen"
              python3 "$gen" --export
              board_dir="$(dirname "$gen")"
              cp -v "$board_dir"/fab/*-gerbers.zip "$board_dir"/fab/*-pos.csv "$board_dir"/fab/*-bom.csv release-assets/ 2>/dev/null || true
              cp -v "$board_dir"/docs/*.png "$board_dir"/docs/*.pdf "$board_dir"/*.step release-assets/ 2>/dev/null || true
              echo "::endgroup::"
            done
          '';
        }
        {
          name = "Attach hardware bundles to GitHub Release";
          "if" = "startsWith(github.ref, 'refs/tags/v')";
          uses = "softprops/action-gh-release@v2";
          "with" = {
            files = "release-assets/*";
            generate_release_notes = true;
          };
        }
      ];
    };
  };
}
