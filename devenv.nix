{
  pkgs,
  lib,
  inputs,
  ...
}:
{
  overlays = [
    inputs.rust-overlay.overlays.default
    inputs.nsh.overlays.default
  ];

  languages.rust = {
    enable = true;
    toolchainFile = ./rust-toolchain.toml;
  };

  env.RUSTFMT = "${pkgs.rust-bin.nightly."2026-11-08".rustfmt}/bin/rustfmt";

  packages = [
    pkgs.taplo
    # Upstream nsh-cli's `check::*` integration tests try to download TypeScript 7 from npm
    # inside the offline Nix sandbox; `doInstallCheck` still verifies `nsh --version`.
    (pkgs.nsh.override { doCheck = false; })
  ]
  ++ lib.optionals pkgs.stdenv.isLinux [
    pkgs.pkg-config
    pkgs.systemdMinimal
  ];

  scripts.rust-check.exec = ''
    set -euo pipefail
    cd "$DEVENV_ROOT"
    taplo format --check
    cargo fmt --all -- --check
    cargo clippy --workspace --all-targets -- -D warnings
    cargo clippy -p libserial --no-default-features --all-targets -- -D warnings
    cargo clippy -p nsh-serial --no-default-features --all-targets -- -D warnings
    cargo test --workspace
    cargo test -p libserial --no-default-features
    cargo test -p nsh-serial --no-default-features
    if [ "$(uname -s)" = "Linux" ]; then
      cargo clippy -p libserial --features libudev --all-targets -- -D warnings
      cargo clippy -p nsh-serial --features libudev --all-targets -- -D warnings
      cargo test -p libserial --features libudev
      cargo test -p nsh-serial --features libudev
    fi
    RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps
  '';
}
