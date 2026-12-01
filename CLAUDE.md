# This repo: Chris's KiCad (the Braid build)

KiCad master pinned at d4f45232 (2026-10-02), version **10.99**, plus our patches: the Braid router
(interactive, in the PCB editor), the Route Field router (`kicad-cli pcb route-field`, headless),
and IPC API additions. It is the house KiCad: Chris's editor is this build, and its file format is
the house format. The line to use is branch **`gs-patches`**, the only one: work is merged into it, not left on branches.

## Install it: never build it

Building from source takes about 3 hours on a small machine. Don't. Releases (`build-<sha12>`:
Linux for Ubuntu 24.04 x86_64, glibc 2.39+; macOS 15+ arm64; nothing else needed) are made only
when asked, with `./make-release.sh`, not on a push; `./install.sh` takes the newest one at or
before the checkout.

    ./install.sh                  # Linux: the release for this checkout (or the newest one before it)
    . ~/.local/kicad-gs/env.sh    # then: kicad-cli, kicad-python on PATH; KICAD_CLI, KIPY_PYTHON set

`--dest DIR` puts it elsewhere, `--no-source` fails instead of ever building, `--which` only says
which release it would take, `--help` for the rest. It needs GitHub access to this private repo
(`gh` logged in, `GH_TOKEN`, or a proxy that authenticates GitHub). It ends with a self-check.

macOS (Apple Silicon): `./make-release.sh mac` puts a Mac build on the same release
(`kicad-gs-macos-arm64-<sha12>.tar.xz`: the app **KiCad Braid.app** with every library inside it,
ad-hoc signed, plus the same `kicad-cli` wrapper, `kicad-python` and `env.sh`). `./install.sh` on a
Mac puts it in `~/Applications/kicad-gs/` (`--dest` elsewhere); `. ~/Applications/kicad-gs/env.sh`.
It never replaces a KiCad Braid that is running: the new one goes beside it. Needs macOS 15+.

## What you get (DEST/kicad-gs)

- `kicad-cli`: every stock verb plus `pcb route-field` and `api-server`.
- `kicad-python`: Python 3.12 with **kipy**, built from this commit's `api/proto`.
- **There is no `pcbnew` Python module, by design**: upstream removed the SWIG bindings. Don't look
  for it or try to build it. Python reaches KiCad through the IPC API:
  `kipy.KiCad(headless=True, kicad_cli_path=os.environ["KICAD11_CLI"], file_path="x.kicad_pcb")`
  starts a headless `kicad-cli api-server` on the file; `.get_board()`, edits, `.save_as()`.
- No stock symbol/footprint/3D libraries. Designs use the parts library (`${GS_LIB}`, the parts
  repo's `kicad/` folder) through their own project tables.

## The routers

- Route Field, headless, one example (docs: `qa/tests/pcbnew/ROUTE_FIELD_CLI.md`):

      kicad-cli pcb route-field qa/data/pcbnew/field_test/keys-mini/keys-mini.kicad_pcb \
          -f qa/data/pcbnew/field_test/field_keys_mini.json -o /tmp/routed.kicad_pcb --report /tmp/report.json

- Braid: interactive, in the PCB editor's route menu. Headless it runs only through the QA harness
  BraidDrive (`qa/tests/pcbnew/BRAID_DRIVE.md`), which needs a source build with QA tests.

## Working on the fork

Upstream's contributor notes are in AGENTS.md. The Linux build and release: `.github/linux/`
(`build.sh`, `package.sh`, `python.sh`, `check.sh`) and `.github/workflows/linux-build.yml`. The Mac's:
`.github/mac/` (`build.sh`, `package.sh`, `smoke.sh`, `brew-deps.txt`) and `mac-build.yml`; both
end in `.github/release-merge.sh` (manifest.json lists every platform). Proofs on fresh machines:
`linux-prove.yml`, `mac-prove.yml`.
