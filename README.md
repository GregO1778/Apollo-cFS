# Apollo Flight Lab

Educational Apollo simulator with a local web console, simulated AGC, AGS and LVDC functions, and source for NASA cFS adapters. The first public build runs the portable C guidance model. It covers lunar descent, launch and staging, ascent, docking, departure, entry and splashdown demonstrations.

## Install

Open **Actions → Application installers**, select a successful run and download the Windows or Linux artifact. Extract the ZIP first.

- Windows x64 requires 64-bit Python 3.13 and the Python launcher (py). Run the unsigned installer and start Apollo Flight Lab from the Start menu.
- Ubuntu 24.04 x64 users can run `sudo apt install ./apollo-flight-lab.deb` and then `apollo-flight-lab`.

The dashboard opens at http://127.0.0.1:8088/. Press Ctrl+C in the console to stop. Logs are stored under the current user's home directory in .apollo-flight-lab.

## Build from source

Use Python 3.13 and matching-architecture GCC (MinGW-w64 on Windows). Set CC to the full compiler path if multiple versions are installed.

```sh
python build.py
python -m unittest discover -s tests -v
python server.py
```

The optional --backend cfs mode needs a separately configured local cFS runtime. The installers exclude that runtime, original flight program bundles, research documents and mission recordings. The demonstrations use simplified dynamics and do not establish historical flight qualification.

## Repository scope

Only explicitly selected application files are tracked. Update .gitignore when adding source. Keep credentials, workstation scripts, local paths, toolchains, logs, mission evidence and generated binaries outside commits. GitHub Actions builds unsigned test artifacts on pushes, pull requests and manual runs.

## Raspberry Pi development

See [the Pi engineering tree](pi/README.md) for the original CM and LM AGCs, AGS, modern Saturn V interfaces, cFS mission preparation, vehicle models, checkpointing and telemetry. Its Linux build is separate from the desktop installers. Original LVDC files are excluded. The Pi tree retains upstream license and attribution notices.
