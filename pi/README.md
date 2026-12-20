# Raspberry Pi and Linux engineering source

This public tree includes AGC and AGS sources and modern simulation interfaces. Original LVDC programs, assembler, emulator and host files are excluded. It is separate from the portable desktop installer. Work from this directory with Python 3.11 or later, GCC, Make and CMake on Linux. Use a disposable checkout for builds since the original assemblers generate files alongside their input.

| Area | Starting points |
| --- | --- |
| CM and LM AGCs, AGS | original/build.py, original/programs, original/vendor, original/*_host.c |
| cFS mission | prepare_original_cfs.py, cfs/original_app.c, cfs/original_io.c |
| Electrical and navigation | navigation_link.py, cdu_zero_link.py, spacecraft_controls.py |
| Vehicle and abort | saturn_cmc_connected_flight.py, saturn_flight.py, escape_turnaround.py |
| State restoration | original/checkpoint_build.py, processor_checkpoint.py, cfs/bench_checkpoint.h, coupled_checkpoint.py |
| Telemetry | mission_continuation.py, mission_decoder_state.py, mission_wire_history.py |

## Build and test

```sh
python3 build.py
python3 original/build.py
PYTHONPATH=.:tests python3 -m unittest -v test_mission_continuation test_processor_checkpoint test_agc_downlink_quality test_persistent_fleet
```

The assembler checks reconstructed AGC and AGS images against archived word listings. Full-stack tools require separate local LVDC inputs.

## Four-engine mission (requires external LVDC files)

Obtain a compatible recursive [NASA cFS bundle](https://github.com/nasa/cFS) with cFE, OSAL, PSP, sch_lab and elf2cfetbl. Set CFS_BUNDLE to its absolute path. Use a new output directory. The upstream bundle and the preinstalled Pi runtime are external dependencies.

```sh
python3 prepare_original_cfs.py "$CFS_BUNDLE" ../apollo-mission
cd ../apollo-mission
cmake -S cfe -B build -DMISSIONCONFIG=apollo -DSIMULATION=native -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build build --target mission-all --parallel 2
cmake --build build --target mission-install
```

The cFS apps start paused. Checkpoint hooks are for disposable, isolated builds only. Restore trusted, matching-build images only. Keep the command and telemetry sockets local.

## Coverage and provenance

Linux CI checks AGC and AGS assembly and selected tests. It does not certify the physical Pi, run the full cFS mission or validate historical performance. Historical validation files, proprietary or unreviewed documents, workstation paths, SSH tooling, and generated checkpoints are omitted. Some research tests need those external fixtures and cannot run on the public checkout alone.

Virtual AGC source is attributed in [UPSTREAM.json](original/vendor/UPSTREAM.json). See [license notes](original/vendor/LICENSE.txt), [GPL terms](original/vendor/COPYING) and individual source notices. The upstream manifest describes the source snapshot. Unused utilities and generated outputs are excluded here.
