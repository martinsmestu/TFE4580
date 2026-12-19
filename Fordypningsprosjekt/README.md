# SpaceWire VVC for UVVM

This folder contains the implementation from my specialization project at NTNU
(autumn 2026): a UVVM verification component (VVC) for one SpaceWire link endpoint,
following ECSS-E-ST-50-12C Rev. 1. It covers the encoding layer and the data link
layer (Data/Strobe encoding, link startup, flow control and packets).

## Contents

| Folder | Content |
|---|---|
| `spacewire/src` | The VIP: BFM, link layer, TX and RX VVCs and the procedures for the test sequencer |
| `spacewire/tb` | Testbenches, and the test harness for SpaceWire Light |
| `spacewire/script` | Compile orders and `run_tests.sh`, which runs the regression |
| `spacewire/doc` | `README.md` with the structure, commands, configuration and limitations of the VVC |
| `spacewire_light` | The VHDL files of SpaceWire Light by Joris van Rantwijk, used as the DUT. Unchanged, with its README and license texts (GPL-2.0, and LGPL-2.1 for the files that do not depend on GRLIB) |

## Running the tests

The VVC is built on UVVM and was tested with the simulator NVC. The script expects
the two folders to be in the root of a UVVM checkout:

```bash
git clone https://github.com/UVVM/UVVM.git
cd UVVM
git checkout 90d56e93   # the UVVM version used in the project
cp -R <path to>/Fordypningsprosjekt/spacewire <path to>/Fordypningsprosjekt/spacewire_light .
bash spacewire/script/run_tests.sh
```

The regression has 17 runs, and each should print `PASS`. Logs and waveforms are
written to `spacewire/sim/regression/`. See `spacewire/doc/README.md` for how to
run selected tests.
