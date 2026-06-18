# Agency Object — Thesis Code

Source code and audio for the **Agency Object** master's thesis prototype: a four servo tabletop object that acts as an embodied third party in a two person conversation. This repository collects the Arduino motion sketches, the sound clips used in the sound study, and the Wizard of Oz terminal controller used to drive the object during the experiments.

## Repository structure

```
Thesis-code/
├── motion/                 Motion variable study (two motion designs)
│   ├── M1/M1.ino           Motion 1: continuous, breathing like motion
│   └── M2/M2.ino           Motion 2: stepped motion with a clearer beat
├── sound/                  Sound variable study
│   ├── S2/S2.ino           Sound sketch, condition one
│   ├── S3/S3.ino           Sound sketch, condition two
│   └── audio/              Sound clips played for the B, C and D states
│       └── 0001.mp3 … 0008.mp3
├── controller/
│   └── agency_controller.py   Wizard of Oz terminal controller
└── prototype-base/
    └── 3rd_test/3rd_test.ino  Shared base sketch (four servo A/B/C/D prototype)
```

All of the experiment sketches (M1, M2, S2, S3) are derived from the same base prototype in `prototype-base/`.

## Behaviour states

The object has four behaviour states, triggered live by the controller:

- `A` — idle / resting: slow breathing rhythm, gentle swaying
- `B` — listening / tracking: points toward the current speaker (`BR` right, `BL` left)
- `C` — invitation / facilitation: turns toward the silent participant (`CR` right, `CL` left)
- `D` — intervention: strong, large amplitude swings during overlap, dispute or mutual silence
- `N` — neutral / off

## Sound clips

In the sound study the controller also plays a local audio clip when a state is triggered:

| Sketch | B state | C state | D state |
|--------|---------|---------|---------|
| S2     | 0001.mp3 | 0002.mp3 | 0003.mp3 |
| S3     | 0004.mp3 | 0005.mp3 | 0006.mp3 |

Clips `0007.mp3` and `0008.mp3` are additional candidates that were not mapped in the final runs. The soft, expressive clips were generated with ElevenLabs text to sound effects.

## Controller

`controller/agency_controller.py` is an interactive terminal tool. It uses `arduino-cli` to compile and upload the matching sketch, opens a serial link to the board, and sends the state commands.

Workflow:

1. Type `M1`, `M2`, `S2` or `S3` and press Enter to upload that sketch.
2. Press the top row number keys for instant commands:
   `1`=A, `2`=BR, `3`=BL, `4`=CR, `5`=CL, `6`=D, `0`=N

When `S2` or `S3` is active, the B, C and D commands also play the matching local audio from `sound/audio/`. The script was run on macOS with `arduino-cli` and `afplay`; adjust the `DEFAULT_CLI`, `DEFAULT_PORT` and audio player paths at the top of the file for another setup.

Hardware: Arduino UNO, four servo motors, a tabletop housing, and a speaker for the sound study.
