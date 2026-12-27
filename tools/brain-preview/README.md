# Brain screen preview

Shows the tuner's V5 brain screens on your computer, so you can check a change
without downloading to the robot. It compiles the real code in
`include/pidtestsuite`, with stand-ins for PROS and LemLib in `fake/`.

You need a C++ compiler and `make`. On a Mac, run `xcode-select --install` once.
On Windows, use WSL. You do not need the PROS toolchain.

## Use the screens in a browser

    cd tools/brain-preview
    make live

Open http://localhost:8080. Click the picture to touch the screen. Use the
buttons, or the arrow keys, A, B and X, for the controller. Stop with Ctrl+C.

## Check every screen

    make shots

This plays through each tool, saves a picture of every screen in `build/shots`,
and lists layout problems: text that overlaps, runs off the screen, gets cut
off, or uses characters the brain may not have. It exits with an error if it
finds any. The steps it plays are in `playEverything()` in `preview.cpp`; add
yours there when you add a screen.

## What it does not show

- The robot is pretend. Every move ends close to its target, so the numbers on
  screen mean nothing about your real gains.
- The font is close to the brain's own, not identical. A pixel or two may differ.
- It cannot catch problems in motors, sensors, wiring or the SD card.
