# Brain screen preview

Shows the tuner's V5 brain screens on your computer, so you can check a change
without downloading to the robot. It compiles the real code in
`include/pidtestsuite`, with stand-ins for PROS and LemLib in `fake/`.

## Use the screens in a browser

**Windows, or no tools installed:** open `brain-preview.html` in Chrome, Edge or
Firefox. The whole preview is inside that one file. It is built from this code
with `make web`, which needs [Emscripten](https://emscripten.org) (on Ubuntu,
`sudo apt install emscripten`) and saves it in `build/`. The page does not
follow your edits, so build it again after you change the code.

**Mac, Linux or WSL:** you need only a C++ compiler and `make`. On a Mac, run
`xcode-select --install` once.

    cd tools/brain-preview
    make live

Then open http://localhost:8080. Stop with Ctrl+C.

Click the picture to touch the screen. Use the buttons, or the arrow keys, A, B
and X, for the controller. Reload the page to start over (`make web`), or
restart `make live`.

## Check every screen

    make shots

This plays through each tool, saves a picture of every screen in `build/shots`,
and lists layout problems: text that overlaps, runs off the screen, gets cut
off, or uses characters the brain may not have. It exits with an error if it
finds any. The steps it plays are in `playEverything()` in `preview.cpp`; add
yours there when you add a screen.

## What it does not show

- The robot is pretend. Every move ends close to its target, so the numbers on
  screen mean nothing about your real gains. In the browser, PUSH CHECK pushes the
  robot for you: the pod works the first time you open it and skips the second time.
- The tools draw their own letters, so those match the brain. Text printed with
  `pros::screen::print` uses a font that is only close to the brain's own.
- It cannot catch problems in motors, sensors, wiring or the SD card.
