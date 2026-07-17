# YourRepoName
Description of your Project

> This is a template repository. Rename placeholders (`YourRepoName`, `YourProjectName`, `YourUsername`) throughout before publishing your own version.

---

## What's included

- A working example sketch (LED blink) split across `.ino`, `.h`, and `.cpp` files — a starting point for learning how Arduino projects are structured beyond a single file.
- Reference documentation: wiring diagrams, component specs, and troubleshooting notes.


---

## Project structure

```
YourRepoName/
├── YourProjectName/
│   ├── YourProjectName.ino     # main sketch (setup/loop)
│   ├── mymodule.h              # example: function declarations
│   └── mymodule.cpp            # example: function implementations
├── documentation/
│   ├── Notes.md                # setup help, glossary, troubleshooting
│   ├── WiringDiagrams/
│   │   └── README.md
│   └── ComponentSpecs/
│       └── README.md
├── .gitignore
├── LICENSE
└── README.md
```

Note the naming: **`YourRepoName`** (this repository) and **`YourProjectName`** (the sketch folder/file) are intentionally separate — the Arduino IDE only requires the `.ino` file to match its own parent folder, not the repo name above it. Rename each independently to whatever fits your project.

---

## Getting started

1. Clone or download this repository.
2. Rename the `YourProjectName` folder and `.ino` file to your actual project name — **both must match exactly**, this is a hard requirement of the Arduino IDE.
3. Open the renamed `.ino` file in the Arduino IDE.
4. Under **Tools**, select your board and port.
5. Upload the sketch. The onboard/external LED should begin blinking.

New to Arduino, or something not working? Check [`documentation/Notes.md`](documentation/Notes.md) first — it covers setup, common terms, and common problems before you go searching elsewhere.

---

## Wiring

See [`documentation/WiringDiagrams/`](documentation/WiringDiagrams/) for the circuit diagram, built and exported using [Tinkercad Circuits](https://www.tinkercad.com/circuits) (free, browser-based — no install required). Simulating the circuit there before wiring real hardware is a good habit to build early.

---

## Components

See [`documentation/ComponentSpecs/`](documentation/ComponentSpecs/) for a list of components used, with links to official manufacturer datasheets and plain-language summaries.

---

## Extending this template

- Add new source files as `.cpp`/`.h` pairs (not additional `.ino` files) for anything meant to be a reusable module — see `mymodule.cpp`/`mymodule.h` for a working example, and `documentation/Notes.md` for why this pattern is preferred.
- Keep the sketch folder name and `.ino` filename in sync if you rename the project later.

---