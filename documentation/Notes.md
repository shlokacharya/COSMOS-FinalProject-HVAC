# Notes

Reference notes for beginners working with this project — setup help, term definitions, and common problems. Skim the relevant section when you get stuck rather than reading top to bottom.

---

## Setup

**Installing the Arduino IDE**
Download from the official Arduino website and install for your OS. No special configuration needed for the base install.

**Adding board support (e.g. ESP32)**
Some boards aren't included by default and need their board package added first:
1. Open **File → Preferences**.
2. Paste the board manufacturer's "Additional Boards Manager URL" into that field (find this on the board manufacturer's own setup docs — it changes over time, so don't hardcode it here).
3. Open **Tools → Board → Boards Manager**, search for your board, and install it.

**Driver issues**
If your board doesn't show up under **Tools → Port**, you likely need a USB-to-serial driver (common with CH340 or CP2102 chips on cheaper boards). Search your board's exact chip name + "driver" for the correct download.

**USB cable check**
Not all USB cables carry data — some are charge-only. If the board isn't detected at all, try a different cable before assuming it's a software problem.

---

## Glossary

- **Sketch** — the term Arduino uses for a program (a `.ino` file).
- **`pinMode()`** — tells the board whether a pin is being used for input or output.
- **Baud rate** — the speed (in bits per second) that Serial communication runs at. Must match between your code (`Serial.begin(...)`) and the Serial Monitor setting, or you'll see garbled text.
- **FQBN (Fully Qualified Board Name)** — a string identifying the exact board target for compiling, e.g. `esp32:esp32:esp32`.
- **`.ino`** — the Arduino sketch file extension. Must match its parent folder's name exactly.
- **Header file (`.h`)** — declares what functions/variables exist, without implementing them.
- **Source file (`.cpp`)** — contains the actual implementation of functions declared in a header.

---

## Troubleshooting

**LED doesn't light up at all**
- Check the LED is inserted the correct way — the longer leg (anode) is positive.
- Confirm `LED_PIN` in the code matches the pin you physically wired.
- If using an external LED, confirm a resistor is in place — running an LED with no resistor can burn it out.

**Upload fails / board not found**
- Confirm the correct board and port are selected under **Tools**.
- Try a different USB cable or port.
- Some boards need a physical "boot" button held during upload — check your board's specific instructions.

**Code won't compile**
- Confirm the `.ino` filename matches its parent folder name exactly — this is a hard Arduino IDE requirement.
- If you added `.cpp`/`.h` files, confirm they're in the same folder as the `.ino`, and that the `.ino` includes the header with `#include "yourfile.h"`.
- Read the first error in a long list of errors first — one root cause often triggers several cascading error messages below it.

**Serial Monitor shows garbled text**
- The baud rate in `Serial.begin(...)` doesn't match the Serial Monitor's baud rate setting. Set both to the same value (this template uses `115200`).