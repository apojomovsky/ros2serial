# Tutorial screenshots

Pass 2 captures these on a real machine with
`make capture-tutorial-shots PORT=/dev/ttyACM1`, which writes the raw
frames to `docs/images/tutorial/raw/` and renders the annotated page
images beside them from `docs/images/tutorial/annotations.txt` with
`scripts/annotate-tutorial-shots.sh`. Keep the IDE at its default light
theme, English locale, and a 1280-pixel-wide window; each shot is
cropped to the panel the alt text names. The page references the
annotated copies already, so capturing a shot lights it up with no page
edit.

| File | State to capture |
| --- | --- |
| `01-zip-menu.png` | *Sketch > Include Library* open with *Add .ZIP Library* visible, before the zip is installed. |
| `02-library-listed.png` | The IDE after the zip install, with the success toast naming the `ros2serial-arduino-` zip. |
| `03-sketch-open.png` | The IDE with `tutorial.ino` open from *File > Examples > ros2serial > tutorial*, the whole sketch visible. |
| `04-board-menu.png` | *Tools > Board > Arduino AVR Boards* open with the Mega 2560 entry checked. |
| `05-port-menu.png` | *Tools > Port* open with the Mega 2560 port checked. |
| `06-upload-done.png` | The output panel after Upload, ending with `Done uploading.` |
| `07-topic-list.png` | A terminal showing `ros2 topic list` with `/count` and `/led` among the topics. |
| `08-host-node-led.png` | A terminal showing `ros2 topic echo /led` printing a reading, with the host node running. |

All eight annotated images land in `docs/images/tutorial/` next to
`annotations.txt`; the raw captures stay under `raw/` as the
re-render source. The page references each annotated image already.
