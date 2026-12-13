# Tutorial screenshots

Pass 2 captures these on a real machine with
`make capture-tutorial-shots PORT=<the board's port>`, which writes the raw
frames to `docs/images/tutorial/raw/` and renders the annotated page
images beside them from `docs/images/tutorial/annotations.txt` with
`scripts/annotate-tutorial-shots.sh`. Keep the IDE at its default light
theme, English locale, and a 1280-pixel-wide window; the annotations name
the panel each shot points at. The page references the annotated copies
of 01-06 already, so re-capturing one of those lights it up with no page
edit. Shots 01-06 landed; 07-08 wait for #1002, which tracks the bridge
capture on real hardware.

| File | State to capture |
| --- | --- |
| `01-zip-menu.png` | *Sketch > Include Library* open with *Add .ZIP Library* visible, before the zip is installed. |
| `02-library-listed.png` | The IDE after the zip install, with the library listed under *Contributed libraries* and the output panel confirming the install. |
| `03-sketch-open.png` | The IDE with `tutorial.ino` open from *File > Examples > ros2serial > tutorial*, the whole sketch visible. |
| `04-board-menu.png` | The *Select Board* box with the Mega 2560 entry chosen. |
| `05-port-menu.png` | *Tools > Port* open with the Mega 2560 port checked. |
| `06-upload-done.png` | The IDE with the Mega 2560 still selected, the board and port named in the status bar. |
| `07-topic-list.png` | A terminal showing `ros2 topic list` with `/count` and `/led` among the topics. Waits for #1002. |
| `08-host-node-led.png` | A terminal showing `ros2 topic echo /led` printing a reading, with the host node running. Waits for #1002. |

The six landed annotated images live in `docs/images/tutorial/` next to
`annotations.txt`; the raw captures stay under `raw/` as the
re-render source. Shots 07-08 join them when #1002 lands.

## Annotation style

Rectangles use a fixed 3px red stroke tight around the target with a few
pixels of margin. Each callout is a filled red disc holding a white bold
number, plus the label in white bold on a solid dark rounded plate; labels
sit in free space next to their target, never over code or menu text. An
arrow appears only where a label cannot sit next to its target. Type is
DejaVu Sans Bold, which the CI image ships, so plates measure the same
wherever the script runs.

To add a callout, append a `rect` line with the element box read from
the raw capture in stored pixels (run convert with `+repage` first, since
some raws carry a 20px page offset that plain crops shift by) and a
`callout` line with the disc position and the label, then run
`scripts/annotate-tutorial-shots.sh` and view the output. Keep
every rectangle and plate inside the raw image, plates clear of rectangles,
and captions limited to what the shot shows.
