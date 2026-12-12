# Tutorial screenshots

Pass 2 captures these on a real machine and drops them next to the page.
Each row names the exact state to reach and the file the page already
references. Keep the IDE at its default light theme, English locale, and a
1280-pixel-wide window; trim the shot to the panel the alt text names.

| File | State to capture |
| --- | --- |
| `artwork/tutorial-01-library-search.png` | Library Manager open with `ros2serial` typed in the search box and the ros2serial entry visible with its Install button. |
| `artwork/tutorial-02-library-installed.png` | The same entry after installing, showing its version and the INSTALLED label. |
| `artwork/tutorial-03-sketch-open.png` | The IDE with `tutorial.ino` open from *File > Examples > ros2serial > tutorial*, the whole sketch visible. |
| `artwork/tutorial-04-board-select.png` | *Tools > Board > Arduino AVR Boards* open with *Arduino Uno* checked. |
| `artwork/tutorial-05-port-select.png` | *Tools > Port* open with the Uno port checked. |
| `artwork/tutorial-06-upload-done.png` | The output panel after Upload, ending with `Done uploading.` |
| `artwork/tutorial-07-topic-list.png` | A terminal showing `ros2 topic list` with `/count` and `/led` among the topics. |
| `artwork/tutorial-08-host-node-led.png` | A terminal showing `ros2 topic echo /led` printing a reading, with the Uno beside it. |

All eight land in `docs/artwork/`, the directory the site publishes. The
page references each one already, so capturing a shot lights it up with no
page edit.
