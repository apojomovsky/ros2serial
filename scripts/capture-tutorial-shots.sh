#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The tutorial screenshot capture: every shot from real state, no mockups.
#
# Starts Xvfb and the real Arduino IDE with an isolated home, drives the
# menus through the X test extension (board and port selection verifies
# every menu open against a pixel diff), installs the library from the zip
# the repository's bundle
# task builds, opens the installed tutorial example in a second IDE
# window, picks the Mega board and port, and uploads the sketch to the
# board on the device given as PORT, then runs the bridge and the two ROS
# 2 commands in the dev container with the device passed through. Writes
# the cropped raw PNGs; scripts/annotate-tutorial-shots.sh renders the
# annotated page images from them and docs/images/tutorial/annotations.txt.
# A shot the script cannot reach is reported by name and the script stops
# there.
# Usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide]
#   PORT is the board device, for example /dev/ttyACM1. Symlinks under
#   /dev/serial/by-id/ resolve to the node the container receives.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

die() {
  echo "capture-tutorial-shots: cannot reach shot $1: $2" >&2
  exit "${3:-3}"
}

PORT=""
OUT=""
SKIP_IDE=0
IDE_HOME=""
ZIP=""
while [ $# -gt 0 ]; do
  case $1 in
    --out) [ $# -ge 2 ] || { echo "usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide] [--ide-home DIR] [--zip FILE]" >&2; exit 2; }; OUT=$2; shift 2 ;;
    --skip-ide) SKIP_IDE=1; shift ;;
    --ide-home) [ $# -ge 2 ] || { echo "usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide] [--ide-home DIR] [--zip FILE]" >&2; exit 2; }; IDE_HOME=$2; shift 2 ;;
    --zip) [ $# -ge 2 ] || { echo "usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide] [--ide-home DIR] [--zip FILE]" >&2; exit 2; }; ZIP=$2; shift 2 ;;
    -h|--help) echo "usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide] [--ide-home DIR] [--zip FILE]"; exit 0 ;;
    -*) echo "capture-tutorial-shots: unknown flag $1" >&2; exit 2 ;;
    *) [ -z "$PORT" ] || { echo "capture-tutorial-shots: one device at a time, got $PORT then $1" >&2; exit 2; }; PORT=$1; shift ;;
  esac
done
[ -n "$PORT" ] || { echo "usage: capture-tutorial-shots.sh PORT [--out DIR] [--skip-ide] [--ide-home DIR] [--zip FILE]" >&2; echo "capture-tutorial-shots: PORT is required, for example PORT=/dev/ttyACM1" >&2; exit 2; }
if [ -L "$PORT" ]; then
  resolved=$(readlink -f "$PORT")
  [ -n "$resolved" ] && PORT=$resolved
fi
[ -e "$PORT" ] || { echo "capture-tutorial-shots: no device at $PORT" >&2; echo "plug the board in, then take its port from /dev/serial/by-id/" >&2; exit 2; }
[ -c "$PORT" ] || die "07-topic-list" "$PORT names no character device, so no container can take it"
[ -n "$OUT" ] || OUT="$root/docs/images/tutorial/raw"
mkdir -p "$OUT" || exit 1

SCRATCH=${R2S_CACHE_DIR:-$HOME/.cache/ros2serial}/tutorial-shots-$$
mkdir -p "$SCRATCH" || exit 1

XVFB_PID=""
IDE_PID=""
TERM_PID=""
BUS_PID=""
DOCKER_NAME="cap-tut-$$"
DISPLAY_NUM=""

cleanup() {
  [ -z "${DOCKER_NAME:-}" ] || docker stop "$DOCKER_NAME" >/dev/null 2>&1 || true
  [ -z "${TERM_PID:-}" ] || kill "$TERM_PID" 2>/dev/null || true
  if [ -n "${DISPLAY_NUM:-}" ] && [ -n "${SCRATCH:-}" ] && [ -f "$SCRATCH/xtest.py" ]; then
    DISPLAY=:$DISPLAY_NUM python3 "$SCRATCH/xtest.py" close Terminal >/dev/null 2>&1 || true
  fi
  [ -z "${BUS_PID:-}" ] || kill "$BUS_PID" 2>/dev/null || true
  [ -z "${IDE_PID:-}" ] || { kill "$IDE_PID" 2>/dev/null; sleep 2; kill -9 "$IDE_PID" 2>/dev/null; } || true
  [ -z "${XVFB_PID:-}" ] || { kill "$XVFB_PID" 2>/dev/null; sleep 1; kill -9 "$XVFB_PID" 2>/dev/null; } || true
}
trap cleanup EXIT

need() {
  command -v "$1" >/dev/null 2>&1 || die "$2" "needs $1 on PATH" 3
}

# The library zip the tutorial installs, from the repository bundle task.
if [ -z "$ZIP" ]; then
  need make 01-zip-menu "needs make on PATH"
  make -C "$root" exec CMD="bash scripts/build-release-artifacts.sh --out $SCRATCH/dist" || die "01-zip-menu" "the bundle task failed"
  ZIP=$(ls "$SCRATCH"/dist/ros2serial-arduino-*.zip 2>/dev/null | head -1)
  [ -n "$ZIP" ] || die "01-zip-menu" "the bundle task built no zip"
fi
[ -f "$ZIP" ] || die "01-zip-menu" "no zip at $ZIP"

# The X test driver: keys, mouse and window lookup through ctypes, using
# only libX11 and libXtst, which the IDE needs. Written out at runtime so
# the capture stays one script.
cat >"$SCRATCH/xtest.py" <<'PYEOF'
#!/usr/bin/env python3
"""Drive the headless IDE through the X test extension, no new deps."""
import ctypes
import sys
import time

x11 = ctypes.CDLL("libX11.so.6")
xtst = ctypes.CDLL("libXtst.so.6")
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XKeysymToKeycode.restype = ctypes.c_uint
x11.XStringToKeysym.restype = ctypes.c_ulong
display = x11.XOpenDisplay(None)
assert display, "no display"
XTestFakeKeyEvent = xtst.XTestFakeKeyEvent
XTestFakeKeyEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
XTestFakeButtonEvent = xtst.XTestFakeButtonEvent
XTestFakeButtonEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
XTestFakeMotionEvent = xtst.XTestFakeMotionEvent
XTestFakeMotionEvent.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_ulong]
x11.XFlush.argtypes = [ctypes.c_void_p]
x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XStringToKeysym.argtypes = [ctypes.c_char_p]


def _sync():
    x11.XFlush(display)
    time.sleep(0.05)


def keycode(sym):
    """The keycode for a keysym name such as 'a', 'Return' or 'F10'."""
    code = x11.XKeysymToKeycode(display, x11.XStringToKeysym(sym.encode()))
    assert code, f"no keycode for {sym}"
    return code


def tap(name, hold=()):
    """Press and release one key, optionally held with modifiers."""
    for mod in hold:
        XTestFakeKeyEvent(display, keycode(mod), True, 0)
    _sync()
    XTestFakeKeyEvent(display, keycode(name), True, 0)
    _sync()
    XTestFakeKeyEvent(display, keycode(name), False, 0)
    _sync()
    for mod in reversed(hold):
        XTestFakeKeyEvent(display, keycode(mod), False, 0)
    _sync()


_SHIFTED = {
    "~": "grave", "!": "1", "@": "2", "#": "3", "$": "4", "%": "5",
    "^": "6", "&": "7", "*": "8", "(": "9", ")": "0", "_": "minus",
    "+": "equal", "{": "bracketleft", "}": "bracketright",
    "|": "backslash", ":": "semicolon", '"': "apostrophe",
    "<": "comma", ">": "period", "?": "slash",
}

_PLAIN = {
    " ": "space", "-": "minus", "=": "equal", "[": "bracketleft",
    "]": "bracketright", "\\": "backslash", ";": "semicolon",
    "'": "apostrophe", "`": "grave", ",": "comma", ".": "period",
    "/": "slash",
}


def text(value, delay=0.03):
    """Type printable text through keysyms, shifting where needed."""
    for char in value:
        if char == " ":
            tap("space")
        elif char.isupper() or char in _SHIFTED:
            XTestFakeKeyEvent(display, keycode("Shift_L"), True, 0)
            _sync()
            tap(char.lower() if char.isupper() else _SHIFTED[char])
            XTestFakeKeyEvent(display, keycode("Shift_L"), False, 0)
            _sync()
        elif char.isalnum():
            tap(char.lower())
        else:
            tap(_PLAIN[char])
        time.sleep(delay)


def click(x, y, button=1):
    """Move to root coordinates and click."""
    XTestFakeMotionEvent(display, -1, x, y, 0)
    _sync()
    XTestFakeButtonEvent(display, button, True, 0)
    _sync()
    XTestFakeButtonEvent(display, button, False, 0)
    _sync()


def move(x, y):
    """Move the pointer to root coordinates."""
    XTestFakeMotionEvent(display, -1, x, y, 0)
    _sync()
PYEOF

cat >>"$SCRATCH/xtest.py" <<'PYEOF'


class _XWindowAttributes(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_int), ("y", ctypes.c_int),
        ("width", ctypes.c_int), ("height", ctypes.c_int),
        ("border_width", ctypes.c_int), ("depth", ctypes.c_int),
        ("visual", ctypes.c_void_p), ("root", ctypes.c_ulong),
        ("class_", ctypes.c_int), ("bit_gravity", ctypes.c_int),
        ("win_gravity", ctypes.c_int), ("backing_store", ctypes.c_int),
        ("backing_planes", ctypes.c_ulong), ("backing_pixel", ctypes.c_ulong),
        ("save_under", ctypes.c_int), ("colormap", ctypes.c_ulong),
        ("map_installed", ctypes.c_int), ("map_state", ctypes.c_int),
        ("all_event_masks", ctypes.c_long), ("your_event_mask", ctypes.c_long),
        ("do_not_propagate_mask", ctypes.c_long),
        ("override_redirect", ctypes.c_int), ("screen", ctypes.c_void_p),
    ]


x11.XQueryTree.restype = ctypes.c_int
x11.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                           ctypes.POINTER(ctypes.c_ulong),
                           ctypes.POINTER(ctypes.c_ulong),
                           ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
                           ctypes.POINTER(ctypes.c_uint)]
x11.XFetchName.restype = ctypes.c_int
x11.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                           ctypes.POINTER(ctypes.c_char_p)]
x11.XGetWindowProperty.restype = ctypes.c_int
x11.XFree.argtypes = [ctypes.c_void_p]
x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XDestroyWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XMoveResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                  ctypes.c_int, ctypes.c_int,
                                  ctypes.c_uint, ctypes.c_uint]


def _children(window):
    root = ctypes.c_ulong()
    parent = ctypes.c_ulong()
    kids = ctypes.POINTER(ctypes.c_ulong)()
    count = ctypes.c_uint()
    found = []
    if x11.XQueryTree(display, window, ctypes.byref(root), ctypes.byref(parent),
                      ctypes.byref(kids), ctypes.byref(count)):
        for i in range(count.value):
            found.append(kids[i])
        if kids:
            x11.XFree(kids)
    return found


def find_window(title_part):
    """The largest root child whose WM or NetWM title contains title_part."""
    root = x11.XDefaultRootWindow(display)
    netname = x11.XInternAtom(display, b"_NET_WM_NAME", False)
    utf8 = x11.XInternAtom(display, b"UTF8_STRING", False)
    candidates = []
    for kid in _children(root):
        titles = []
        name = ctypes.c_char_p()
        if x11.XFetchName(display, kid, ctypes.byref(name)) and name.value:
            titles.append(name.value.decode("utf-8", "replace"))
            x11.XFree(name)
        atype, afmt = ctypes.c_ulong(), ctypes.c_int()
        nitems, rest, prop = ctypes.c_ulong(), ctypes.c_ulong(), ctypes.c_void_p()
        if x11.XGetWindowProperty(display, kid, netname, 0, 1024, False, utf8,
                                  ctypes.byref(atype), ctypes.byref(afmt),
                                  ctypes.byref(nitems), ctypes.byref(rest),
                                  ctypes.byref(prop)) == 0 and prop.value:
            titles.append(ctypes.string_at(prop.value, nitems.value).decode("utf-8", "replace"))
            x11.XFree(prop)
        for title in titles:
            if title_part.lower() in title.lower():
                candidates.append((kid, title))
    best, best_title, best_area = None, "", -1
    for kid, title in candidates:
        attrs = _XWindowAttributes()
        x11.XGetWindowAttributes(display, kid, ctypes.byref(attrs))
        area = attrs.width * attrs.height
        if area > best_area:
            best, best_title, best_area = kid, title, area
    return best, best_title


def geometry(window):
    """Absolute geometry of a window as (x, y, w, h)."""
    attrs = _XWindowAttributes()
    x11.XGetWindowAttributes(display, window, ctypes.byref(attrs))
    root = x11.XDefaultRootWindow(display)
    dx, dy, child = ctypes.c_int(), ctypes.c_int(), ctypes.c_ulong()
    x11.XTranslateCoordinates(display, window, root, 0, 0,
                              ctypes.byref(dx), ctypes.byref(dy), ctypes.byref(child))
    return dx.value, dy.value, attrs.width, attrs.height
PYEOF

cat >>"$SCRATCH/xtest.py" <<'PYEOF'


def _cmd_focus(title_part):
    window, title = find_window(title_part)
    assert window, f"no window matching {title_part!r}"
    x11.XRaiseWindow(display, window)
    _sync()
    x11.XSetInputFocus(display, window, 1, 0)
    _sync()
    print(f"focused {window:#x} {title}")


if __name__ == "__main__":
    x11.XSetInputFocus.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong]
    action = sys.argv[1]
    if action == "tap":
        tap(sys.argv[2])
    elif action == "combo":
        tap(sys.argv[3], hold=(sys.argv[2],))
    elif action == "text":
        text(sys.argv[2])
    elif action == "click":
        click(int(sys.argv[2]), int(sys.argv[3]))
    elif action == "move":
        move(int(sys.argv[2]), int(sys.argv[3]))
    elif action == "sleep":
        time.sleep(float(sys.argv[2]))
    elif action == "focus":
        _cmd_focus(sys.argv[2])
    elif action == "geom":
        window, title = find_window(sys.argv[2])
        print(window and f"{window:#x} {title} {geometry(window)}" or "not found")
    elif action == "rect":
        window, title = find_window(sys.argv[2])
        assert window, f"no window matching {sys.argv[2]!r}"
        x, y, w, h = geometry(window)
        print(f"{w}x{h}+{x}+{y}")
    elif action == "resize":
        window, title = find_window(sys.argv[2])
        assert window, f"no window matching {sys.argv[2]!r}"
        x11.XMoveResizeWindow(display, window, int(sys.argv[3]), int(sys.argv[4]),
                              int(sys.argv[5]), int(sys.argv[6]))
        _sync()
        print(f"resized {window:#x} to {geometry(window)}")
    elif action == "rectid":
        window = int(sys.argv[2], 16)
        x, y, w, h = geometry(window)
        assert w > 100 and h > 100, f"window {sys.argv[2]} has no frame yet"
        print(f"{w}x{h}+{x}+{y}")
    elif action == "list":
        root = x11.XDefaultRootWindow(display)
        for kid in _children(root):
            name = ctypes.c_char_p()
            title = ""
            if x11.XFetchName(display, kid, ctypes.byref(name)) and name.value:
                title = name.value.decode("utf-8", "replace")
                x11.XFree(name)
            print(f"{kid:#x} {title} {geometry(kid)}")
    elif action == "close":
        window, title = find_window(sys.argv[2])
        if window:
            x11.XDestroyWindow(display, window)
            _sync()
            print(f"closed {window:#x} {title}")
        else:
            print(f"no window matching {sys.argv[2]!r}")
PYEOF

IDE_APP=${R2S_IDE_APP:-$HOME/.cache/korapy/arduino-ide/squashfs-root/arduino-ide}

need Xvfb ide-window "needs Xvfb on PATH"
need import ide-window "needs ImageMagick import on PATH"
need convert ide-window "needs ImageMagick convert on PATH"
need compare ide-window "needs ImageMagick compare on PATH"
need python3 ide-window "needs python3 on PATH"
need gnome-terminal topic-list "needs gnome-terminal on PATH"
need dbus-daemon topic-list "needs dbus-daemon on PATH"
need docker topic-list "needs docker on PATH"

for d in 99 100 101 102 103 104 105 106 107 108 109; do
  [ -e "/tmp/.X$d-lock" ] || { DISPLAY_NUM=$d; break; }
done
[ -n "$DISPLAY_NUM" ] || die "ide-window" "no free display between :99 and :109"
export DISPLAY=:$DISPLAY_NUM
Xvfb :$DISPLAY_NUM -screen 0 1280x900x24 >"$SCRATCH/xvfb.log" 2>&1 &
XVFB_PID=$!
sleep 2
kill -0 "$XVFB_PID" 2>/dev/null || die "ide-window" "Xvfb would not start, see $SCRATCH/xvfb.log"

xt() { DISPLAY=:$DISPLAY_NUM python3 "$SCRATCH/xtest.py" "$@"; }
shot() { DISPLAY=:$DISPLAY_NUM import -window "$1" "$OUT/$2"; }

if [ "$SKIP_IDE" -eq 0 ]; then
  [ -x "$IDE_APP" ] || die "ide-window" "no IDE at $IDE_APP"
  [ -n "$IDE_HOME" ] || IDE_HOME=$(mktemp -d "${R2S_CACHE_DIR:-$HOME/.cache/ros2serial}/ide-home-XXXXXX")
  mkdir -p "$IDE_HOME" || die "ide-window" "cannot create $IDE_HOME"
  export HOME="$IDE_HOME"
  cp "$ZIP" "$IDE_HOME/" || die "02-library-listed" "cannot stage the zip in $IDE_HOME"
  "$IDE_APP" --no-sandbox --no-first-run-anyway >"$SCRATCH/ide.log" 2>&1 &
  IDE_PID=$!

  echo "capture-tutorial-shots: waiting for the IDE window"
  for _ in $(seq 1 90); do
    grep -q "0x" < <(xt geom "Arduino IDE" 2>/dev/null) && break
    kill -0 "$IDE_PID" 2>/dev/null || die "ide-window" "the IDE exited during startup, see $SCRATCH/ide.log"
    sleep 2
  done
  grep -q "0x" < <(xt geom "Arduino IDE" 2>/dev/null) || die "ide-window" "the IDE showed no window in 180 s"
  echo "capture-tutorial-shots: waiting for the first-run platform install"
  for _ in $(seq 1 150); do
    [ -d "$IDE_HOME/.arduino15/packages/arduino/hardware/avr" ] && break
    sleep 2
  done
  [ -d "$IDE_HOME/.arduino15/packages/arduino/hardware/avr" ] || die "ide-window" "the AVR platform never installed"
  sleep 5
  xt resize "Arduino IDE" 0 20 1280 860 || die "ide-window" "the IDE window would not resize"
  RECT=$(xt rect "Arduino IDE" 2>/dev/null) || die "ide-window" "the IDE window vanished"
  sleep 2
  IDE_WIN=$(xt geom "Arduino IDE" | awk '{print $1}')
  shot_root() { DISPLAY=:$DISPLAY_NUM import -window root -crop "$RECT" "$1"; }
  menu_opened() {
    diff=$(compare -metric RMSE "$1" "$2" null: 2>&1 | awk '{print $1}')
    [ "$(awk -v d="$diff" 'BEGIN { print (d > 5) }')" = "1" ]
  }
  echo "capture-tutorial-shots: waiting for the first-run installs to settle"
  quiet=0
  for _ in $(seq 1 120); do
    before=$(grep -cE "Starting download|Installing (tool|library)" "$SCRATCH/ide.log" 2>/dev/null || true)
    sleep 5
    after=$(grep -cE "Starting download|Installing (tool|library)" "$SCRATCH/ide.log" 2>/dev/null || true)
    if [ "$before" = "$after" ]; then
      quiet=$((quiet + 1))
      [ "$quiet" -ge 4 ] && break
    else
      quiet=0
    fi
  done
  [ "$quiet" -ge 4 ] || die "ide-window" "the first-run installs never settled"
  sleep 5
  menu_shot() {
    tries=0
    if [ -n "${MENU_RECT:-}" ]; then
      rect=$MENU_RECT
    else
      rect=$(xt rect "$1" 2>/dev/null) || die "$3" "the IDE window vanished"
    fi
    RECT=$rect
    while [ "$tries" -lt 3 ]; do
      DISPLAY=:$DISPLAY_NUM import -window root -crop "$rect" "$OUT/$2"
      mean=$(convert "$OUT/$2" -crop 500x400+60+10 -format "%[fx:mean]" info: 2>/dev/null || echo 0)
      [ "$(awk -v m="$mean" 'BEGIN { print (m > 0.5) }')" = "1" ] && return 0
      tries=$((tries + 1))
      sleep 3
    done
    die "$3" "the menu never painted, see $OUT/$2"
  }
  [ -n "$IDE_WIN" ] || die "ide-window" "the IDE window vanished"

  echo "capture-tutorial-shots: shot 01-zip-menu"
  xt focus "Arduino IDE" >/dev/null
  xt click 93 34
  sleep 1
  xt move 150 310
  sleep 2
  menu_shot "Arduino IDE" 01-zip-menu.png 01-zip-menu
  BEFORE_WIN=$(xt list 2>/dev/null | awk '{print $1}')
  xt click 400 358
  echo "capture-tutorial-shots: waiting for the zip dialog"
  DLG=""
  for _ in $(seq 1 20); do
    DLG=$(xt list 2>/dev/null | awk -v before="$BEFORE_WIN" -v ide="$IDE_WIN" '
      BEGIN { split(before, old); for (i in old) seen[old[i]] = 1 }
      { id = $1; if (!(id in seen) && id != ide) print id }' | head -1)
    [ -n "$DLG" ] && break
    sleep 1
  done
  [ -n "${DLG:-}" ] || die "02-library-listed" "Add .ZIP Library opened no dialog"
  sleep 1
  xt click 350 112
  sleep 1
  xt tap Return
  echo "capture-tutorial-shots: waiting for the library install"
  for _ in $(seq 1 45); do
    [ -d "$IDE_HOME/Arduino/libraries/ros2serial" ] && break
    sleep 2
  done
  [ -d "$IDE_HOME/Arduino/libraries/ros2serial" ] || die "02-library-listed" "ros2serial never appeared under Arduino/libraries"

  echo "capture-tutorial-shots: shot 02-library-listed"
  xt focus "Arduino IDE" >/dev/null
  xt click 93 34
  sleep 1
  xt move 150 310
  sleep 2
  menu_shot "Arduino IDE" 02-library-listed.png 02-library-listed
  xt tap Escape

  echo "capture-tutorial-shots: dismissing the install toast"
  xt click 1248 712
  sleep 1
  echo "capture-tutorial-shots: opening the tutorial example"
  sketch="$IDE_HOME/Arduino/libraries/ros2serial/examples/tutorial/tutorial.ino"
  [ -f "$sketch" ] || die "03-sketch-open" "no tutorial example at $sketch"
  "$IDE_APP" --no-sandbox "$sketch" >/dev/null 2>&1 || true
  for _ in $(seq 1 30); do
    grep -q "0x" < <(xt geom "tutorial | Arduino" 2>/dev/null) && break
    sleep 2
  done
  grep -q "0x" < <(xt geom "tutorial | Arduino" 2>/dev/null) || die "03-sketch-open" "the tutorial example opened no window"
  xt resize "tutorial | Arduino" 0 20 1280 860 || die "03-sketch-open" "the tutorial window would not resize"
  sleep 4
  TUT_WIN=$(xt geom "tutorial | Arduino" | awk '{print $1}')
  [ -n "$TUT_WIN" ] || die "03-sketch-open" "the tutorial window vanished"
  MENU_RECT=$(xt rectid "$TUT_WIN" 2>/dev/null) || die "03-sketch-open" "the tutorial window has no frame"
  RECT=$MENU_RECT
  echo "capture-tutorial-shots: shot 03-sketch-open"
  xt focus "tutorial | Arduino" >/dev/null
  shot "$TUT_WIN" 03-sketch-open.png

  echo "capture-tutorial-shots: selecting the Mega board and port"
  xt focus "tutorial | Arduino" >/dev/null
  shot_root "$SCRATCH/walk-closed.png"
  xt click 200 66
  sleep 2
  shot_root "$SCRATCH/walk-picker.png"
  menu_opened "$SCRATCH/walk-closed.png" "$SCRATCH/walk-picker.png" \
    || die "04-board-menu" "the board picker never opened"
  xt click 240 120
  sleep 3
  xt tap Escape
  sleep 1
  xt click 138 34
  sleep 2
  shot_root "$SCRATCH/walk-tools.png"
  menu_opened "$SCRATCH/walk-closed.png" "$SCRATCH/walk-tools.png" \
    || die "05-port-menu" "the Tools menu never opened"
  xt move 195 350
  sleep 2
  shot_root "$SCRATCH/walk-port.png"
  menu_opened "$SCRATCH/walk-tools.png" "$SCRATCH/walk-port.png" \
    || die "05-port-menu" "the Port submenu never opened"
  xt click 700 365
  sleep 3
  xt tap Escape
  sleep 1

  echo "capture-tutorial-shots: shot 04-board-menu"
  shot_root "$SCRATCH/closed4.png"
  tries=0
  while [ "$tries" -lt 3 ]; do
    xt click 200 66
    sleep 2
    shot_root "$SCRATCH/check4.png"
    menu_opened "$SCRATCH/closed4.png" "$SCRATCH/check4.png" && break
    tries=$((tries + 1))
    xt tap Escape
    sleep 1
  done
  menu_opened "$SCRATCH/closed4.png" "$SCRATCH/check4.png" \
    || die "04-board-menu" "the board picker never opened"
  menu_shot "tutorial | Arduino" 04-board-menu.png 04-board-menu
  xt tap Escape
  sleep 1

  echo "capture-tutorial-shots: shot 05-port-menu"
  xt click 138 34
  sleep 1
  xt move 195 350
  sleep 2
  menu_shot "tutorial | Arduino" 05-port-menu.png 05-port-menu
  xt tap Escape

  echo "capture-tutorial-shots: uploading the sketch"
  xt focus "tutorial | Arduino" >/dev/null
  shot_root "$SCRATCH/pre-upload.png"
  tries=0
  while [ "$tries" -lt 3 ]; do
    xt click 60 68
    sleep 20
    shot_root "$SCRATCH/check-upload.png"
    menu_opened "$SCRATCH/pre-upload.png" "$SCRATCH/check-upload.png" && break
    kill -0 "$IDE_PID" 2>/dev/null || die "06-upload-done" "the IDE exited during upload"
    tries=$((tries + 1))
  done
  menu_opened "$SCRATCH/pre-upload.png" "$SCRATCH/check-upload.png" \
    || die "06-upload-done" "the upload never started after 3 clicks"
  echo "capture-tutorial-shots: waiting for the firmware to stream"
  python3 - "$PORT" <<'PYEOF' || die "06-upload-done" "the board streamed no bytes in 300 s"
import os
import select
import sys
import termios
import time

port = sys.argv[1]
fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
attrs = termios.tcgetattr(fd)
attrs[0] &= ~(termios.IXON | termios.IXOFF)
attrs[2] &= ~termios.CSTOPB
attrs[2] |= termios.CLOCAL | termios.CREAD
attrs[4] = attrs[5] = termios.B115200
attrs[6][termios.VMIN] = 0
attrs[6][termios.VTIME] = 0
termios.tcsetattr(fd, termios.TCSANOW, attrs)
end = time.time() + 300
while time.time() < end:
    r, _, _ = select.select([fd], [], [], 1)
    if r:
        try:
            chunk = os.read(fd, 256)
        except OSError:
            chunk = b""
        if chunk:
            print(f"firmware streaming: {len(chunk)} bytes", flush=True)
            break
else:
    sys.exit(3)
PYEOF
  sleep 3
  echo "capture-tutorial-shots: shot 06-upload-done"
  xt focus "tutorial | Arduino" >/dev/null
  shot "$TUT_WIN" 06-upload-done.png
fi

CACHE=${R2S_CACHE_DIR:-$HOME/.cache/ros2serial}
B=$CACHE/build$(echo "$root" | tr / -)
if [ ! -f "$B/bridge/install/setup.bash" ]; then
  echo "capture-tutorial-shots: building the bridge workspace"
  make -C "$root" exec CMD='bash scripts/bridge-test.sh --build-only' || die "07-topic-list" "the bridge build failed"
fi
[ -f "$B/bridge/install/setup.bash" ] || die "07-topic-list" "no bridge install at $B/bridge/install"



echo "capture-tutorial-shots: closing the IDE so the bridge owns the port"
kill "$IDE_PID" 2>/dev/null || true
sleep 2
kill -9 "$IDE_PID" 2>/dev/null || true
IDE_PID=""

IMAGE=$(bash "$root/scripts/dev-image-tag.sh")
GROUP=$(stat -c %g "$PORT")
DOMAIN=$((150 + $$ % 50))
MARKERS="$B/cap-markers"
GO="$B/cap-go"
rm -f "$MARKERS" "$GO"

cat >"$B/cap-session.sh" <<SEOF
#!/usr/bin/env bash
set -uo pipefail
set +u
source "/opt/ros/jazzy/setup.bash"
source "$B/bridge/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOMAIN
ros2 launch r2s_bridge r2s_bridge.launch.py port:=$PORT >$B/cap-bridge.log 2>&1 &
BRIDGE_PID=\$!
for _ in \$(seq 1 120); do
  ros2 topic list 2>/dev/null | grep -qx "/count" && break
  sleep 1
done
ros2 topic list 2>/dev/null | grep -qx "/count" || exit 3
echo '\$ ros2 topic list'
ros2 topic list
echo LIST-DONE >>$MARKERS
for _ in \$(seq 1 120); do
  grep -qx GO-ECHO $GO 2>/dev/null && break
  sleep 1
done
grep -qx GO-ECHO $GO 2>/dev/null || exit 3
python3 $root/examples/arduino_tutorial/host_talk.py >$B/cap-host.log 2>&1 &
HOST_PID=\$!
sleep 2
echo '\$ ros2 topic echo /led std_msgs/msg/Bool --once'
timeout 60 ros2 topic echo /led std_msgs/msg/Bool --once || exit 3
echo ECHO-DONE >>$MARKERS
kill \$HOST_PID 2>/dev/null
for _ in \$(seq 1 120); do
  grep -qx GO-STOP $GO 2>/dev/null && break
  sleep 1
done
kill \$BRIDGE_PID 2>/dev/null
exit 0
SEOF
chmod +x "$B/cap-session.sh"

echo "capture-tutorial-shots: starting the shot terminal"
dbus-daemon --session --print-address >"$SCRATCH/bus.addr" 2>"$SCRATCH/bus.log" &
BUS_PID=$!
for _ in $(seq 1 10); do
  [ -s "$SCRATCH/bus.addr" ] && break
  sleep 1
done
[ -s "$SCRATCH/bus.addr" ] || die "07-topic-list" "no private bus address"
DBUS_SESSION_BUS_ADDRESS=$(cat "$SCRATCH/bus.addr")
export DBUS_SESSION_BUS_ADDRESS
docker rm -f "$DOCKER_NAME" >/dev/null 2>&1 || true
gnome-terminal --geometry 110x30 -- bash -c "docker run --rm --name $DOCKER_NAME -i --user $(id -u):$(id -g) --device $PORT --group-add $GROUP -v $root:$root -w $root -v $CACHE:$CACHE -e R2S_BUILD_DIR=$B -e R2S_CACHE_DIR=$CACHE -e ROS_DISTRO=jazzy -e ROS_DOMAIN_ID=$DOMAIN $IMAGE bash $B/cap-session.sh; echo SESSION-EXIT=\$?; exec bash" &
TERM_PID=$!
TERM_WIN=""
for _ in $(seq 1 20); do
  TERM_WIN=$(xt geom Terminal 2>/dev/null | awk '{print $1}')
  [ -n "$TERM_WIN" ] && break
  sleep 1
done
[ -n "$TERM_WIN" ] || die "07-topic-list" "the terminal never appeared"
echo "capture-tutorial-shots: waiting for the topic list"
for _ in $(seq 1 240); do
  grep -qx LIST-DONE "$MARKERS" 2>/dev/null && break
  sleep 1
done
grep -qx LIST-DONE "$MARKERS" 2>/dev/null || die "07-topic-list" "the bridge announced no /count in 240 s"
sleep 2
xt focus Terminal >/dev/null
sleep 1
TERM_WIN=$(xt geom Terminal 2>/dev/null | awk '{print $1}')
echo "capture-tutorial-shots: shot 07-topic-list"
shot "$TERM_WIN" 07-topic-list.png
echo GO-ECHO >>"$GO"
echo "capture-tutorial-shots: waiting for the led echo"
for _ in $(seq 1 120); do
  grep -qx ECHO-DONE "$MARKERS" 2>/dev/null && break
  sleep 1
done
grep -qx ECHO-DONE "$MARKERS" 2>/dev/null || die "08-host-node-led" "the led echo printed no reading in 120 s"
sleep 2
xt focus Terminal >/dev/null
sleep 1
TERM_WIN=$(xt geom Terminal 2>/dev/null | awk '{print $1}')
echo "capture-tutorial-shots: shot 08-host-node-led"
shot "$TERM_WIN" 08-host-node-led.png
echo GO-STOP >>"$GO"
for _ in $(seq 1 30); do
  docker inspect "$DOCKER_NAME" >/dev/null 2>&1 || break
  sleep 2
done
docker stop "$DOCKER_NAME" >/dev/null 2>&1 || true

echo "capture-tutorial-shots: done, raw shots in $OUT"
ls "$OUT"
