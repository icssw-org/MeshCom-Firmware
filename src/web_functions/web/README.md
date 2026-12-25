# Web GUI assets

The CSS and JavaScript of the node's web GUI live here as plain files:

| File                           | Content                                                  | Boards (with web GUI) |
| ------------------------------ | -------------------------------------------------------- | --------------------- |
| `mc.css`                       | styles of every page                                     | all                   |
| `mc.js`                        | shared page logic                                        | all                   |
| `mcau.js`                      | Auto Update card                                         | ESP32 only            |
| `mcrm.js`                      | Remote management page                                   | all                   |
| `aprs-sym-top.png`, `mcsym.js` | APRS symbol picker: 32 most-used tiles, all symbol names | all boards            |

The firmware does not read these files. It serves gzip copies that are compiled into
`src/web_functions/web_assets.h`.

## After changing a file here

Regenerate the header and commit both:

```bash
uv run --with zopfli python tools/gen_web_assets.py
```

Check whether the header matches the sources (exit code 1 when it is out of date):

```bash
python3 tools/gen_web_assets.py --check
```

The script needs only Python 3 with its standard library. It drops blank lines, full-line `//` comments in JS and
one-line `/* ... */` comments in CSS, compresses
each file with gzip and writes the cache tag (`?v=`) from a hash of the stripped text.

## Rules

- **Never edit `web_assets.h` by hand.** The next run of the script overwrites it.
- **Commit the regenerated header.** The build compiles the header as it is in the repo; it does not run the script.
  A forgotten run means the node serves the old CSS or JS.
- **Comments are almost free.** Full-line `//` comments (JS) and one-line `/* ... */` comments (CSS) do not reach
  the node. Multi-line CSS comments and comments after code do.

## APRS symbol sprites

`aprs-sym-top.png` holds the 32 symbol images used most on the MeshCom map: 192x96 px, 8 tiles of 24 px per row, in
the order of `tools/aprs-symbols/top-symbols.txt`. `mcsym.js` carries the same 32 pairs (`SYMTOP`) and the name of every
symbol of both tables (`SYMN0`, `SYMN1`, index = character code - 33); `gen_web_assets.py` appends it to `mc.js`. A
symbol outside the 32 shows as its code and name. Both files and `../web_sym_top.h` are generated: edit the inputs in
`tools/aprs-symbols/` and run `uv run --with pillow --with zopfli python3 tools/build_sym_assets.py`. Flash cost on every
board is about 8 KB; `tools/tests/test_sym_assets.py` caps it at 10 KB.

- Choice of the 32: MeshMap census 2026-12-13 (2,065 nodes, 2,029 with a symbol); they cover 98.0 % of the nodes.
- Images: aprs-symbols by Heikki Hannikainen OH7LZB and contributors, <https://github.com/hessu/aprs-symbols>, treated
  as CC BY-SA 2.0. The full sheets are kept as tool input in `tools/aprs-symbols/`.
- Names: aprs-symbol-index by OH7LZB, <https://github.com/hessu/aprs-symbol-index>, CC BY-SA 4.0 (`symbols.csv`).
- The picker shows both credit lines under the symbols.
- **Nav icons are CSS masks (IMAGE-SLIM-01).** The page prints `<i class="ic ic-NAME"></i>`; `mc.css` holds `.ic-NAME{--i:url("data:image/svg+xml,...")}` (single-quoted attributes, `#` as `%23`, black strokes and fills: the mask only uses alpha) and `.ic` paints the mask in the text colour. A new icon is one more `.ic-NAME` line before the `.rmrow` block (the Remote page takes the tail of the file from there). The logo art is the background of `#mc_logo`; only the version text is printed.
