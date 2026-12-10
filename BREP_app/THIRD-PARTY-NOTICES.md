# Third-party notices

This repository's own code is governed by [LICENSE.md](LICENSE.md). The
following third-party material is bundled into shipped artifacts.

## Fonts compiled into the application

`brep-app` bundles **five** font faces, and none of them are ours: Inter, which
this repository ships as a file, and four that arrive through a dependency.

### Inter (the interface font)

`BREP_app/assets/fonts/Inter/InterVariable.ttf` is Inter 4.1 by The Inter
Project Authors (https://github.com/rsms/inter), unmodified, under the SIL Open
Font License 1.1. `src/fonts.rs` compiles it in with `include_bytes!` and draws
the interface text (buttons, labels, menus, headings) with it on every
platform, so it is linked into every native binary and every wasm module built
from `BREP_app/`. Its licence text is `assets/fonts/Inter/OFL.txt`, shipped in
the crate beside the font, and is reproduced in full at the end of this
section. This file is compiled into the application and shown in its Info
window, so the notice travels with every binary. The font declares no Reserved
Font Name.

The file in the repository and in the published crate is the upstream file,
byte for byte. When the application loads it, it draws Inter with the line
metrics (ascender, descender, line gap) of the monospace face, so a row of
interface text is as tall as a row of monospace text; no glyph, advance or
name is changed, and no modified font file is written or distributed.

### The four faces of `epaint_default_fonts`

The `BrepIcons.ttf` icon face this repository used to carry was retired when
every icon became inline SVG artwork (`BREP_app/assets/glyphs/`, compiled into
`src/icons.rs` by `build.rs`), so an icon character is now only a key into that
catalog, never something a font renders. The four faces arrive through
`eframe`'s `default_fonts` feature, which pulls `epaint_default_fonts` — a
crate whose entire contents are four `include_bytes!` constants, so those faces
are linked into every native binary and every wasm module built from
`BREP_app/` whether or not the UI ends up drawing with them.

| Font | File | License | Notice text |
| --- | --- | --- | --- |
| Ubuntu Light | `Ubuntu-Light.ttf` (via `epaint_default_fonts`) | Ubuntu Font Licence 1.0 | `fonts/UFL.txt` in that crate |
| Noto Emoji | `NotoEmoji-Regular.ttf` (via `epaint_default_fonts`) | SIL Open Font License 1.1 | `fonts/OFL.txt` in that crate |
| Hack | `Hack-Regular.ttf` (via `epaint_default_fonts`) | MIT (Source Foundry), over public-domain DejaVu and the Bitstream Vera License | `fonts/Hack-Regular.txt` in that crate |
| emoji-icon-font | `emoji-icon-font.ttf` (via `epaint_default_fonts`) | MIT | `fonts/emoji-icon-font-mit-license.txt` in that crate |

Sketch text in `BREP_render` also uses the bundled Ubuntu Light and Hack fonts
to generate saved vector outlines, parsed by `ttf-parser` (MIT OR Apache-2.0).

`epaint_default_fonts` declares its terms as
`(MIT OR Apache-2.0) AND OFL-1.1 AND Ubuntu-font-1.0`. The `AND` is the part
that matters: the OFL-1.1 and Ubuntu-font-1.0 obligations are **not** discharged
by taking the MIT or Apache-2.0 option on the crate's own code — both licences
require their notice to travel with the font. **A binary release of `brep-app`
(the `.exe`, the native binary, or the wasm bundle) must therefore carry the
four notice files listed above**, copied from the `epaint_default_fonts` source
in the Cargo registry. Publishing `BREP_app` to crates.io as source does not
raise this, because the consumer resolves `epaint_default_fonts` from crates.io
with its notice files intact. The generated help site (`BREP_docs`, run by
`./build.sh app` into `BREP_app/web/help/`) reproduces those four notice texts
on its *Third-party crate licences* page, read from the `epaint_default_fonts`
package at build time, so the wasm bundle served together with `web/help/`
carries them; a native binary shipped on its own still needs the files beside it.

Tree, table and list rows, numbers, code and canvas text are drawn with Hack on
every platform, and the other three faces draw the characters Hack and Inter
have no glyph for. On native, the operating system's default monospace font,
located and read at runtime via fontconfig, is the last fallback for a
character none of the five has; it is not bundled or redistributed.

### Liberation Sans and Liberation Mono (the project workspace's Markdown)

The project workspace (`BREP_workspace`, compiled into native brep-app with the
default `workspace` feature and into its browser client) compiles in six
Liberation faces with `include_bytes!` for Markdown notes and canvas text:
Sans Regular, Bold, Italic and Bold Italic, and Mono Regular and Bold, from the
Liberation Fonts project (https://github.com/liberationfonts), unmodified, under
the SIL Open Font License 1.1. Their licence text is
`BREP_workspace/assets/fonts/Liberation-LICENSE`, which must ship with a binary
that contains them.

### egui_software_backend (vendored)

`BREP_workspace/vendor/egui_software_backend` is egui_software_backend 0.0.3
(https://github.com/emilk/egui_software_backend), MIT OR Apache-2.0, cut to its
CPU rasteriser and moved to egui 0.35, because upstream has no egui 0.35
release. The project workspace renders board exports with it. Its licence texts
are in that directory (`LICENSE-MIT`, `LICENSE-APACHE`).

### Inter licence text

```text
Copyright (c) 2016 The Inter Project Authors (https://github.com/rsms/inter)

This Font Software is licensed under the SIL Open Font License, Version 1.1.
This license is copied below, and is also available with a FAQ at:
http://scripts.sil.org/OFL

-----------------------------------------------------------
SIL OPEN FONT LICENSE Version 1.1 - 26 February 2007
-----------------------------------------------------------

PREAMBLE
The goals of the Open Font License (OFL) are to stimulate worldwide
development of collaborative font projects, to support the font creation
efforts of academic and linguistic communities, and to provide a free and
open framework in which fonts may be shared and improved in partnership
with others.

The OFL allows the licensed fonts to be used, studied, modified and
redistributed freely as long as they are not sold by themselves. The
fonts, including any derivative works, can be bundled, embedded,
redistributed and/or sold with any software provided that any reserved
names are not used by derivative works. The fonts and derivatives,
however, cannot be released under any other type of license. The
requirement for fonts to remain under this license does not apply
to any document created using the fonts or their derivatives.

DEFINITIONS
"Font Software" refers to the set of files released by the Copyright
Holder(s) under this license and clearly marked as such. This may
include source files, build scripts and documentation.

"Reserved Font Name" refers to any names specified as such after the
copyright statement(s).

"Original Version" refers to the collection of Font Software components as
distributed by the Copyright Holder(s).

"Modified Version" refers to any derivative made by adding to, deleting,
or substituting -- in part or in whole -- any of the components of the
Original Version, by changing formats or by porting the Font Software to a
new environment.

"Author" refers to any designer, engineer, programmer, technical
writer or other person who contributed to the Font Software.

PERMISSION AND CONDITIONS
Permission is hereby granted, free of charge, to any person obtaining
a copy of the Font Software, to use, study, copy, merge, embed, modify,
redistribute, and sell modified and unmodified copies of the Font
Software, subject to the following conditions:

1) Neither the Font Software nor any of its individual components,
in Original or Modified Versions, may be sold by itself.

2) Original or Modified Versions of the Font Software may be bundled,
redistributed and/or sold with any software, provided that each copy
contains the above copyright notice and this license. These can be
included either as stand-alone text files, human-readable headers or
in the appropriate machine-readable metadata fields within text or
binary files as long as those fields can be easily viewed by the user.

3) No Modified Version of the Font Software may use the Reserved Font
Name(s) unless explicit written permission is granted by the corresponding
Copyright Holder. This restriction only applies to the primary font name as
presented to the users.

4) The name(s) of the Copyright Holder(s) or the Author(s) of the Font
Software shall not be used to promote, endorse or advertise any
Modified Version, except to acknowledge the contribution(s) of the
Copyright Holder(s) and the Author(s) or with their explicit written
permission.

5) The Font Software, modified or unmodified, in part or in whole,
must be distributed entirely under this license, and must not be
distributed under any other license. The requirement for fonts to
remain under this license does not apply to any document created
using the Font Software.

TERMINATION
This license becomes null and void if any of the above conditions are
not met.

DISCLAIMER
THE FONT SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO ANY WARRANTIES OF
MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT
OF COPYRIGHT, PATENT, TRADEMARK, OR OTHER RIGHT. IN NO EVENT SHALL THE
COPYRIGHT HOLDER BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
INCLUDING ANY GENERAL, SPECIAL, INDIRECT, INCIDENTAL, OR CONSEQUENTIAL
DAMAGES, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
FROM, OUT OF THE USE OR INABILITY TO USE THE FONT SOFTWARE OR FROM
OTHER DEALINGS IN THE FONT SOFTWARE.
```

## KiCad libraries fetched on demand (not bundled)

Parts from the KiCad libraries, CC-BY-SA 4.0 with the KiCad exception
(<https://www.kicad.org/libraries/license/>).

Insert component's **KiCad libraries (online)** source fetches one part at a time,
when the user picks it, from KiCad's official repositories
(<https://gitlab.com/kicad/libraries>: `kicad-symbols`, `kicad-footprints`,
`kicad-packages3D`) at a pinned release tag (10.0.8 by default). No KiCad library file
is bundled with the application, its packages or its website, and none is mirrored or
relayed by this project's servers. What a user fetched is kept in that user's own cache
(`<app config>/kicad-library/on-demand/`), which Settings › Assemblies › Part libraries
clears. The **Installed KiCad libraries** source reads the user's own KiCad install.

The KiCad libraries are licensed under CC-BY-SA 4.0 with this exception (from each
repository's `LICENSE.md`, read 2026-12-06): "To the extent that the creation of
electronic designs that use 'Licensed Material' can be considered to be 'Adapted
Material', then the copyright holder waives article 3 of the license with respect to
these designs and any generated files which use data provided as part of the 'Licensed
Material'." A part made from them carries its source (repository, tag, files) and this
license note in its part attributes (`Source`, `License`).

## PLM frontend vendor bundles

The PLM server embeds self-hosted TOAST UI Editor 3.2.2 JavaScript/CSS and
DOMPurify 3.4.16 JavaScript. TOAST UI Editor is distributed under the MIT licence;
DOMPurify offers Apache-2.0 OR MPL-2.0, and this distribution uses Apache-2.0.
The TOAST UI browser bundle also retains its embedded third-party copyright and
licence notices, including its DOMPurify 2.3.3 dependency.

Full licence texts are shipped at `BREP_plm/web/vendor/TOAST-UI-LICENSE` and
`BREP_plm/web/vendor/DOMPurify-LICENSE`; `versions.json` records pinned versions
and SHA-256 hashes. The production frontend modules are project-owned source.

## Rust crate dependencies

Verified with `cargo metadata --format-version 1` on 2026-09-09 against the
`BREP_app` graph (the superset — it resolves the kernel, gizmos, render,
reconstruction, RANSAC and MCP-core crates plus every registry dependency of all
of them, across every target and including dev-dependencies).

- **488 packages** in the `BREP_app` graph, 481 of them third-party; **83** in
  the `BREP_kernel` graph, 82 third-party.
- **Zero** packages carry a copyleft-only licence. Every non-repo package is
  usable under a permissive term: 238 `MIT OR Apache-2.0`, 93 `MIT`, 36
  `Apache-2.0 OR MIT`, 18 `Unicode-3.0` (the ICU4X family), 15 `MIT/Apache-2.0`,
  12 `Apache-2.0`, and a long tail of Zlib / ISC / BSD / Unlicense / BSL-1.0 /
  CC0-1.0 / CDLA-Permissive-2.0.
- Three packages offer a copyleft term **as one option among others**, and the
  permissive option is taken in each case: `self_cell` (`Apache-2.0 OR
  GPL-2.0-only`) and `r-efi` ×2 (`MIT OR Apache-2.0 OR LGPL-2.1-or-later`).
- **Four** packages use `AND` in their licence expression — the packages whose
  obligation cannot be satisfied by picking one term. Every one of them is a
  normal (not dev-only) dependency of `BREP_app`:

| Package | Expression | Reached through | Present in |
| --- | --- | --- | --- |
| `epaint_default_fonts` | `(MIT OR Apache-2.0) AND OFL-1.1 AND Ubuntu-font-1.0` | `egui` / `eframe` | native + wasm |
| `unicode-ident` | `(MIT OR Apache-2.0) AND Unicode-3.0` | `wgpu` → `naga` | native + wasm |
| `ring` | `Apache-2.0 AND ISC` | `ureq` → `rustls` | native only |
| `dpi` | `Apache-2.0 AND MIT` | `eframe` → `winit` | native only |

  Only `epaint_default_fonts` conjoins *font* licences, which is why it gets the
  table above; the other three impose ordinary permissive-notice obligations, so
  a binary release must ship each of those crates' own licence texts alongside
  the four font notices. In the `BREP_kernel` graph `unicode-ident` is the sole
  `AND` expression; it arrives through the kernel's unconditional `wasm-bindgen`
  dependency (`wasm-bindgen` → `wasm-bindgen-shared`), so it is linked on every
  target the kernel builds for, not only wasm.
- Every `BREP*` package itself declares no SPDX `license`; they carry
  `license-file = "LICENSE.md"`, which is this repository's own non-standard
  licence. Automated scanners will report them as unknown rather than permissive.

SpaceMouse / Spaceball input (2026-11-17, feature `spacemouse`, native only)
added `hidapi` (MIT), `nix` (MIT) and `basic-udev` (MIT OR Apache-2.0): no
`AND` expression and nothing in the wasm bundle. The WebHID shim
(`web/spacemouse.js`) is project code; it was written from the HID report
layout, not copied from any example.

The desktop help download (2026-11-27, `src/help_local.rs`, native only) added
`tar` (MIT OR Apache-2.0) and its `filetime` (MIT/Apache-2.0), with tar's
`xattr` default off; `flate2` was already in the graph. No `AND` expression and
nothing in the wasm bundle.

The remote GUI stream (2026-11-29, `brep-app --stream`, `src/stream/`, native
only, riding the default `mcp` feature) added to the shipped graph: `axum` and
`axum-core` (MIT), `tower` and `tower-layer` (MIT), `tokio-tungstenite` (MIT),
`tungstenite`, `sha1`, `utf-8`, `mime`, `rand`, `rand_core`, `rand_chacha` and
`ppv-lite86` (MIT OR Apache-2.0), `data-encoding` (MIT), `byteorder` (Unlicense
OR MIT), `sync_wrapper` (Apache-2.0), and, for its JPEG tiles, `zune-jpeg` and
`zune-core` (MIT OR Apache-2.0 OR Zlib). One `AND` expression: **`matchit`**
(`MIT AND BSD-3-Clause`, axum's router), an ordinary permissive-notice
obligation like `ring`'s: a binary release ships its licence texts. Nothing in
the wasm bundle. The client page and `stream.js` are project code.

The Windows file dialogs (2026-12-05, `src/native_dialog.rs`, Windows only) add
two packages to the shipped `x86_64-pc-windows-gnu` graph of `brep-app` (read with
`cargo tree --target x86_64-pc-windows-gnu -e normal -p rfd`): `rfd` (MIT), default
features off, and the `windows-sys` 0.59 line it uses (MIT OR Apache-2.0); its
`log`, `raw-window-handle` and `windows-targets` 0.52 were already shipped. Not
linked on Linux, macOS or wasm. No `AND` expression.

The project workspace (2026-12-05, crate `BREP_workspace`, compiled into native
`brep-app` by the default `workspace` feature) added to the shipped native graph
(read with `cargo metadata --filter-platform` for `x86_64-unknown-linux-gnu` and
`x86_64-pc-windows-gnu`, the same 32 on both): `ab_glyph`, `ab_glyph_rasterizer` and
`owned_ttf_parser` (Apache-2.0), `blake3` (CC0-1.0 OR Apache-2.0 OR Apache-2.0 WITH
LLVM-exception), `constant_time_eq` (CC0-1.0 OR MIT-0 OR Apache-2.0), `inflections`,
`mime_guess2`, `nu-ansi-term`, `pulldown-cmark` and `pulldown-cmark-escape` (MIT),
`ascii` (Apache-2.0 OR MIT), and `chunked_transfer`, `constify`, `diffy`, `ehttp`,
`glam`, `gltf`, `gltf-derive`, `gltf-json`, `home`, `image-webp`, `lazy_static`,
`markdown-editor-core`, `pdf-writer`, `ron`, `strength_reduce`, `tempfile`,
`tiny_http`, `typeid`, `unicase`, `ureq-proto` and `utf8-zero` (MIT OR Apache-2.0).
No `AND` expression and no copyleft term. The workspace picks files with the app's
own explorer, so neither `rfd` nor `tinyfiledialogs` (zlib-acknowledgement, C code)
is in its native build (the CAD app's Windows build has `rfd`, below). Its browser client (the crate built for wasm32, served by
`brep-app --workspace-serve`; not the CAD app's wasm) adds `rfd` (MIT, the browser's
file input), `wasm-streams` (MIT OR Apache-2.0) and `zlib-rs` (Zlib); its `AND`
expressions are the ones the CAD app already has (`epaint_default_fonts`,
`unicode-ident`, `dpi`). The vendored `egui_software_backend` and the Liberation
fonts are described above.

To regenerate the inventory after a dependency change:

```sh
cargo install cargo-license
cd BREP_app && cargo license
```

(Neither `cargo-license`, `cargo-deny` nor `cargo-about` was installed when the
above was verified; `cargo metadata`'s `license` field was read directly
instead. It reports the same declared expressions those tools consume.)

The counts above are a snapshot. The help site's *Third-party crate licences*
page is generated from `cargo metadata` on every `./build.sh app`, so it lists
the crates actually resolved for the build it ships with, grouped by licence
expression.

## Network endpoints reached by the application

`brep-app` contacts this project's own public services and, for the part library,
KiCad's GitLab. None carries a credential and none is contacted unless the user acts:

- `https://api.step.parts/v1` — the step.parts model library, queried when the
  user opens the Assembly workbench's library panel (`src/panels/step_parts.rs`).
- `https://gitlab.com/api/v4/projects/kicad%2Flibraries%2F<project>/repository/...` —
  KiCad's own library repositories, read only when the user browses or picks a part in
  Insert component's KiCad libraries (online) source (`src/part_library/kicad_online.rs`).
  A request names the file or folder and the release tag, and nothing about the user:
  User-Agent `BREP-part-import`, and in the browser no cookies and no Referer. The
  server and tag are settings (Settings › Assemblies › Part libraries).
- `https://next.brep.io/api/report` — the reports endpoint, POSTed to only when the
  user submits the in-app "Submit Bug" form (`src/panels/bug_report.rs`).
- `https://next.brep.io/public/app/master/web/help-bundle/` — the desktop app's help
  bundle, fetched only when the user presses Help and this version's copy is not yet
  on the machine (`src/help_local.rs`; `BREP_UPDATE_URL` points it elsewhere).
