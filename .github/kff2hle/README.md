# KFF2 (HLE) im Windows-Build

Im Branch `kff2` (und damit in `all-in-one`). Der gemeinsame Windows-Workflow
(docufolder `vice/ci/windows-gtk3.yml`, im Branch als `simlink-gtk3.yml`)
baut, wenn `src/c64/cart/kff2hle.c` vorhanden ist, vor VICE:

1. den KFF2-Launcher (C64-Code) in einem Linux-Job mit cc65 aus Ubuntu
   (cc65 aus den Quellen stürzt unter MSYS2 ab)
2. unter Windows die Firmware-Bibliothek `libkff2hle.a` aus `MacGyver4B/KungFuFlash2`,
   Stand aus `ref` (Branch oder Commit)
3. VICE mit `--with-kff2hle=<libkff2hle.a>`

Optional `patches/*.patch`: werden auf den KFF2-Stand angewendet, solange
sie dort noch fehlen (schon enthaltene werden übersprungen). Derzeit keine:
0001 (Timer) und 0002 (ctype.h) sind seit 9.12. in KFF2 `hle`
(`5cda5a9`, `be08381`).
