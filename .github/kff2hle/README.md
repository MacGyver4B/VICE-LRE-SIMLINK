# KFF2 (HLE) im Windows-Build

Nur im Branch `lre-simlink-8zoll-KFF2`. Der Workflow `simlink-gtk3.yml`
baut vor VICE:

1. den KFF2-Launcher (C64-Code) in einem Linux-Job mit cc65 aus Ubuntu
   (cc65 aus den Quellen stürzt unter MSYS2 ab)
2. unter Windows die Firmware-Bibliothek `libkff2hle.a` aus `MacGyver4B/KungFuFlash2`,
   Stand aus `ref` (Branch oder Commit)
3. VICE mit `--with-kff2hle=<libkff2hle.a>`

`patches/*.patch` werden auf den KFF2-Stand angewendet, solange sie dort
noch fehlen (schon enthaltene werden übersprungen). Sie gehören in den
KFF2-Branch `hle` und werden von der KFF2-Unterhaltung eingespielt; sobald
sie dort sind, können sie hier gelöscht werden.
