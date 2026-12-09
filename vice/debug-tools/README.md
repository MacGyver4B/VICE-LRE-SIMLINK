# debug-tools

Hilfen für die Fehlersuche und für automatische Tests. Sie stecken im
Branch `debug-tools`, der auf `fixes` aufbaut. Entwicklungs-Builds nehmen
`debug-tools` als Grundlage, Release-Builds brauchen ihn nicht.

Vorerst für uns; findet das VICE-Team sie nützlich, soll es sie bekommen.
Deshalb im VICE-Stil (Code und Kommentare englisch) und ohne Abhängigkeit
von unseren Erweiterungen.

Maßgabe: zeitneutral. Kein Werkzeug darf Takte, Alarm-Reihenfolge oder
Zufallswerte der Emulation verändern („Hypervisor-Ebene außerhalb der
Zeiterfassung“). Gegenprobe: `ser-vergleich.sh` mit Release-Build (`fixes`)
gegen Debug-Build (`debug-tools`). Eine Abweichung ist ein Mangel des
Werkzeugs und geht sofort an Stefan.

Alle Hilfen sind ohne Option bzw. Umgebungsvariable abgeschaltet und
kosten dann höchstens eine Zeigerprüfung.

## Im Emulator

| Hilfe | Wo | Wozu |
|---|---|---|
| `-drivestatuslog <datei>` | headless-UI, alle Emulatoren | Laufwerkszustand mit Takt: Spur/Seite, LED, Taktfrequenz (1571), Zone, Fast-Serial-Richtung und -Timer, JAMs, Resets (Rechner, Laufwerk oder beides) |
| `-screenlog`, `-screenlogfull`, `-screenexit` | xpet | Bildschirminhalt als Text, für Tests ohne Screenshots |
| `VICE_MATRIXKEYS="start:r,c;r,c;..."` | xpet | Tasten direkt in der Tastaturmatrix drücken (geht mit jeder CPU, z. B. SuperPET 6809) |

Für `-drivestatuslog` kann eine Erweiterung eine eigene Zeitbasis anmelden
(`drive_statlog_time_fn` in `drive.h`), z. B. simlink: Dann steht in `t=`
dieselbe Zeit wie bei den anderen Teilnehmern.

Resets im Protokoll (die Takte beginnen danach neu):

```
@<clk> reset main ...        nur der Rechner (Laufwerke laufen weiter,
                             z. B. C64 ohne "Reset geht an IEC")
@<clk> reset main+8+9 ...    Rechner und die genannten Laufwerke
@<clk> reset 8 ...           nur das Laufwerk
```

## Skripte

| Skript | Wozu |
|---|---|
| `ar6ref.sh` | Referenzmessung SAVE/LOAD mit Action Replay 6 auf x64sc, bis zur Rückkehr in den Kernal |
| `ser-vergleich.sh` | Serielle Laufwerke (1541, 1571, 1581) über mehrere VICE-Builds vergleichen: Takte bis zum Ende und Image danach |
