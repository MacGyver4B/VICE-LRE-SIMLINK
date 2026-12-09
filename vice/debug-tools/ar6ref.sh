#!/bin/sh
# ar6ref.sh - Referenzlauf: x64sc mit Action Replay 6, echtes Laufwerk,
# SAVE oder LOAD einer Datei, Dauer in Takten und Sekunden, -drivestatuslog.
# Jeder Lauf startet VICE frisch mit neuem Image (Zustand von Rechner und
# Laufwerk bekannt, reproduzierbar).
#
# Aufruf:
#   ar6ref.sh -c ar6.crt [-d 1541|1571|1581] [-m 1541|1571] [-o save|load]
#             [-p datei.prg] [-n blocks] [-f] [-w arbeitsverzeichnis]
#   -c  AR6-CRT, die ohne Menue mit aktivem Schnelllader startet
#       (z. B. ar60m48.crt; die Original-CRT bleibt im Menue stehen)
#   -d  Laufwerk (Vorgabe 1571)
#   -m  Modus der 1571 (Vorgabe 1571: vorher U0>M1; 1541 = ohne)
#   -o  save (Vorgabe) oder load
#   -p  Datei (PRG); ohne -p eine Zufallsdatei mit -n Bloecken (Vorgabe 91)
#   -f  1571: erste Seite vorher voll (Datei landet auf Seite 2)
# Umgebung: VICEBUILD (Build-Verzeichnis), VICESRC (Quelle, fuer data/),
#   SEED (Vorgabe 1), EXTRA (weitere x64sc-Optionen), DSLOG= (ohne Log).
# Reproduzierbar: -seed und +autostart-delay-random sind gesetzt; sonst
# streut die Dauer (Autostart-Zufallsverzoegerung).
#
# Gegenprobe mit unveraendertem VICE (main): gleiche Takte, gleiches
# Verhalten. AR6 gibt READY nicht ueber $A474 aus.
#
# Messung: Takte des C64 vom Kernal-Einsprung SAVE ($FFD8) bzw. LOAD ($FFD5)
# bis zum Ruecksprung in den BASIC-Befehl ($E162 bzw. $E178), per
# Monitor-Breakpoints (aendern die simulierte Zeit nicht, geprueft).
# Nach SAVE laeuft die Emulation noch ~3 s weiter, damit das Laufwerk
# Directory und BAM schreibt (die 1581 tut das erst nach dem Ruecksprung),
# dann Ende ueber die Debugcart. Nicht ueber TI: in
# den gepatchten AR6-Versionen (atomcode, ar60m..) laeuft die Uhr im
# Direktmodus absichtlich zu schnell.
#
# Die Quelldatei wird per -autoload in den Speicher gelegt (kein zweites
# Laufwerk noetig).
set -e

crt=; dtype=1571; mode=1571; op=save; prg=; blocks=91; fill=0; work=
while getopts c:d:m:o:p:n:fw: o; do
    case $o in
        c) crt=$OPTARG ;; d) dtype=$OPTARG ;; m) mode=$OPTARG ;;
        o) op=$OPTARG ;; p) prg=$OPTARG ;; n) blocks=$OPTARG ;;
        f) fill=1 ;; w) work=$OPTARG ;;
        *) sed -n '2,24p' "$0"; exit 2 ;;
    esac
done
[ -n "$crt" ] && [ -f "$crt" ] || { echo "AR6-CRT fehlt (-c)"; exit 2; }
B=${VICEBUILD:?VICEBUILD setzen}; S=${VICESRC:?VICESRC setzen}
X64="$B/src/x64sc"; C1541="$B/src/c1541"
[ -x "$X64" ] || { echo "kein x64sc in $B/src"; exit 2; }
if [ -z "${DSLOG+x}" ]; then
    "$X64" -help 2>&1 | grep -q drivestatuslog || { echo "x64sc ohne -drivestatuslog (headless-Build aus debug-tools noetig; DSLOG= fuer einen Lauf ohne)"; exit 2; }
fi
case $dtype in 1541) img=d64 ;; 1571) img=d71 ;; 1581) img=d81 ;; *) echo "Laufwerk?"; exit 2 ;; esac
[ -z "$work" ] && work=$(mktemp -d)
mkdir -p "$work"; cd "$work"
crt=$(cd "$(dirname "$crt")" && pwd)/$(basename "$crt")

# Quelldatei
if [ -n "$prg" ]; then
    cp "$prg" src.prg
else
    # gueltige BASIC-Zeile "10 REM" + Programmende, dahinter Zufallsbytes
    # (reine Zufallsbytes haengen BASIC beim Verketten nach einem LOAD auf)
    python3 -I -c "import random,sys; n=int(sys.argv[1])*254-2; h=bytes([1,8, 7,8,10,0,0x8f,0, 0,0]); r=random.Random(1); open('src.prg','wb').write(h+bytes(r.randrange(256) for _ in range(n-len(h)+2)))" "$blocks"
fi

# Ziel-Image, frisch
"$C1541" -format "ziel,z1" $img ziel.$img >/dev/null 2>&1
if [ $fill = 1 ]; then
    [ $dtype = 1571 ] || { echo "-f nur mit 1571"; exit 2; }
    python3 -I -c "import os; open('fill.prg','wb').write(bytes([0,16])+os.urandom(664*254-2))"
    "$C1541" -attach ziel.$img -write fill.prg fill >/dev/null 2>&1
fi
if [ $op = load ]; then
    "$C1541" -attach ziel.$img -write src.prg dst >/dev/null 2>&1
fi

# Monitor: Start- und End-Breakpoint, Ende beendet VICE
if [ $op = save ]; then entry=ffd8; ende=e162; fin='r'; else entry=ffd5; ende=e178; fin='r ; q'; fi
cat > mon.cmd <<EOF
break $entry
command 1 "r ; enable 2"
break $ende
command 2 "$fin ; disable 2"
disable 2
EOF

pre=
if [ $dtype = 1571 ] && [ $mode = 1571 ]; then pre='open15,8,15,"u0>m1":close15\n'; fi
if [ $op = save ]; then cmd='save"dst",8:fori=1to3000:next:poke55295,0\n'; else cmd='load"dst",8\n'; fi

rm -f mon.log drivestatus.log
set +e
timeout 600 "$X64" -default -directory "$S/data" -sounddev dummy -warp \
    -seed ${SEED:-1} +autostart-delay-random -debugcart -cartcrt "$crt" -drive8type $dtype -drive8truedrive -8 ziel.$img \
    -autostartprgmode 1 -autoload src.prg -keybuf-after-load \
    -moncommands mon.cmd -monlog -monlogname mon.log \
    ${DSLOG--drivestatuslog drivestatus.log} -limitcycles 2000000000 \
    -exitscreenshot ende.png ${EXTRA:-} -keybuf "$pre$cmd" > vice.log 2>&1
rc=$?
set -e

c1=$(grep -A1 "ADDR" mon.log | grep "^\.;$entry" | awk '{print $NF}' | head -1)
c2=$(grep -A1 "ADDR" mon.log | grep "^\.;$ende" | awk '{print $NF}' | head -1)
if [ -z "$c1" ] || [ -z "$c2" ]; then
    echo "FEHLER: keine Messung (VICE rc=$rc), siehe $work/vice.log, ende.png"; exit 1
fi
ok=nein
if [ $op = save ]; then
    "$C1541" -attach ziel.$img -read dst dst.prg >/dev/null 2>&1 && cmp -s src.prg dst.prg && ok=ja
else
    ok="(LOAD, Inhalt nicht geprueft)"
fi
seiten=$( { [ -f drivestatus.log ] && awk '/track/{print $7}' drivestatus.log | sort -u | tr '\n' ' '; } || true)
awk -v a="$c1" -v b="$c2" -v op=$op -v d=$dtype -v m=$mode -v f=$fill -v ok="$ok" -v s="$seiten" -v w="$work" 'BEGIN{
    t=(b-a); printf "%s %s (Modus %s%s): %d Takte = %.2f s, bytegleich: %s, Seiten im Log: %s\n", op, d, m, (f?", Seite 1 voll":""), t, t/985248, ok, s;
    printf "Dateien: %s (drivestatus.log, mon.log, ende.png)\n", w }'
