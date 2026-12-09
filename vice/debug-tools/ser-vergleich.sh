#!/bin/sh
# ser-vergleich.sh - serielle Laufwerke: verhalten sich mehrere VICE-Builds
# gleich? Faehrt dieselben Ablaeufe mit x64sc und vergleicht Takte bis zum
# Ende (Debugcart) und das Image danach (SHA-1).
#
#   ser-vergleich.sh [-c ar6.crt] build1:quelle1[:optionen] build2:quelle2 ...
#     buildN  Build-Verzeichnis (darin src/x64sc, src/c1541)
#     quelleN Quellbaum (darin data/)
#     optionen zusaetzliche Optionen fuer diesen Build, z. B.
#             "-drivestatuslog ds.log" (Gegenprobe: Debug-Werkzeuge
#             eingeschaltet gegen Release-Build)
#     -c      zusaetzlich die Ablaeufe mit AR6 (CRT, die direkt mit
#             Schnelllader startet, z. B. ar60pal-fastload.crt)
#
# Ablaeufe je Laufwerk (1541, 1571 im 1541-Modus, 1571 im 1571-Modus, 1581):
#   kernal: SAVE 91 Bloecke, LOAD, Directory, Scratch, Validate, Format
#   ar6:    SAVE 91 Bloecke mit AR6 (nur mit -c)
# Alle Laeufe frisch gestartet, -seed 1 +autostart-delay-random.
# Erwartung: alle Builds gleich. Abweichung = Fund (oder bewusste Aenderung).
set -u
crt=
while getopts c: o; do
    case $o in c) crt=$OPTARG ;; *) sed -n '2,17p' "$0"; exit 2 ;; esac
done
shift $((OPTIND - 1))
[ $# -ge 2 ] || { sed -n '2,17p' "$0"; exit 2; }
WORK=$(mktemp -d "${TMPDIR:-/tmp}/servgl.XXXXXX")
cd "$WORK"
[ -n "$crt" ] && crt=$(cd "$(dirname "$crt")" && pwd)/$(basename "$crt")

# Testdatei: gueltiges BASIC-Programm (10 REM) mit Programmende, dahinter
# Zufallsbytes. Reine Zufallsbytes haengen BASIC beim Neu-Verketten nach
# einem LOAD auf (und damit den Rest des Tastaturpuffers).
python3 -I -c "import random; r=random.Random(1); h=bytes([1,8, 7,8,10,0,0x8f,0, 0,0]); open('src.prg','wb').write(h+bytes(r.randrange(256) for _ in range(91*254-len(h))))"

# lauf <nr> <build> <quelle> <typ> <modus> <ablauf> [<optionen>]
lauf() {
    n=$1; B=$2; S=$3; typ=$4; modus=$5; ab=$6; extra=${7:-}
    case $typ in 1541) img=d64 ;; 1571) img=d71 ;; 1581) img=d81 ;; esac
    d=$WORK/r$n; mkdir -p "$d"; cd "$d"
    "$B/src/c1541" -format "ziel,z1" $img ziel.$img >/dev/null 2>&1
    pre=
    [ $typ = 1571 ] && [ $modus = 1571 ] && pre='open15,8,15,"u0>m1":close15\n'
    w='fori=1to3000:next:poke55295,0\n'
    cart=
    case $ab in
        kernal) kb="${pre}save\"dst\",8\nload\"dst\",8\nload\"\$\",8\nsave\"zwei\",8\nopen15,8,15,\"s0:zwei\":close15\nopen15,8,15,\"v0\":close15\n$w" ;;
        format) kb="${pre}open15,8,15,\"n0:neu,99\":close15\n$w" ;;
        ar6)    kb="${pre}save\"dst\",8:$w"; cart="-cartcrt $crt" ;;
    esac
    out=$(timeout 600 "$B/src/x64sc" -default -directory "$S/data" -sounddev dummy -warp \
        -seed 1 +autostart-delay-random $cart -debugcart $extra \
        -drive8type $typ -drive8truedrive -8 ziel.$img \
        -autostartprgmode 1 -autoload "$WORK/src.prg" -keybuf-after-load \
        -limitcycles 3000000000 -keybuf "$kb" 2>&1 | grep DBGCART)
    takte=$(echo "$out" | sed -n 's/.*cycles elapsed: //p')
    sha=$(sha1sum ziel.$img | cut -c1-12)
    echo "${takte:-FEHLER} $sha"
    cd "$WORK"
}

ablaeufe="kernal format"
[ -n "$crt" ] && ablaeufe="$ablaeufe ar6"
n=0; diff=0
printf "%-6s %-5s %-7s" Lw Modus Ablauf
for bs in "$@"; do printf " | %-30s" "$(basename "${bs%%:*}")$(case ${bs#*:} in *:*) echo " +";; esac)"; done; echo
for spec in 1541:1541 1571:1541 1571:1571 1581:1581; do
    typ=${spec%%:*}; modus=${spec##*:}
    for ab in $ablaeufe; do
        printf "%-6s %-5s %-7s" $typ $modus $ab
        first=; same=1
        for bs in "$@"; do
            n=$((n + 1))
            rest=${bs#*:}; opt=
            case $rest in *:*) opt=${rest#*:}; rest=${rest%%:*} ;; esac
            r=$(lauf $n "${bs%%:*}" "$rest" $typ $modus $ab "$opt")
            printf " | %-30s" "$r"
            [ -z "$first" ] && first=$r
            [ "$r" = "$first" ] || same=0
        done
        if [ $same = 1 ]; then echo "  gleich"; else echo "  ABWEICHUNG"; diff=1; fi
    done
done
echo "Arbeitsverzeichnis: $WORK"
exit $diff
