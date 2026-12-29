#!/usr/bin/env bash
# README'deki hareketli görüntüleri docs/gorseller altına üretir. Ekran kartı ve ffmpeg gerekir.
#
#   tools/readme-gorselleri.sh [GEÇİCİ_KLASÖR]
set -euo pipefail
cd "$(dirname "$0")/.."
work="${1:-$(mktemp -d)}"
out=docs/gorseller
mkdir -p "$work" "$out"
cargo build --locked -p twin-runner -p twin-viewer

# Görevi önceden koşup kaydeder; oynatma istenen andan başlayabilir.
record() { # ad görev süre
    [ -f "$work/$1.toml" ] || target/debug/twin-runner --mission "missions/$2.toml" --seconds "$3" \
        --record "$work/$1.toml" >/dev/null 2>&1
}

# İki işi yan yana koşar; biri başarısızsa betik durur (çıplak `wait` hatayı yutar).
both() {
    wait "$1"
    wait "$2"
}

# Kareleri çekip kırpar, küçültür ve GIF yapar.
scene() { # ad kayıt kırpma kare_seçimi görüntüleyici_seçenekleri...
    local name=$1 recording=$2 crop=$3 pick=$4
    shift 4
    # Çekilmiş kareler yeniden kullanılır; yeniden çekmek için klasörü silin.
    [ -d "$work/kare-$name" ] || target/debug/twin-viewer --replay "$work/$recording.toml" "$@" \
        --frames "$work/kare-$name" >"$work/$name.log" 2>&1
    # Son kare iki saniye durur.
    ffmpeg -v error -y -framerate 10 -i "$work/kare-$name/%04d.png" -filter_complex \
        "select='$pick',setpts=N/10/TB,crop=$crop,scale=960:-1:flags=lanczos,tpad=stop_mode=clone:stop_duration=2,split[a][b];[a]palettegen=stats_mode=full[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" \
        "$out/$name.gif"
}

record nominal donus-sondurme 6000 & a=$!
record batarya batarya-yaslanmasi 90000 & b=$!
both $a $b

# Pencere 1440×900: solda gerçek durum, ortada sahne, sağda yer istasyonu.
left=1130:900:0:0
right=1140:900:300:0
scene sondurme nominal $left 1 --seek 1 --speed 40 --plot donus --after 1.5 --count 120 & a=$!
scene ikiz batarya $right 'not(mod(n,2))' --seek 30200 --speed 200 --plot ikiz --after 5 --count 200 & b=$!
both $a $b
scene yonelme nominal $left 1 --seek 1900 --speed 40 --plot yonelme --after 3 --count 140 & a=$!
scene ongoru batarya $right 'gte(n,20)*not(mod(n,3))' --seek 75500 --speed 1 --plot ongoru --after 4 --count 320 & b=$!
both $a $b
ls -l "$out"
