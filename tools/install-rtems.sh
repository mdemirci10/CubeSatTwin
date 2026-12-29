#!/bin/sh
# RTEMS 6.3 araç zincirini ve Raspberry Pi 4B BSP'sini kaynaktan kurar (macOS ve Linux).
#
# RTEMS_PREFIX: kurulum klasörü (varsayılan ~/rtems/6)
# RTEMS_WORK:   indirilenler ve kaynaklar (varsayılan ~/rtems)
# RTEMS_JOBS:   aynı anda çalışan derleme sayısı (varsayılan 4)
#
# Araç zinciri zaten kuruluysa yalnızca BSP yeniden kurulur.
set -eu
version=6.3
bsp=raspberrypi4b
prefix=${RTEMS_PREFIX:-$HOME/rtems/6}
work=${RTEMS_WORK:-$HOME/rtems}
jobs=${RTEMS_JOBS:-4}
url=https://ftp.rtems.org/pub/rtems/releases/6/$version/sources

# İndirir, SHA-512 özetini doğrular ve $work/src altına açar.
fetch() {
  name=$1 sum=$2
  [ -d "$work/src/$name" ] && return
  archive=$work/dl/$name.tar.xz
  [ -f "$archive" ] || {
    # Sunucu bazı bağlantıları birkaç KB/s'ye düşürüyor; öyleyse kesip yeniden denenir.
    curl --fail --location --retry 5 --speed-limit 30000 --speed-time 20 \
      -o "$archive.part" "$url/$name.tar.xz"
    mv "$archive.part" "$archive"
  }
  echo "$sum  $archive" | shasum -a 512 -c -
  rm -rf "$work/src/$name.part"
  mkdir "$work/src/$name.part"
  tar -xJf "$archive" -C "$work/src/$name.part"
  mv "$work/src/$name.part/$name" "$work/src/$name"
  rmdir "$work/src/$name.part"
}

mkdir -p "$work/dl" "$work/src" "$work/log"

if [ ! -x "$prefix/bin/aarch64-rtems6-gcc" ]; then
  rsb=rtems-source-builder-$version
  fetch "$rsb" 0e8e7faddeeba8e1d754a738319de79913a1432191efa8801fbbcc761f7bd912c8f28d37287732c3956a7cf4b26d3f535b671f28bf6f1884ced95395098cecf3
  cd "$work/src/$rsb/rtems"
  # GDB kullanılmıyor; tanımı çıkarılınca derleme kısalır.
  grep -v with_rtems_gdb config/tools/rtems-default-tools.bset > config/tools/nogdb-tools.bset
  sed 's#^tools/rtems-default-tools#tools/nogdb-tools#' config/6/rtems-default.bset > config/6/nogdb-default.bset
  sed 's#6/rtems-default#6/nogdb-default#' config/6/rtems-aarch64.bset > config/6/nogdb-aarch64.bset
  echo "Araç zinciri derleniyor, uzun sürer. Günlük: $work/log/tools.log"
  ../source-builder/sb-set-builder --prefix="$prefix" --jobs="$jobs" \
    --log="$work/log/tools.log" 6/nogdb-aarch64
fi

fetch "rtems-$version" e54fc431b2db19b77c8cd4d4ca1cb1450e698c22d94f0473ca1bcdd982f0945a76e97122ac015042d2fd1a36c1093f58fc9fa36b8ae949a1368a332448e475d3
cd "$work/src/rtems-$version"
# Kesmeli konsolla seri hat QEMU'da ikinci çevrimde takılıyor; yoklamalı sürücü kullanılır.
cat > config.ini <<EOF
[aarch64/$bsp]
BUILD_TESTS = False
BSP_CONSOLE_USE_INTERRUPTS = False
EOF
PATH=$prefix/bin:$PATH
export PATH
./waf configure --prefix="$prefix"
./waf -j"$jobs"
./waf install
echo "hazır: $prefix"
