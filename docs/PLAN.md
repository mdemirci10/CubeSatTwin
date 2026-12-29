# CubeSatTwin: Geliştirme Planı

Durum: 28 Aralık 2026. Aşama 0 ve 1 tamam: uçuş yazılımı RTEMS'te, sonuç Bevy'de. CI yazıldı ama GitHub'da henüz koşmadı. Aşama 2 (güç, yönelim, ortam, ısı) tamam. Aşama 3 (yer segmenti: telemetri, telekomut, görüş pencereleri, uyduda kayıt, alarmlar, oturum kaydı ve geri oynatma) tamam. Aşama 4'ün ilk iki dilimi (güç sisteminin telemetriden kestirimi ve sapma tespiti; "ya şöyle olsaydı" öngörüleri) tamam ve modele benzemeyen uydularla sınandı; çıkış ölçütü karşılandı.

## 1. Amaç

Gerçek uçuş yazılımını (RTEMS üzerinde Rust) simüle edilmiş bir uydu ve uzay ortamına bağlayan, sonucu Bevy ile 3B gösteren ve ileride gerçek telemetriyle eşlenebilen bir sistem kurmak.

"Dijital ikiz" ile "simülatör" aynı şey değildir. İkiz, fiziksel bir varlıktan gelen veriyle sürekli güncellenir. Proje bu yüzden üç seviyede ilerler:

| Seviye | Veri akışı | Aşama |
|---|---|---|
| Simülatör | Yok, her şey sanal | 1–3 |
| Dijital gölge | Gerçek veya kayıtlı telemetri → model | 4 |
| Dijital ikiz | Gölge + durum kestirimi, sapma tespiti, telekomut önerisi | 4 |

### Varsayımlar

Aksi söylenmedikçe plan şunlara dayanır:

- 3U CubeSat, yaklaşık 500 km güneş eşzamanlı yörünge
- Aktüatörler: 3 manyetik tork çubuğu ve 3 tepki tekeri
- Sensörler: manyetometre, jiroskop, güneş sensörü
- Fiziksel kart yok ve gerekmiyor: her şey tek bir Apple Silicon Mac'te çalışır, sonuç Bevy'de görülür
- Amaç eğitim, araştırma ve prototipleme; uçuş sertifikasyonu kapsam dışı

## 2. Mimari

```text
 ┌─────────────── Host (macOS / Linux) ───────────────┐      ┌─── QEMU: raspi4b, Cortex-A72 ┐
 │                                                    │      │                              │
 │  twin-viewer (Bevy)                                │      │  RTEMS 6.3 + init.c          │
 │       ▲ durum                 │ komut              │      │                              │
 │       │                       ▼                    │      │  fsw-rtems (Rust staticlib)  │
 │  twin-runner ── zaman, senaryo, kayıt              │      │     görevler, kuyruklar, FFI │
 │       │                                            │ UART │              │               │
 │  sim-core ── yörünge, yönelim, EPS, ısı, sensör ◄──┼──────┼─►      fsw-core              │
 │                                                    │      │     ADCS, EPS, FDIR, TM/TC   │
 └────────────────────────────────────────────────────┘      └──────────────────────────────┘
```

Beş temel kural:

1. **Fizik Bevy'de değil, `sim-core` içinde yaşar.** Bevy yalnızca gösterir ve komut yollar. Böylece simülasyon grafiksiz ve CI'da aynı sonucu verir.
2. **Uçuş mantığı RTEMS'i bilmez.** `fsw-core`, `no_std` ve taşınabilirdir; hem Mac'te birim testle hem RTEMS'te aynı kaynakla çalışır. RTEMS'e özgü her şey `fsw-rtems` içindedir.
3. **Uçuş yazılımı simülasyonda olduğunu bilmez.** Sensör ve aktüatörlere trait üzerinden erişir. Donanıma geçerken yalnızca sürücü değişir.
4. **Uçuş yazılımı gerçek durumu göremez.** Yalnızca gürültülü sensör verisini alır. Gerçek durum ile kestirilen durum ayrı tiplerdir ve arayüzde yan yana gösterilir.
5. **Yer istasyonu da göremez.** `ground` kasası yalnızca `twin-protocol`'e bağımlıdır; uyduyu telsizden gelen paketlerden tanır. Arayüzün sol paneli gerçeği, sağ paneli yerin bildiğini gösterir. Yerdeki ikiz (`health`) fizik modellerini ve tasarım değerlerini kullanır ama simülasyonun durumunu ve gizli bozulmaları görmez.

### Mac'te nasıl çalışır

| Parça | Nerede çalışır |
|---|---|
| `twin-viewer` (Bevy) | Doğrudan macOS'ta, Metal ile |
| `twin-runner` + `sim-core` | Doğrudan macOS'ta |
| RTEMS + uçuş yazılımı | QEMU içinde sanal Cortex-A72 |

`twin-runner` QEMU'yu arka planda başlatır, seri hattına bağlanır ve kapanırken durdurur. Kullanıcı tek komut çalıştırır ve yalnızca Bevy penceresini görür. Uçuş yazılımı iki yerde çalışabilir:

- `--fsw host`: süreç içinde, RTEMS ve QEMU kurulu olmadan. Günlük geliştirme için.
- `--fsw qemu`: RTEMS üzerinde. Asıl sonuç budur.

Bevy ekranında hangisinin etkin olduğu her zaman yazar.

### Depo yapısı

```text
crates/
  twin-protocol/   no_std   seri hat çerçeveleri, CCSDS/PUS paketleri
  fsw-core/        no_std   kontrol, kestirim, mod makinesi, FDIR
  sim-core/        std      fizik, sensör/aktüatör ve telsiz modelleri
  ground/          std      görev kontrol; yalnızca paketleri görür
  health/          std      yerdeki ikiz: telemetriden parametre kestirimi, sapma tespiti
  twin-runner/     std      zaman yönetimi, QEMU süreci, kayıt; grafiksiz CLI
  twin-viewer/     std      Bevy uygulaması
fsw/rtems/                  init.c (RTEMS yapılandırması), Rust staticlib, bağlama betiği
missions/                   uydu ve senaryo tanımları (TOML)
tools/                      RTEMS araç zinciri ve BSP kurulumu
docs/
```

`fsw/rtems` ana Cargo workspace'inin dışında tutulur. Hedefi ve derleme profili farklıdır, ayrıca RTEMS kurmamış biri projenin geri kalanını derleyebilmelidir.

## 3. Teknoloji seçimleri

Sürümler 28 Aralık 2026'da kaynaklarından kontrol edildi.

| Alan | Seçim | Gerekçe |
|---|---|---|
| RTOS | RTEMS 6.3 | Kararlı seri. 7 henüz sürüm adayı. |
| İşlemci | Cortex-A72 (AArch64, LP64) | RTEMS 6.3 ve QEMU'da destekli. İleride Raspberry Pi 4B'ye açılır. |
| BSP | `aarch64/raspberrypi4b` | QEMU'nun `raspi4b` makinesinde çalışır, kart gerektirmez. İlk seçim olan `a72_lp64_qemu`, QEMU 11.2'de RTEMS'in kendi `hello` örneğinde bile açılışta çöküyor: MMU'yu açmadan belleği sıfırlıyor ve hizalama hatası alıyor. |
| Rust hedefi | `aarch64-unknown-none`, `no_std` staticlib | Tier 2 ve kararlı Rust'ta hazır gelir. AArch64 için RTEMS'e özel `std` hedefi yok. |
| Grafik | `bevy` 0.20.1 | Güncel. Dahili kamerası 1 m ile 30.000 km arasını birlikte gezmeye uymadığı için kendi küçük kameramız var. |
| Panel ve grafik | `bevy_egui` 0.43 + `egui_plot` **0.37** | `egui_plot` 0.39 farklı bir egui sürümü ister, `bevy_egui` ile uyuşmaz. |
| Uzay ölçeği | Ek kütüphane yok | Sahnenin başlangıç noktası her karede uydudur; D3'te yeterli olduğu görüldü. |
| TLE takibi | `sgp4` 2.4 | MIT, saf Rust. |
| TM/TC | `spacepackets` 0.19 | CCSDS/ECSS paketleri, `no_std`. |
| İç hat | `postcard` + COBS + CRC | `no_std`, küçük. |
| Görev dosyası | `toml` 1.2 + `serde` | Bilinmeyen alan ve anlamsız değer hata verir. |
| Matematik | `nalgebra` (f64), Bevy tarafında `glam` | Dönüşüm yalnızca görüntüleyici sınırında. |

**Lisans:** Proje MIT. `nyx-space` güçlü bir astrodinamik kütüphanesi ama AGPL-3.0; bağımlılık yapılmamalı. `satkit` (MIT/Apache) doğrulama referansı olarak uygundur.

## 4. Kritik tasarım kararları

### 4.1 Zaman senkronizasyonu

Projenin en riskli kısmı budur. QEMU, simülasyon ve ekran üç ayrı saatle çalışır. İki mod olacak:

| Mod | Nasıl çalışır | Kullanım |
|---|---|---|
| Kilitli adım | Simülasyon sensör paketini yollar, uçuş yazılımı bir kontrol çevrimi çalıştırıp aktüatör paketi döner, simülasyon ancak o zaman ilerler | Test, CI, hızlandırılmış koşu |
| Gerçek zamanlı | RTEMS kendi saatine göre çalışır, geç kalan paket kaydedilir | Demo, donanım testi |

Bunun sonuçları:

- `fsw-core` zamanı hiçbir yerde doğrudan RTEMS'ten okumaz, `Clock` trait'inden alır.
- Kilitli adımda gerçek zamanlılık **ölçülemez**. QEMU çevrim doğruluğunda değildir; en kötü çalışma süresi yalnızca gerçek kartta ölçülür.
- Hızlandırma oranını QEMU'nun ve hattın gidiş-dönüş süresi sınırlar. Ölçülen: gidiş-dönüş ortanca 1–2 ms, 55 kat hız (Apple M2, 100 µs RTEMS adımı, beş görev).

### 4.2 Simülasyon ile uçuş yazılımı arasındaki hat

QEMU'nun seri portu bir yerel sokete bağlanır. **Tek UART** kullanılır ve her şey kanal numaralı çerçevelerle aynı hattan geçer: sensör, aktüatör, TM/TC ve log.

- Tek UART yeterli olduğu D2'de görüldü.
- Konsol sürücüsü kesmeyle değil yoklamayla çalışır (`BSP_CONSOLE_USE_INTERRUPTS = False`). Kesmeli sürücü QEMU'da ikinci çevrimde takılıyor; nedeni kesin olarak bulunmadı. Gerçek kartta yeniden denenmeli.
- RTEMS'in açılışta yazdığı düz metin çerçeve dışı kalır. Çözücü bunu atlar ve log'a yazar.
- Konsol ham (raw) kipe alınır, yoksa terminal katmanı ikili veriyi bozar.
- Yedek plan: ikinci UART veya ağ.

### 4.3 C ve Rust sınırı

- RTEMS yapılandırması makro tabanlıdır, küçük bir `init.c` içinde kalır.
- Rust, C'den çağrılan tek bir giriş noktası sunar.
- C ile Rust arasından kayan noktalı parametre geçirilmez; ABI uyuşmazlığı riski azalır.
- Kullanılan az sayıda RTEMS çağrısı elle sarılır: görev, kuyruk, periyot, semafor. Tüm `unsafe` kod bu katmandadır.
- Başlangıçtan sonra dinamik bellek kullanılmaz.
- Panik, sistemi güvenli moda alacak şekilde RTEMS'in ölümcül hata yoluna bağlanır.
- Kayan nokta kullanan görevler RTEMS'te buna uygun öznitelikle yaratılır.

### 4.4 RTEMS görevleri

Öncelikler hız-monotonik sırayla verilir. Küçük sayı yüksek önceliktir.

| Görev | Hız | Öncelik | İş | Durum |
|---|---|---|---|---|
| `LINK` | olay tabanlı | 10 | Çerçeve al/gönder, çevrimi yürüt | ✅ |
| `ADCS` | 10 Hz | 20 | Kestirim ve kontrol | ✅ |
| `FDIR` | 5 Hz | 30 | Sınır kontrolü, güvenli mod | ✅ |
| `EPS` | 1 Hz | 35 | Batarya kestirimi, yük atma, batarya ısıtıcısı | ✅ |
| `TMTC` | 1 Hz, her telekomutta ve kayıt inerken her çevrimde | 40 | Telemetri paketleri, telekomutlar, kayıt belleği | ✅ |

- Görevler bellek paylaşmaz, yalnızca bir iletilik kuyruklarla konuşur. Yığınlar ve kuyruklar durağan bellektedir.
- **Kilitli adımda görevler saate göre değil çevrim sayısına göre çalışır.** `LINK` işi kuyruğa koyar, bitmesini bekler ve yanıtı ancak bütün görevler bitince yollar. Sonuç böylece görev zamanlamasına bağlı olmaz, Mac'teki koşuyla bit bit aynı kalır. Bedeli: görevler aynı anda yarışmaz, öncelikler bu modda fark yaratmaz. Gerçek zamanlı modda periyotları RTEMS saati verecek.
- Hangi görevin hangi çevrimde çalışacağı `fsw-core` içindeki `Schedule`'dadır; Mac ve RTEMS aynı kodu kullanır.
- `FDIR` yedi arıza bilir; hepsi güvenli moda götürür:

  | Arıza | Nasıl anlaşılır | Kalkar mı | Güvenli modda |
  |---|---|---|---|
  | Manyetometre | 1 s geçerli ölçüm yok | 10 s düzgün ölçümle | Tekerlerle Güneş'e |
  | Jiroskop | Güneş ve alan ölçümleriyle uyumsuz | Yer silerse | Tork çubuklarıyla Güneş'e |
  | Teker | Hızı verilen torkla açıklanmıyor | Yer silerse | Tork çubuklarıyla Güneş'e |
  | Batarya kritik (%25) | `EPS` kestirimi | %40'ta | Tekerlerle Güneş'e |
  | Batarya ölçümü | 5 s geçerli ölçüm yok | 10 s düzgün ölçümle | Tekerlerle Güneş'e |
  | Batarya sıcaklığı | 0 °C altı veya 45 °C üstü | 3–42 °C arasında | Tekerlerle Güneş'e |
  | Kontrol çıktısı | Sınır dışı veya sayı değil | Yer silerse | Bütün aktüatörler kapalı |

- Yer istasyonu da güvenli mod isteyebilir; istek kalkana dek sürer ve gerçek bir arızayı gizlemez. Silinen arıza sürüyorsa yeniden bulunur.
- Jiroskop denetimi hangi sensörün yanıldığını ayırt etmez: donmuş ama geçerli görünen bir manyetometre de jiroskop arızası sanılır.
- Bir görev 1 saniyede yanıt vermezse `LINK` sistemi durdurur ve hangi görevin takıldığını yazar. RTEMS'in yığın denetimi açıktır.

### 4.5 Ölçek ve hassasiyet

Dünya yaklaşık 6.400 km, uydu 30 cm. Tek bir f32 sahnesinde uydu titrer. Fizik f64 kalır; sahne metre birimindedir ve başlangıç noktası uydudur. İki kamera modu vardır: uydu yakın planı (yörüngeyle birlikte döner) ve Dünya görünümü.

## 5. Aşamalar

Her aşama çalışan bir şeyle biter ve çıkış ölçütü sağlanmadan sonrakine geçilmez.

### Aşama 0: Riskleri kapat

Kalıcı kod değil, üç küçük deney.

| Deney | Başarı ölçütü | Olmazsa |
|---|---|---|
| D1. RTEMS içinde Rust ✅ | Rust fonksiyonu QEMU'daki A72'de konsola yazıyor, f64 hesabı doğru | Derleme bayraklarını eşleştirme; olmazsa `raspberrypi4b` BSP'si ve QEMU `raspi4b` (bu yola geçildi) |
| D2. Seri hat ✅ | Tek UART üzerinden 10.000 çerçeve kayıpsız gidip geliyor, gecikme ölçülmüş | İkinci UART, sonra ağ |
| D3. Bevy ölçeği ✅ | Dünya ve 3U uydu aynı sahnede, yakın planda titreme yok | İki ayrı sahne |

Hazırlık: QEMU kurulumu ve `aarch64-rtems6` araç zincirinin kaynaktan derlenmesi. RTEMS, Apple Silicon'u destekliyor. D3 bunların hiçbirine bağlı değildir ve hemen başlayabilir. CI'da RTEMS işi Debian 13 kapsayıcısında koşar; Ubuntu 24.04'ün QEMU 8.2'sinde `raspi4b` makinesi yok.

### Aşama 1: Uçtan uca ince dilim

Tek senaryo: uydu fırlatıcıdan dönerek ayrılır, uçuş yazılımı manyetik tork çubuklarıyla dönüşü söndürür (B-dot).

**1a. Bevy'de ilk görüntü** ✅ (RTEMS gerekmez, `--fsw host`)

- `sim-core`: iki cisim + J2 yörünge, katı cisim dönüşü (kuaterniyon, RK4), eğik dipol manyetik alan, manyetometre modeli
- `fsw-core`: B-dot kontrolcü, `BOOT → DETUMBLE → IDLE` mod makinesi
- `twin-viewer`: Dünya, yörünge, dönen uydu, açısal hız grafiği, zaman hızlandırma

**1b. RTEMS bağlanır** (`--fsw qemu`)

- ✅ `fsw/rtems`: aynı `fsw-core`, bölüm 4.4'teki RTEMS görevleri içinde
- ✅ `twin-runner`: QEMU'yu yönetir, kilitli adımı uygular
- ✅ Bevy ekranı değişmez, yalnızca verinin kaynağı değişir
- ✅ Görev dosyaları: `missions/*.toml`. Yalnızca simülasyonun bildiği gerçeği tanımlar; uçuş yazılımının ayarları `fsw-core`'dadır, çünkü RTEMS imajına derlenir.
- CI: `.github/workflows/ci.yml` yazıldı, adımları Mac'te denendi. GitHub'daki ilk koşusu bekleniyor.

**Çıkış ölçütü:**

- Torksuz durumda açısal momentum ve dönme enerjisi göreli 1e-8 içinde korunuyor
- Açısal hız 10°/s'den 0,5°/s altına iniyor ve orada kalıyor. Kalmak ayrıca sınanır: tork çubukları kapanınca uydunun kalıcı mıknatıslığı onu yeniden döndürür, bu yüzden IDLE'dan geri dönüş eşiği hedefin altındadır.
- Süreç içi ve QEMU koşuları aynı (ölçülen: 40.000 çevrimde bit bit eşit)
- Aynı tohum aynı sonucu veriyor
- Tek komut Bevy penceresini açıyor ve QEMU'yu arka planda başlatıyor

### Aşama 2: Uydu alt sistemleri

Dilimler hâlinde yapılır; her dilim uçuş yazılımı, RTEMS, Bevy ve testleriyle birlikte biter.

| Dilim | Durum |
|---|---|
| 2a. Güç ve arıza tetikleme | ✅ |
| 2b. Yönelim | ✅ |
| 2c. Ortam ve `satkit` karşılaştırması | ✅ |
| 2d. Isı | ✅ |

2d'de eklenenler ve ölçülenler (süreç içi):

- **Model:** üç düğüm (gövde, kanatlar, batarya). Güneş, Dünya'dan yansıyan ışık ve Dünya'nın kızılötesi ışıması girer, ısı ışımayla atılır, harcanan elektriğin tamamı ısıya döner. Testler: kanadın denge sıcaklığı analitik çözümle, Dünya'yı görme katsayısı sayısal integralle, düğümlerdeki ısı bataryadan çıkan enerjiyle aynı. Isı sığaları ve yüzey özellikleri temsilidir, ölçülmüş bir uydudan gelmez.
- **Güce etkisi:** hücre verimi sıcaklıkla değişir. Donmuş (0 °C altı) batarya dolmaz ama yükü besler.
- **Uçuş yazılımı:** `EPS` bataryayı 5–8 °C arasında ısıtır. Batarya termometresi susarsa gövde sıcaklığına bakar. Isıtıcı yetmeyip batarya 2 °C'nin altına inerse faydalı yükü ısısı için açar; yük atılmışken bunu yapmaz.
- **Normal görev:** batarya 4,9–19,9 °C, 6. saatten sonra gövde −10…9 °C, kanatlar −68…63 °C. Isıtıcı zamanın %30'unda çalışıyor. Şafak yörüngesinde hiç gerekmiyor.
- **Isıtıcı kaybı:** batarya donma sınırında tutunuyor (en az 0,0 °C). Uydu zamanın %7'sini güvenli modda geçirip kendiliğinden göreve dönüyor, doluluk %80'in altına inmiyor. Bu sonuç gövdenin yüzeyine bağlı: soğurma 0,6 yerine 0,4 olsaydı batarya donup 32. saatten önce boşalıyordu.
- **İkili arıza:** manyetometre ve ısıtıcı birlikte bozulursa faydalı yükün ısısı yetmiyor, batarya 16. saatten sonra donuyor ve 40. saatten önce boşalıyor. Çözülmedi.
- **Kanat kaybı pahalılaştı:** uydu soğuduğu için ısıtıcı hiç kapanmıyor ve faydalı yük süresi %30'dan %12'ye iniyor. Doluluk 48 saatte %45'in altına inmiyor; 96 saatlik ayrı bir koşuda da arıza çıkmadı.

2c'de eklenenler ve ölçülenler (süreç içi):

- **Manyetik alan:** simülasyonda IGRF-14 (13. derece), uçuş yazılımında bilerek daha kaba olan ilk 8 derece. Simülasyondaki alan, bağımsız yazılmış `spacelab-geomagnetism` ile 6.000 noktada 1e-6 nT içinde aynı. İki model arasındaki yön farkı 500 km'de ortalama 0,09°, en çok 0,3°.
- **Sürükleme:** NRLMSISE-00 yoğunluğu; gövde ve kanatlara ayrı kuvvet ve tork. Varsayılan görevde yörünge günde yaklaşık 0,3 km alçalıyor. Tek kanat kopunca oluşan dengesiz tork yönelmeyi bozmuyor (en çok 0,5°, tekerler %6).
- **Yörünge, `satkit` ile bir gün sonra:** (radyal, yol boyunca, yanal)

  | Karşılaştırma | Fark, m |
  |---|---|
  | Sürüklemenin kendi etkisi | −248, 12.709, −3 |
  | `satkit`, aynı kuvvetler (J2, sürükleme) | 0, 2, −1 |
  | `satkit`, 20×20 EGM2008, Güneş ve Ay eklenince | −18, 839, 58 |

  Son satır, simülasyonda olmayan kuvvetlerin bedelidir; üç günde yaklaşık 3,3 km'ye çıkıyor. `satkit`'in hazır yayıcısı JPL gezegen dosyasını (en az 14 MB) istediği için kullanılmadı; kuvvet modelleri ve eksen dönüşümleri `satkit`'ten, zamanda ilerletme testin kendisindendir. İki taraf da NRLMSISE-00 kullandığından karşılaştırma yoğunluğun gerçeğe uygunluğunu sınamaz.
- **Kestirim yeniden ayarlandı.** Gerçekçi alanda hata önce 0,7°'den 1,5°'ye çıktı. Uçuş yazılımı artık manyetometrenin sabit sapmasını alanın şiddetinden kendisi öğreniyor ve ölçüme zayıf alanda daha az güveniyor. 40 saatte, dört tohumla: yönelme en çok 0,7°, kestirim en çok 1,1° (Güney Atlantik'te, alan 20 µT iken). Öteki yörüngelerde yönelme en çok 1,1°.
- **Jiroskop eşiği** 5'ten 3'e indi; sağlıklı uydu 1,5'i aşmıyor. 0,1°/s'lik arıza sınanan her eksen ve anda 32 saniye içinde bulunuyor; eski ayarla Z ekseninde 409 saniye sürüp kamerayı 13° kaydırabiliyordu. 0,05°/s'lik arıza hâlâ sınırda: bazen bulunmuyor, bazen gölge bitene dek kamerayı 6,5° kaydırıyor.

2b'de ölçülenler (eğik dipol alan ve sürüklemesiz yörüngeyle; süreç içi, 40 saat, dört tohum):

- Kamera ilk saatten sonra Dünya'nın merkezinden en çok 0,6° saptı, yönelim kestirimi en çok 0,8° yanıldı. Bu sayılar iyimserdi: uçuş yazılımının alan modeli simülasyonunkiyle aynı dipoldü; gerçekçi olanlar yukarıda, 2c'dedir.
- Dönüş 31. dakikada 0,5°/s'nin altına indi (yalnızca tork çubuklarıyla 107. dakikaydı). Tekerler ilk saatten sonra kapasitelerinin %2'sini aşmadı.
- ISS, öğle ve şafak yörüngelerinde sapma en çok 0,9°.
- Sekiz arıza, üç farklı anda: hepsi bulundu. Jiroskop ve manyetometre arızaları saniyeler içinde; takılan teker ancak kullanılınca fark edildiği için en çok 203 saniyede. Güvenli modda üretim ortalama 21 W'ın üstünde, yük 3 W.
- Jiroskopta 0,05°/s'nin altındaki sapma arıza sayılmayabilir; süzgeç onu öğrenirken kamera birkaç derece kayabilir.
- İlk sürümde güvenli mod yalnızca dönüşü sönümlüyordu; uydu Dünya'nın alanına kilitlenip bataryasını bitirdi. Tork çubuklarıyla Güneş'e yönelme bu yüzden eklendi.
- Kanatsız uydu artık ölmüyor: Güneş'e dönüp doluyor, sonra göreve dönüyor. Batarya %47'nin altına inmedi, faydalı yük zamanın %30'unda çalıştı.

2a'da ölçülenler (yönelim yokken, süreç içi, 40 saat, dört tohum):

- Normal görevde batarya %49'un altına inmedi, faydalı yük zamanın en az %90'ında çalıştı, doluluk kestirimi en çok %6 saptı.
- İki kanat 2. saatte kopunca `EPS` 6,4. saatte faydalı yükü kapattı, 16,4. saatte güvenli moda geçildi. Kalan panel temel yükü karşılamadığı için batarya sonunda yine boşalıyor; güvenli mod yalnızca zaman kazandırıyor.

- ✅ **Yönelim:** jiroskop ve güneş sensörü modelleri, yönelim kestirimi, tepki tekerleri, güneşe ve nadire yönelme, teker doygunluğunu boşaltma
- ✅ **Güç:** panel üretimi, tutulma, batarya, yük profilleri
- ✅ **Isı:** üç düğümlü termal model, batarya ısıtıcısı
- ✅ **Ortam:** IGRF manyetik alan, atmosferik sürükleme
- **Arızalar:** ✅ takılan teker, sapmış jiroskop, kopan panel, susan manyetometre, bozulan ısıtıcı, susan batarya termometresi. Görev dosyasındaki `[[fault]]` ile tetiklenir

**Çıkış ölçütü:** Uydu birkaç yörünge boyunca güç bütçesini koruyor. Her arıza senaryosu otomatik testte güvenli moda geçişle veya güvenli moda gerek kalmadan sürdürülen görevle (kanat kaybı) bitiyor. Yörünge, `satkit` ile karşılaştırılmış ve fark belgelenmiş.

### Aşama 3: Yer segmenti

| Dilim | Durum |
|---|---|
| 3a. Telemetri, telekomut, görüş pencereleri, telsiz hattı, yer istasyonu paneli | ✅ |
| 3b. Geçişler arasında uyduda kayıt ve indirme (PUS 15), alarmlar, zaman çizelgesi | ✅ |
| 3c. Oturum kaydı ve geri oynatma | ✅ |

3c'de eklenenler ve ölçülenler:

- **Ne kaydedilir:** ölçümler değil, koşuyu belirleyenler: görev dosyasının tamamı ve operatörün işlemleri, yapıldıkları çevrimle. Koşu belirlenimci olduğu için oynatma her şeyi yeniden hesaplar. Dosya sona eklenen TOML'dur; süreç zorla kapatılırsa son 10 saniyeye kadarki bölümü oynar.
- **Aynılığın kanıtı:** 10 saniyede bir, o ana kadarki bütün çevrimlerin 64 bitlik özeti yazılır: uçuş yazılımının girdisi, çıktısı ve telemetrisi, gerçek durum, yerin paket sayaçları. Oynatma ilk farklı özeti bildirir; fark ondan önceki 10 saniyededir.
- **Ölçülen:** ısıtıcı kaybı görevinin 24 saati 470 KB tutuyor, 6,8 saniyede oynuyor ve CSV çıktısı aynı. QEMU'daki RTEMS'te kaydedilen, geçiş ve komut içeren 25 dakika, Mac'te QEMU'suz 0,1 saniyede bit bit aynı oynuyor.
- **Gezinme:** Bevy'de çubukla istenen ana gidilir. Yarım saatte bir ara nokta tutulur, geri dönüş en çok yarım saatlik hesap ister. RTEMS'le oynatmada (`--replay … --fsw qemu`) ara nokta yoktur, geri dönüş baştan başlar.
- **Sınırı:** kayıt, alındığı yazılım sürümüyle oynar. Fizik veya uçuş yazılımı değişince eski kayıt ayrılır ve bu bildirilir. Simülasyon işletim sisteminin matematik kitaplığını kullandığı için başka bir sistemde de ayrılabilir; bu denenmedi.

3b'de eklenenler ve ölçülenler (süreç içi):

- **Kayıt belleği:** 3.000 paketlik halka bellek, yaklaşık 25 saat. 30 saniyede bir durum ve bütün olaylar yazılır; dolunca en eskinin üstüne yazılır. RTEMS'te durağan bellektedir (yaklaşık 480 KB).
- **İndirme:** yer, 15/9 komutuyla zaman aralığı ister. Kayıtlar ayrı bir kimlik (APID 0x2B) ve kesintisiz sıra sayısı taşır; yer eksik olanı sıradaki boşluktan bulup yalnızca o aralığı yeniden ister. Kayıt, telsizin tamponunda 200 bayttan az beklerken gider: hız hattın hızına kendiliğinden uyar.
- **Varsayılan görev:** dört geçişte de bütün kayıtlar eksiksiz ve değişmeden indi.

  | Geçiş | Süre, s | Bellekteki kayıt | Hepsi yerde, s |
  |---|---|---|---|
  | 1 | 540 | 1.031 | 184 |
  | 2 | 318 | 1.214 | 68 |
  | 3 | 468 | 2.303 | 197 |
  | 4 | 489 | 2.490 | 59 |

  Yeniden istemeler ve aralık uçlarındaki yinelemeler ilk geçişte paket sayısını %23 artırıyor. Hat dört kat yavaşken canlı telemetri en çok 1,6 s gecikiyor.
- **Alarmlar:** yer hesaplar. Uydunun bildirdiği arızalar ile iki sınır: doluluk %50 altı, batarya sıcaklığı 3–42 °C dışı. Alarm geçmişten çıkarıldığı için iki geçiş arasında başlayıp biten arıza da kayıtlar inince görünür. Isıtıcı kaybında arıza anları gerçekle aynı; sınır alarmı arızadan önce geliyor. Sağlıklı uydu 21 saatte hiç alarm vermedi.
- **Zaman çizelgesi:** son 24 saat ve gelecek 12 saat; görüş, mod, arıza, faydalı yük, sınır alarmı. Yerin bilmediği zaman boş kalır.
- **RTEMS:** kayıt indirme dahil bit bit aynı.

3a'da eklenenler ve ölçülenler (süreç içi):

- **Paketler:** CCSDS uzay paketi, ECSS PUS-C. Servisler: 1 (kabul, ret, tamamlanma), 3 (durum telemetrisi), 5 (olaylar), 8 (komutlar), 17 (bağlantı sınaması). Durum ve olay paketlerinin içeriği göreve özeldir. Çözücü 200.000 rastgele ve bozuk paketle denendi.
- **Görüş:** Ankara, en az 5° yükseklik. Varsayılan görevde günde 4 geçiş, 5–9 dakika; ilki 8 saat 25 dakika sonra. Bakış açıları `satkit` ile aynı. Bir gün önceden öngörülen geçiş başlangıçları tam simülasyondan en çok 2,1 s sapıyor.
- **Telsiz:** UHF iniş 9.600 bit/s, VHF çıkış 1.200 bit/s. Paketler sırayla yayımlanır, ışık hızında gecikir ve Eb/N0'a göre kaybolur. Durum paketi boyundaki bir çerçevenin kaybı 5°'de %53, tepeye doğru sıfır. Geçiş başına kayıp %5–16. Güçler ve kayıplar temsilidir.
- **Komut:** görüş yokken sırada bekler; uydunun sesi duyulunca teker teker gider. 5 saniyede yanıt gelmezse aynı paket yinelenir, en çok üç kez. İlk sürümde komut ufukta tek kez gidiyordu ve yanıtı kaybolunca sonucu bilinmiyordu. Geçiş biterse komut kendiliğinden yinelenmez.
- **Kapalı çevrim testleri:** görüş dışında hiçbir paket gelmiyor. Güvenli mod bir geçişte isteniyor, sonrakinde kaldırılıyor. Takılı teker arızası silinince 77 saniye sonra yeniden bulunuyor.
- **RTEMS:** telekomutlar ve bozuk bir paket dahil bit bit aynı.

**Çıkış ölçütü:** Panel uyduyla yalnızca TM/TC üzerinden ve yalnızca görüş penceresinde konuşuyor. Kaydedilmiş bir oturum aynı şekilde geri oynatılıyor.

### Aşama 4: Gerçek ikiz

| Dilim | Durum |
|---|---|
| 4a. Güç sisteminin telemetriden kestirimi: batarya sığası ve direnci, fazla tüketim, ısıtıcı, paneller; sapma tespiti | ✅ |
| 4b. "Ya şöyle olsaydı": bulunan değerlerle bugünkü durumdan dallanan hızlı koşular | ✅ |
| Dayanıklılık: sensörleri ve bataryası modele benzemeyen uydu | ✅ |
| 4c. Atalet ve artık manyetik moment kestirimi | Sırada |
| 4d. Dış telemetri ve TLE | |

4a'da eklenenler ve ölçülenler:

- **Telemetri genişledi.** Doluluğun değişim hızı yalnızca tüketim/sığa oranını verir: küçülen batarya ile artan tüketim ayırt edilemez. Durum paketine batarya gerilimi, akımı, sayılan net yük (Ah), ısıtıcı anahtarı ve GPS konumu eklendi (25 bayt). Sayılan yük, kayıtlar arasındaki 30 saniyede olanları da taşır.
- **Gizli bozulmalar:** görev dosyasına `battery_aging`, `solar_degradation` ve `extra_load` eklendi. Ne uydu ne yer bunları bilir.
- **Yöntem:** telemetri yörünge boyu dilimlere bölünür, her dilim kendi başına çözülür. Sığa ve direnç gerilim–yük–akım ilişkisinden en küçük karelerle; tüketim ve ısıtıcı gölgede bataryadan çekilen güçten; panel oranı güneşte, kanat sıcaklığı ısı modeliyle hesaplanarak bulunur. Art arda iki dilimde olağan farkı aşan değer sapma sayılır. Farkın neye göre arandığı aşağıda, dayanıklılık bölümündedir.
- **Bulunanlar** (bozulma 4. saatte, 21 saatlik uçuş, yalnızca yere inen telemetri):

  | Gizli bozulma | Gerçek | Bulunan |
  |---|---|---|
  | Sığa −%15 | 4,42 Ah | 4,44 Ah |
  | Sığa −%25 ve direnç +%50 | 3,90 Ah, 180 mΩ | 3,91 Ah, 180 mΩ |
  | Panel verimi −%15 | %85 | %85 |
  | Fazla tüketim 0,8 W | 0,80 W | 0,81 W |
  | Isıtıcı bozuk | 0 W | 0,00 W |
  | Bir kanat koptu | %58 | %59 |

  Her birinde yalnızca doğru değer sapma gösterdi. Başlangıç zamanı bir yörünge içinde bulundu. İkiz bunu, veri ilk geçişte (8,5. saat) iner inmez biliyor.
- **Yanlış alarm:** sekiz yörünge düzleminde ve 40 tohumla 1.360 saat sağlıklı uçuşta 2.386 kestirimden hiçbiri bulguya yol açmadı. Bulunabilen en küçük sığa kaybı %7; %6 bulunamıyor, çünkü %5'e kadarı olağan sayılıyor. Manyetometre, termometre, teker ve jiroskop arızaları güç sistemini suçlatmıyor.
- **Ölçümün yakaladığı hatalar:** ilk sürüm, gölgeye girmeyen yörüngelerde 40 koşunun üçünde yanlış alarm verdi; batarya hep doluyken sığa ölçülemez, artık kestirilmiyor. Uçuş yazılımı da 9 V üstünü bozuk ölçüm sayıyordu; yaşlanan batarya şarjda 9,2 V'u aşıyor, sınır 10 V oldu.
- **Sınırı:** yukarıdaki doğruluk, uydu modelin aynısıyken geçerlidir; ayrıldığında ne olduğu aşağıdadır. Isıtıcı sürekli açıkken artan tüketim ısıtıcıya yazılabilir. Batarya sürekli doluysa sığa, gölge yoksa tüketim ölçülemez; arayüz son ölçümün zamanını gösterir.

4b'de eklenenler ve ölçülenler:

- **Dallanma noktası yalnızca telemetriden kurulur.** Yörünge, bir yörünge boyunca inen GPS konumlarına en küçük karelerle uydurulur; doluluk gerilimden, kanat sıcaklığı ısı modelinden, güç değerleri 4a'nın bulgularından gelir. Son telemetriden 7–30 dakika öncesinden dallanınca konum 14 m, hız 2 cm/s, yönelim 0,3°, doluluk %0,1 hatalı. Gizli arızalar, sensör sapmaları ve gerçek uydunun gürültü dizisi dala verilmez.
- **Dallar:** aynen devam; faydalı yük kapatılır/açılır; güvenli moda alınır/bırakılır; ısıtıcı bozulur; bir kanat kopar; batarya yarıya iner; bozulma hiç olmasaydı. Komutlar sıradaki geçişte gider. Her biri 24 saattir; aynı uçuş yazılımı süreç içinde koşar, canlı koşu durmaz. Yedi dal çekirdeklerin yarısıyla yaklaşık 15 saniye sürer.
- **Öngörü gerçekleşenle sınandı** (24 saat, uydunun bildirdiği doluluk; sığası %40 azalmış, direnci %50, tüketimi 1,5 W artmış uydu):

  | Dal | En büyük doluluk farkı | En düşük doluluk, öngörülen / gerçekleşen |
  |---|---|---|
  | Aynen devam | %0,8 | %72,9 / %72,6 |
  | Yük kapatılırsa | %1,5 | %72,9 / %72,6 |
  | Güvenli moda alınırsa | %0,8 | %72,9 / %72,6 |
  | Aynen devam, bozulmalar bilinmeseydi | %16 | %88,4 / %72,6 |

  Sağlıklı uyduda gölgeden dallanan öngörünün farkı %0,4.
- **Ekranın yakaladığı hata:** ilk sürüm son telemetriden dallanıyordu. Uydu o anda gölgedeyse yeni açılan uçuş yazılımı Güneş'i göremiyor, gün doğana dek faydalı yük kapalı kalıyor ve ilk yörünge %6 iyimser çıkıyordu. Dal artık ardından 15 dakika güneş olan son telemetriden başlıyor.
- **Sınırı:** ısıtıcının çalışma süresi doluluk kadar iyi tutmuyor (2,2 saate karşı 1,8; yük kapalıyken 9,3 saate karşı 6,5): batarya sıcaklığı açılma eşiğinin çevresinde gezinir, küçük fark süreyi büyütür. Doluluk uydunun kendi okumasıdır; direnci artmış bataryada gölgede olduğundan düşük görünür. Teker, jiroskop, kontrol ve batarya ölçümü arızaları dalda modellenmez, uydunun güvenli modda kaldığı varsayılır. Kanat kopması, ikizin panel oranı düşükse var olan kayba eklenir.

Dayanıklılık: uydu modele benzemeyince

- **Neden:** simülasyon ile ikiz aynı denklemleri kullandığından 4a'nın sonuçları olduğundan iyi görünüyordu. `[mismatch]` bölümü gerçeği modelden ayırır; ne uçuş yazılımı ne yer bilir. Olağan sayılan farklar: akım ±20 mA ve ±%1, gerilim ±10 mV, gerilim eğrisi ±20 mV, soğukta her derecede %1,5 artan direnç, 40 mΩ kutuplanma, Dünya'dan yansıyan ışığın ürettiği elektrik, %5–20 farklı ısı değerleri. Bunlar temsilidir, belli bir donanımın ölçümü değildir.
- **4a'daki ikiz bunu kaldırmadı.** Sağlıklı uyduda, kabul payı biriminde sapma (1'in üstü yanlış alarm eğilimidir):

  | Fark | Önce | Sonra |
  |---|---|---|
  | Kutuplanma | sığa −3,8, yanlış alarm | −0,03 |
  | Soğukta artan direnç | direnç +1,1, yanlış alarm | +0,57 |
  | Gerilim eğrisi ±20 mV | sığa −1,2 / +1,4 | −0,15 / +0,23 |
  | Akım sensörü ±20 mA | tüketim ∓0,5 | −0,02 |
  | Hepsi birlikte | sığa −4,3, direnç +1,3, yanlış alarm | −0,64, +0,66 |

  Gerilim ölçümünün sabiti, yansıyan ışık ve ısı farkları baştan beri önemsizdi.
- **Akım sapması dolu bataryadan ölçülür:** paneller bolca üretirken bataryaya akım girmiyorsa okunan değer sensörün sapmasıdır.
- **Kutuplanma da dolu bataryadan ölçülür:** akım sıfırken gerilimin yavaşça düşmesinin başka nedeni yoktur. İlk denemede sığayla birlikte uyduruldu; eğri farkıyla karıştı ve bozulmalar kaçtı.
- **Sapma uydunun kendi başlangıcına göre aranır.** Eğri farkı ve soğuktaki direnç yerden ayırt edilemez ama değişmez. İlk üç yörüngedeki ilk iki kestirim başvurudur; tasarımdan üç kabul payından uzaksa başvuru tasarım değeridir. Bu yüzden ayrılıştan önce oluşmuş küçük bir kusur (örneğin %12 düşük sığa) model farkı sayılır; arayüz tasarım değerini de gösterir.
- **Rastgele uydular:** farkları, yörünge düzlemi ve gürültüsü rastgele 24 sağlıklı uydunun (28'er saat) hiçbiri suçlanmadı. %15 sığa kaybı, ölçülebilen 21 uydunun 21'inde bulundu; bulunan kayıp %13–19. Kalan üçü gölgeye girmiyordu. Farklar iki katına çıkınca 24 uydunun birinde yanlış alarm oldu: sığası baştan tasarımın %17 üstünde görünüyordu.
- **Öngörü:** bütün farkları taşıyan, sığası %40 azalmış, direnci %50 artmış uyduda 24 saatlik doluluk öngörüsü en çok %2,6 saptı (modele benzeyen uyduda %0,8). Isıtıcının süresi ise tutmadı: 4,9 saat öngörüldü, 1,2 saat gerçekleşti; ısı değerleri telemetriden kestirilmiyor.
- **Büyüklükler kabalaştı:** `farkli-uydu.toml` görevinde sığa kaybı gerçekte %15 iken %18, direnç artışı %30 iken %44 bulundu. Başvuru uydu henüz ılıkken ölçülüyor; batarya sonra soğuyunca artan direnç yaşlanmaya ekleniyor.
- **Kalan sınır:** akım ölçümünün ölçek hatası (%1) mutlak sığaya olduğu gibi geçer, değişimi etkilemez. Şarjın dolmaya yakın yavaşça kesilmesi modellenmedi; gerçek şarj devresinde dolu batarya ölçütü ona göre ayarlanmalıdır.

Aşamanın bütünü:

- Dış telemetri girişi: gerçek uydu, kart veya kayıtlı veri
- Güncel TLE ile yörünge takibi
- Model parametrelerinin telemetriye göre güncellenmesi: batarya kapasitesi, panel verimi, atalet, artık manyetik moment
- Beklenen ve ölçülen değer farkından sapma tespiti
- "Ya şöyle olsaydı" koşuları: mevcut durumdan dallanıp hızlandırılmış simülasyon

**Çıkış ölçütü:** Gizlice bozulmuş bir parametre (örneğin %15 düşük batarya kapasitesi) yalnızca telemetriden bulunuyor. Sağlıklı koşuda yanlış alarm oranı ölçülmüş.

### Aşama 5: Donanım döngüde (isteğe bağlı)

Kart alınırsa yapılır, önceki aşamaların hiçbiri buna bağlı değildir. Aday: Raspberry Pi 4B. Aynı Cortex-A72'yi kullanır ve RTEMS 6.3'te BSP'si vardır.

- Aynı `fsw-core`, `raspberrypi4b` BSP'siyle
- Gerçek zamanlı mod, en kötü çalışma süresi ve gecikme ölçümü
- Gerçek sensör sürücüleri

**Çıkış ölçütü:** Aşama 1–3 senaryoları kartta geçiyor ve görev süreleri sınırın altında.

Pi 4B prototip kartıdır. Uçuş için radyasyon ve ısı testleri ayrıca gerekir. Raspberry Pi 5 desteği RTEMS'in geliştirme sürümünde henüz erken aşamada, bu yüzden aday değil.

## 6. Test yaklaşımı

| Katman | Ne test edilir | Nerede |
|---|---|---|
| Birim ve özellik testleri | Fizik korunumları, çerçeve çözücü, mod makinesi | Her commit |
| Kapalı çevrim, süreç içi | Tam senaryolar, hızlandırılmış | Her commit |
| Kapalı çevrim, QEMU | Aynı senaryolar RTEMS üzerinde | Her PR |
| Donanım | Zamanlama | Aşama 5, kart alınırsa elle |

Çözücüye rastgele ve bozuk veri de verilir; bozuk çerçeve hiçbir zaman paniğe yol açmamalıdır.

## 7. Riskler

| Risk | Etki | Önlem |
|---|---|---|
| Bare-metal Rust kodu RTEMS BSP'siyle ABI uyuşmazlığı yaşar | Yüksek | D1; float ABI ve FPU bayrakları karşılaştırılır |
| Zaman senkronizasyonu kararsız kalır | Yüksek | Kilitli adım önce, gerçek zamanlı sonra |
| Seri hat yavaş kalır | Orta | D2'de ölçüm; gerekirse ikinci UART veya ağ |
| Kart olmadığı için zamanlama hataları gizli kalır | Orta | Gerçek zamanlılık iddiasında bulunulmaz; ölçüm Aşama 5'e bırakılır |
| Bevy'nin sık ve kırıcı sürümleri | Orta | Sürüm sabitlenir, Bevy yalnızca `twin-viewer` içinde |
| Model gerçeği yansıtmaz | Yüksek | Bağımsız referansla karşılaştırma, varsayımların belgelenmesi |
| Kapsam büyür | Yüksek | Aşama çıkış ölçütleri; Aşama 1 bitmeden yeni alt sistem yok |

## 8. Kararlar

**Verilenler (28 Aralık 2026):** Hedef işlemci Cortex-A72. Şimdilik kart yok; hedef, sonucu bu Mac'te Bevy'de görmek.

**Açık olanlar:**

1. **Gerçek uydu veya telemetri kaynağı var mı?** Yoksa Aşama 4 kayıtlı veya kamuya açık veriyle yapılır.
2. **Uydu özellikleri belli mi?** Kütle, atalet, panel yerleşimi ve batarya bilinmiyorsa temsili 3U değerleri kullanılır.

## Kaynaklar

- [Rust: aarch64-unknown-none](https://doc.rust-lang.org/rustc/platform-support/aarch64-unknown-none.html)
- [Rust: platform desteği](https://doc.rust-lang.org/rustc/platform-support.html)
- [RTEMS: bare-metal Rust](https://docs.rtems.org/docs/6.2/user/rust/bare-metal.html)
- [RTEMS: AArch64 BSP'leri](https://docs.rtems.org/docs/6.3/user/bsps/bsps-aarch64.html)
- [RTEMS: Raspberry Pi 4B](https://docs.rtems.org/docs/6.3/user/bsps/aarch64/raspberrypi4.html)
- [RTEMS: macOS](https://docs.rtems.org/docs/6.2/user/hosts/macos.html)
- [RTEMS sürümleri](https://ftp.rtems.org/pub/rtems/releases/)
- [QEMU: virt makinesi](https://www.qemu.org/docs/master/system/arm/virt.html)
- [QEMU: Raspberry Pi kartları](https://www.qemu.org/docs/master/system/arm/raspi.html)
- [Bevy 0.20](https://bevy.org/news/bevy-0-20/)
- [crates.io](https://crates.io/)
