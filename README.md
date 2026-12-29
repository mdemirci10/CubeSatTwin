# CubeSatTwin

RTEMS, Rust ve Bevy ile yazılmış bir CubeSat dijital ikizi. Uçuş yazılımı gerçek zamanlı işletim sistemi RTEMS'te, sanal
bir Cortex-A72 üzerinde koşar; uydunun fiziği simüle edilir; yerdeki ikiz uyduyu yalnızca telsizden inen telemetriyle
tanır. Uydu donanımı gerekmez, her şey tek bilgisayarda çalışır.

![Fırlatıcıdan dönerek ayrılan uydu dönüşünü yavaşlatıyor](docs/gorseller/sondurme.gif)

*Uydu fırlatıcıdan saniyede 10° dönerek ayrılır; uçuş yazılımı dönüşü manyetik tork çubuklarıyla söndürür. 40 kat hızlı.*

## Neler yapar

### Kendi yönünü bulur

![Uydu Güneş'ten Dünya'ya dönüyor](docs/gorseller/yonelme.gif)

Dönüş sönünce uçuş yazılımı yönelimini Güneş sensörü, manyetometre ve jiroskoptan kestirir, önce panellerini Güneş'e,
sonra tepki tekerleriyle kamerasını (beyaz ok) Dünya'ya çevirir ve faydalı yükü açar. Batarya azalınca veya bir parça
arızalanınca Güneş'e döner; gölgede bataryayı ısıtır.

### Uydunun fark etmediği bozulmayı yerden bulur

![Yer istasyonu geçiş sırasında batarya bozulmasını buluyor](docs/gorseller/ikiz.gif)

Bu görevde batarya 4. saatte gizlice yaşlanır. Uydu Ankara'dan ilk kez 8,5 saat sonra görünür. Kayıtlar indikçe yerdeki
ikiz sığanın 5,2 Ah'ten 4,4 Ah'e düştüğünü, iç direncin arttığını ve bunun ne zaman başladığını bulur.

### "Ya şöyle olsaydı" sorusunu yanıtlar

![Yedi olasılık bir gün ileriye koşuluyor](docs/gorseller/ongoru.gif)

İkiz, bulduğu değerlerle bir gün ileriye yedi olasılığı koşar: aynen devam, faydalı yükü kapatma, bir kanadın kopması,
bataryanın yarıya inmesi gibi. Yeni telemetri geldikçe öngörü gerçekleşenle karşılaştırılır.

## Nasıl çalışır

```mermaid
flowchart LR
    sim["Fizik simülasyonu<br/>yörünge, dönüş, güç, ısı, sensörler"]
    fsw["Uçuş yazılımı<br/>RTEMS + Rust, Cortex-A72"]
    ground["Yer istasyonu<br/>komut, arşiv, alarm"]
    twin["Yerdeki ikiz<br/>kestirim, sapma, öngörü"]
    viewer["Bevy arayüzü"]
    sim -- sensör ölçümleri --> fsw
    fsw -- eyleyici komutları --> sim
    fsw -- "telemetri, yalnızca geçişlerde" --> ground
    ground -- komut --> fsw
    ground --> twin
    sim -- gerçek durum --> viewer
    ground --> viewer
    twin --> viewer
```

- **Aynı uçuş kodu iki yerde koşar:** bu bilgisayarda doğrudan veya QEMU'daki RTEMS'te. Sonuçlar bit düzeyinde aynıdır ve
  testlerle denetlenir.
- **Yer istasyonu gerçeği görmez:** uyduyu günde dört kez, her seferinde 5–9 dakika duyar. Uydu arada kayıt tutar, yer
  istasyonu bunları sonraki geçişte indirir.
- **Her oturum yeniden oynatılabilir** ve kayıtla bit bit karşılaştırılır.

Tasarım kararları, ölçümler ve yol haritası: [docs/PLAN.md](docs/PLAN.md).

## Çalıştırma

Yalnızca [Rust](https://rustup.rs) gerekir (Linux'ta ayrıca
[Bevy'nin sistem kütüphaneleri](https://github.com/bevyengine/bevy/blob/main/docs/linux_dependencies.md)); uçuş yazılımı bu
bilgisayarda çalışır:

```bash
cargo run -p twin-viewer
```

Uçuş yazılımı RTEMS üzerinde, QEMU'daki sanal Cortex-A72'de (aşağıdaki kurulumdan sonra):

```bash
cargo run -p twin-viewer -- --fsw qemu
```

Grafiksiz koşu, CSV çıktısı:

```bash
cargo run -p twin-runner -- --seconds 6000
```

## Yer istasyonu

Sol panel uydunun gerçek durumunu, sağ panel yer istasyonunun telsizden öğrendiğini gösterir. Sağdaki
düğmelerle verilen komut görüş yokken bekler, geçiş başlayınca gönderilir. İlk geçiş 8 saat 25 dakika
sonradır; 1000× hızda yarım dakika beklenir. Geçiş sırasında hız kendiliğinden 20×'e iner.

Kayıtlar indikçe alt paneldeki **Zaman çizelgesi (yer)** sekmesi dolar; geçişler arasında yaşanan arızalar alarm
olarak görünür. Örnek:

```bash
cargo run -p twin-viewer -- --mission missions/isitici-kaybi.toml --speed 1000 --plot cizelge
```

Komutlar açılışta da verilebilir (`twin-runner` da aynı seçeneği alır):

```bash
cargo run -p twin-viewer -- --speed 1000 --command guvenli-mod --command ping
```

`--command` için `ping`, `guvenli-mod`, `goreve-don`, `yuk-ac`, `yuk-kapat` ve `ariza-sil` vardır.

## Yerdeki ikiz

Yer istasyonu uydunun batarya sığasını, iç direncini, fazla tüketimini, ısıtıcı gücünü ve panel üretimini yalnızca inen
telemetriden kestirir; devreye alındığı günden sapanı ne zaman başladığıyla bildirir. Bu görevde batarya 4. saatte gizlice yaşlanır,
uydu fark etmez, ikiz ilk geçişte bulur:

```bash
cargo run -p twin-viewer -- --mission missions/batarya-yaslanmasi.toml --speed 1000 --plot ikiz
```

Görev dosyasına `battery_aging`, `solar_degradation` veya `extra_load` ekleyerek başka gizli bozulmalar deneyebilirsiniz.
Gerçek uydu modele hiçbir zaman tam benzemez. `[mismatch]` bölümü sensör sapması, farklı gerilim eğrisi, batarya
kutuplanması gibi farklar ekler; `missions/farkli-uydu.toml` hepsini birden taşır.

`twin-runner` bulguları koşunun sonunda yazar. Yanlış alarm oranının ve model farkının etkisinin ölçümü (birkaç dakika):

```bash
cargo test -p twin-runner --test health --test mismatch -- --ignored --nocapture
```

### "Ya şöyle olsaydı"

Alttaki "Öngörü (yer)" sekmesi, yerin bildiği son hâlden bir gün ileriye yedi dal koşar: aynen devam, faydalı yükü
kapatma, güvenli moda alma, ısıtıcının bozulması, bir kanadın kopması, bataryanın yarıya inmesi ve bozulmalar hiç
olmasaydı. Canlı koşu bu sırada sürer. Yeni telemetri indikçe gerçekleşen, öngörünün üstünde yeşil noktalarla görünür:

```bash
cargo run -p twin-viewer -- --mission missions/batarya-yaslanmasi.toml --speed 1000 --plot ongoru
```

`twin-runner`, `--forecast` verilince öngörüleri koşunun sonunda yazar:

```bash
cargo run -p twin-runner -- --mission missions/batarya-yaslanmasi.toml --seconds 76000 --forecast > /dev/null
```

## Oturum kaydı ve geri oynatma

```bash
cargo run -p twin-viewer -- --record oturum.toml
```

```bash
cargo run -p twin-viewer -- --replay oturum.toml
```

Kayıt görev dosyasını ve verdiğiniz komutları saklar; oynatma koşuyu bunlardan yeniden hesaplar ve kayıtla bit bit aynı
olduğunu denetler. Alttaki çubukla istediğiniz ana gidersiniz, turuncu çizgiler operatörün işlemleridir. `--seek SANİYE`
oynatmayı o andan başlatır.

- Var olan dosyanın üstüne yazılmaz. **Baştan başlat** yeni bir dosyaya geçer (`oturum-2.toml`).
- `--fsw qemu` ile alınan kayıt QEMU olmadan da oynar.
- Kayıt, alındığı yazılım sürümüyle oynar; kod değiştiyse ekran oynatmanın nerede ayrıldığını söyler.
- `twin-runner` da `--record` ve `--replay` alır; oynatma kayıttan ayrılırsa hata koduyla çıkar.

## Görevler

| Dosya | Ne olur |
|---|---|
| [donus-sondurme.toml](missions/donus-sondurme.toml) | Varsayılan; arıza yok |
| [manyetometre-kaybi.toml](missions/manyetometre-kaybi.toml) | 20. dakikada manyetometre susar, güvenli moda geçilir |
| [jiroskop-sapmasi.toml](missions/jiroskop-sapmasi.toml) | 4. saatte jiroskop yanlış ölçer; uydu onsuz, tork çubuklarıyla Güneş'e yönelir |
| [teker-takilmasi.toml](missions/teker-takilmasi.toml) | 4. saatte bir tepki tekeri takılır; uydu tekerleri bırakır |
| [kanat-kaybi.toml](missions/kanat-kaybi.toml) | 2. saatte kanatlar kopar; uydu dolmak için Güneş'e, görev için Dünya'ya dönüşümlü bakar |
| [batarya-yaslanmasi.toml](missions/batarya-yaslanmasi.toml) | 4. saatte batarya gizlice yaşlanır; uydu fark etmez, yerdeki ikiz bulur |
| [farkli-uydu.toml](missions/farkli-uydu.toml) | Sensörleri, bataryası ve ısı değerleri modele benzemeyen uydu; bataryası ayrıca gizlice yaşlanır |
| [isitici-kaybi.toml](missions/isitici-kaybi.toml) | 4. saatte batarya ısıtıcısı bozulur; donmaya yaklaşan batarya faydalı yükle ısıtılır |

```bash
cargo run -p twin-viewer -- --mission missions/kanat-kaybi.toml --speed 1000 --plot batarya
```

`--plot` için `donus`, `yonelme`, `batarya`, `sicaklik`, `cizelge`, `ikiz` ve `ongoru` vardır.

Başka bir uydu, yörünge veya arıza için bir dosyayı kopyalayıp değiştirin.

## RTEMS kurulumu

1. QEMU 9 veya üstü (`raspi4b` makinesi için). macOS'ta: `brew install qemu`
2. Rust hedefi: `rustup target add aarch64-unknown-none`
3. Araç zinciri ve BSP, `~/rtems/6` altına. GCC kaynaktan derlendiği için uzun sürer:

   ```bash
   tools/install-rtems.sh
   ```

4. Uçuş yazılımı:

   ```bash
   fsw/rtems/build.sh
   ```

## Testler

```bash
cargo test
```

RTEMS ile bu bilgisayardaki sonucun bit düzeyinde aynı olduğunu sınar (QEMU gerekir):

```bash
cargo test -p twin-runner --test qemu -- --ignored --nocapture
```

Bu belgedeki hareketli görüntüleri yeniden üretir (ffmpeg gerekir):

```bash
tools/readme-gorselleri.sh
```

Her iki test takımı da GitHub Actions'ta çalışır: [.github/workflows/ci.yml](.github/workflows/ci.yml).

## Yapı

| Klasör | İçerik |
|---|---|
| `crates/fsw-core` | Uçuş görevlerinin mantığı (ADCS, FDIR, EPS, TMTC), `no_std`; Mac'te ve RTEMS'te aynı kaynak |
| `crates/sim-core` | Yörünge, dönüş, manyetik alan, atmosfer, tepki tekerleri, sensörler, güç, ısı, telsiz, arızalar |
| `crates/ground` | Görev kontrol: komut sırası, kayıt indirme, arşiv, alarmlar; yalnızca paketleri görür |
| `crates/health` | Yerdeki ikiz: güç sisteminin ve uydunun son hâlinin telemetriden kestirimi, sapma tespiti |
| `crates/twin-protocol` | Seri hat çerçeveleri, CCSDS/PUS paketleri |
| `crates/twin-runner` | Kilitli adım, QEMU yönetimi, oturum kaydı ve geri oynatma, öngörüler, CSV |
| `crates/twin-viewer` | Bevy arayüzü |
| `missions` | Uydu, yörünge, yer istasyonu, başlangıç durumu ve arızalar (TOML) |
| `docs` | Plan, ölçümler ve görüntüler |
| `tools` | RTEMS kurulumu ve README görüntüleri için betikler |
| `fsw/rtems` | RTEMS görevleri, kuyrukları ve Rust kabuğu |

## Bilinen sadeleştirmeler

- Manyetik alan IGRF-14'tür ve yalnızca Dünya'nın çekirdeğinden gelen alanı verir; kabuk ve uzay kaynaklı alanlar (sakin günde
  onlarca nT) yoktur. 2025–2030 dışındaki tarihlerde en yakın yılın alanı kullanılır.
- Yörüngede çekimin yalnızca J2 terimi ve sürükleme vardır. Bırakılan kuvvetler konumu bir günde yaklaşık 0,8 km kaydırır
  ([karşılaştırma](crates/sim-core/tests/orbit.rs)).
- Güneş etkinliği koşu boyunca sabittir, rüzgâr yoktur.
- Uydu özellikleri temsilidir, gerçek bir uyduya ait değildir.
- Paneller birbirini gölgelemez, batarya kendiliğinden yaşlanmaz (görev dosyasıyla yaşlandırılabilir); bataryanın direnci ve sığası sıcaklıkla değişmez.
- Isı modeli üç düğümlüdür: gövde, kanatlar ve batarya. Yüzeyler birbirini görmez, Dünya'nın yansıttığı ışık ve ışıması
  her yerde ortalama değerindedir. Isı sığaları ve yüzey özellikleri temsilidir.
- Batarya boşalınca gerçek uydu kapanır; burada ekran uyarır ama uçuş yazılımı çalışmayı sürdürür.
- Uçuş yazılımının alan modeli simülasyonunkinden kabadır (8'e 13. derece) ama aynı katsayılara dayanır; gerçekte fark biraz
  daha büyük olur.
- Güneş sensörü her yönü görür, tekerlerin sürtünmesi ve titreşimi yoktur, Güneş basıncı kuvvet ve tork uygulamaz.
- Tork çubuklarının manyetometreyi bozmadığı varsayılır.
- Kilitli adımda ve QEMU'da gerçek zamanlama ölçülemez; RTEMS görevleri de bu modda aynı anda yarışmaz,
  sırayla çalışır.
- Telsiz antenleri her yöne aynı kazançla bakar, uydunun yönelimi hattı etkilemez. Hava kaybı sabittir. Vericinin
  gücü taban yükün içinde sayılır.
- Yerdeki ikiz simülasyonla aynı denklemleri kullanır; `[mismatch]` yazılmayan görevlerde uydu modelin tıpatıp aynısıdır
  ve kestirimler gerçekte beklenenden iyi görünür.
- Telekomutlarda kimlik doğrulama yoktur; gerçek bir uyduda olmalıdır.
- Yer istasyonu yörüngeyi hatasız bilir; geçiş öngörüsü uydunun gerçek konumundan başlar.
- Uydu 30 saniyede bir durum ve bütün olayları saklar; aradaki saniyelik telemetri görüş dışında kaybolur. Bellek
  yaklaşık 25 saatliktir.
- Dünya'da kıta yoktur, yalnızca 15°'lik enlem/boylam ağı vardır.

## Lisans

[MIT](LICENSE)
