# Güneşi takip eden güneş paneli

[English](README.md) | Türkçe

[![Build](https://github.com/enesdaggg/Sun_Tracking_Solar_Panel/actions/workflows/build.yml/badge.svg)](https://github.com/enesdaggg/Sun_Tracking_Solar_Panel/actions/workflows/build.yml)

Küçük bir güneş panelini iki eksende en parlak ışığa çeviren STM32F4 yazılımı. Işığın yönünü dört LDR (ışığa duyarlı direnç) bulur, paneli iki SG90 servo sağa/sola ve yukarı/aşağı döndürür.

<p align="center">
  <img src="docs/prototype.jpg" width="420" alt="Prototip: iki servolu düzeneğe bağlı güneş paneli ve yanında artı şeklindeki sensör gölgeliği">
</p>

## Nasıl çalışır?

LDR'ler, panelle birlikte dönen artı şeklindeki bir gölgeliğin dört bölmesinde durur. Işık bir yandan gelince gölgelik diğer yandaki sensörleri gölgede bırakır ve okunan değerler farklılaşır. Panel ışığa tam dönükken dört değer birbirine yakındır.

![Gölgeliğin çevresindeki dört sensör ve ışık yandan geldiğinde oluşan gölge](docs/sensors.tr.svg)

ADC1 sensörleri sürekli tarar, DMA da sonuçları bir tampona yazar. Ana döngü yaklaşık 40 ms'de bir tampondan tamamlanmış bir taramayı alır, değerleri ikişer ikişer toplar ve her servoyu en fazla bir küçük adım oynatır:

```mermaid
flowchart TD
    A[Dört sensörü oku] --> B{"Sol ve sağ arasındaki<br/>fark 240'tan büyük mü?"}
    B -- evet --> C[Sağ/sol servoyu bir adım oynat]
    B -- hayır --> D{"Üst ve alt arasındaki<br/>fark 240'tan büyük mü?"}
    C --> D
    D -- evet --> E[Yukarı/aşağı servoyu bir adım oynat]
    D -- hayır --> F[40 ms bekle]
    E --> F
    F --> A
```

Daha küçük farklar dikkate alınmaz, yoksa panel dengeli ışıkta sürekli titrerdi. Servolar kodda belirlenen sınırlarda durur, ADC'den veri gelmezse de yerinde kalır.

50 Hz'lik servo sinyalini TIM2 üretir. Sayaç 3 MHz'de çalıştığı için 3 sayım 1 µs darbe genişliğine denk gelir.

## Donanım

- STM32F407G-DISC1 (STM32F4DISCOVERY) kartı
- 2 × SG90 servo
- 4 × LDR
- 4 × 10 kΩ direnç
- Güneş paneli; prototipte 4,2 V, 100 mA'lik bir panel kullanıldı

![Bağlantı şeması: ADC pinlerinde dört LDR gerilim bölücü, PWM pinlerinde iki servo](docs/wiring.tr.svg)

| Pin | Çevre birimi | Bağlandığı yer |
| --- | --- | --- |
| PB0 | ADC1_IN8 | Sol üst LDR |
| PB1 | ADC1_IN9 | Sol alt LDR |
| PC1 | ADC1_IN11 | Sağ alt LDR |
| PC2 | ADC1_IN12 | Sağ üst LDR |
| PA15 | TIM2_CH1 | Sağ/sol servo sinyali |
| PA1 | TIM2_CH2 | Yukarı/aşağı servo sinyali |

Her LDR'nin bir ucu GND'ye, 10 kΩ'luk direnci ise beslemeye bağlıdır. Bu yüzden ışık arttıkça okunan değer düşer.

Devreyi kurmadan önce:

- Prototipte LDR bölücüleri 5 V ile besleniyordu. STM32F407'nin pinleri analog modda 5 V'a dayanıklı olmadığı için şemada kartın 3V pini kullanıldı. Yazılımın ilk hâli yalnızca 5 V'luk bölücülerle çalıştırıldı. 3 V'ta farklar küçülür ve `SUN_TRACKER_DEADBAND` değerini düşürmek gerekebilir.
- İki servo, bir USB portunun verebileceğinden fazla akım çekebilir. Servolar hareket ederken kart yeniden başlıyorsa servolara ayrı bir 5 V besleme verin ve bu beslemenin GND'sini karta bağlayın.

## Derleme

### STM32CubeIDE

File > Import > Existing Projects into Workspace yolunu izleyip repo klasörünü seçin, ardından derleyip çalıştırın. Çevre birimi ayarları `SunTrackingSolarPanel.ioc` dosyasındadır.

### CMake

CMake 3.22 veya üstü, Ninja ve `PATH` üzerinde Arm GNU araç zinciri (`arm-none-eabi-gcc`) gerekir.

```sh
cmake --preset release
cmake --build --preset release
```

Karta STM32CubeProgrammer ile yüklemek için:

```sh
STM32_Programmer_CLI -c port=SWD -w build/release/SunTrackingSolarPanel.elf -rst
```

## Ayarlar

Başlangıç konumları, sınırlar, adım boyları ve ölü bant [`Core/Inc/sun_tracker.h`](Core/Inc/sun_tracker.h) dosyasındadır. Servo sınırları prototipin düzeneğine göre ayarlandı. Servolara güç vermeden önce bu sınırları kendi düzeneğinizle karşılaştırın, çünkü mekanik sınıra dayanıp zorlanan servo zarar görebilir.

Bir eksen ışıktan uzağa dönüyorsa o eksenin servosu ters takılmıştır. O eksendeki iki sensör çiftinin yerini değiştirin.

Yazılım, sensör değerlerini ve servo konumlarını SWO üzerinden yazdırır. Bunları STM32CubeIDE'de görmek için hata ayıklama ayarlarında Serial Wire Viewer'ı 168 MHz çekirdek saatiyle etkinleştirin, sonra SWV ITM Data Console'da 0 numaralı portu açın.

## Testler

`Core/Src/sun_tracker.c` içindeki takip mantığı HAL kullanmaz, bu yüzden testleri bilgisayarda çalışır:

```sh
cmake -S tests -B build/tests -G Ninja
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
```

## Klasör yapısı

```
Core/       Uygulama kodu ve CubeMX'in ürettiği ayar kodu
Drivers/    ST HAL ve CMSIS
cmake/      CMake derlemesi için araç zinciri dosyası
docs/       Fotoğraf ve çizimler
tests/      Takip mantığının bilgisayarda çalışan testleri
```

## Lisans

[MIT lisansı](LICENSE) bu repodaki özgün çalışmayı kapsar: takip modülü, testler, CMake ve CI dosyaları, belgeler ve CubeMX'in ürettiği dosyalarda `USER CODE` işaretleri arasındaki kod.

`Core/` içindeki üretilmiş dosyaların geri kalanı, başlangıç dosyası ve linker betikleri STMicroelectronics'e aittir; her dosyanın başındaki bildirim geçerlidir. ST HAL ve CMSIS için `Drivers/` içindeki lisans dosyaları geçerlidir.
