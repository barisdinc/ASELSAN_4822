# ASELSAN 48xx Upgrade Kit (MV 4822 VHF / MV 4826 UHF)
**Raspberry Pi Pico 2 W (RP2350)** tabanlı, **ASELSAN 4822 (VHF) ve 4826 (UHF)** telsizler için geliştirilmiş modern kontrol, WebUI, ses, APRS ve SSTV yükseltme kartı.

## PCB
<p align="center">
  <img src="images/img1.png" alt="" height="300">
  <img src="images/img2.png" alt="" height="300">
  <img src="images/img3.png" alt="" height="300">
  <img src="images/img4.png" alt="" height="300">
</p>

## Schematic
![Schematic](schematic/SCH_Schematic.png)

---

## 🚀 Güncel Sürüm: v3.6 (Robot36-Stili SSTV + 16-Bit 4×ADC Ses Motoru)

### 📺 1. Dahili SSTV Alıcı (Decoder) & Verici (Encoder) — `3. SSTV` Sekmesi
[`xdsopl/robot36`](https://github.com/xdsopl/robot36) mimarisinden esinlenilen, tarayıcı üzerinde çalışan sıfır bağımlılıklı gerçek zamanlı SSTV DSP motoru:
* **Desteklenen 15 Standart Mod:**
  * **Robot:** `Robot 36` (VIS 8), `Robot 72` (VIS 12)
  * **Martin:** `Martin 1` (VIS 44), `Martin 2` (VIS 40)
  * **Scottie:** `Scottie 1` (VIS 60), `Scottie 2` (VIS 56), `Scottie DX` (VIS 76)
  * **PD (ISS Uyumlu):** `PD 50` (VIS 99), `PD 90` (VIS 92), `PD 120` (VIS 95 — ISS HD), `PD 160` (VIS 98), `PD 180` (VIS 96), `PD 240` (VIS 97), `PD 290` (VIS 94)
  * **Wraase:** `SC2-180` (VIS 55)
* **Hassas Alıcı (Decoder) & Hata Düzeltme:**
  * **4× Donanımsal ADC Oversampling + 16-Bit PCM Akışı (`/api/audio_rx?fmt=16`):** RP2350 `GP26 (ADC0)` üzerinden +6 dB daha temiz taban gürültüsü ve zayıf sinyallerde sıfır kuantalama kaybı.
  * **41-Tap Blackman-Harris FIR Filtre (>78 dB bant dışı bastırma)** + **Koherent 1200 Hz Sync Rezonatörü**.
  * **Canlı 256-Noktalı FFT Spektrum Waterfall (900–2600 Hz)** ve satır satır anında akan görüntü taraması (canlı tarama imleci + otomatik galeri + PNG indirme).
  * **VIS'siz Yakalama & Kendini İyileştirme:** Başlığı (VIS) kaçırılan yayınlarda tam satır geniş aramayla 1200 Hz sync kilitleme, 3 ardışık sync aralığından otomatik mod tanıma, her 36 satırda bir ve kare sonunda **Theil-Sen RANSAC** otomatik eğim düzeltme.
  * **Kayıpsız Canlı Yeniden Çözme:** Ham demodüle frekans tamponu üzerinden **🔍 Mod & Sync Otomatik Bul (15 mod tarak filtresi)**, **📐 RANSAC Otomatik Eğim**, **FM Parazit (3/5-Tap Median + Chroma Yumuşatma)**, **Frekans Ofseti (`±150 Hz`)**, **Eğim (`±3%`)** ve **Yatay Faz (`±50%`)** ince ayarları.
  * **Hızlı Frekans & Monitör Çubuğu:** Tek tıkla `145.800 ISS SSTV`, `144.500 VHF`, `433.400 UHF` ayarı ve `Squelch Aç (Monitör)`.
* **Verici (Encoder):**
  * JPG/PNG görsel yükleme veya tek tıkla renkli SMPTE test kartı + çağrı işareti / QTH metin bindirme (overlay).
  * 8 kHz faz-sürekli sinüs sentezleyici, **16 KB (2.05 sn) donanım zamanlamalı TX ring tamponu (`/api/sstv_tx`)** ve 310 sn SSTV TOT koruması.
  * Canlı telsizden TX, tarayıcıda ses önizleme, **dahili loopback test** ve 16-bit WAV indirme.

### 📻 2. WebUI Canlı Ön Panel, Ses Motoru, APRS, CHIRP ve OTA
* **İlk Kurulum Portalı:** Sıfır cihazda `DLS_ASELSAN_KIT` (`deeplabstudio`) Hotspot açar; çağrı işareti, VHF/UHF bandı ve WiFi şifresi kaydedilince `ASELSAN_<ÇAĞRIİŞARETİ>` olarak başlar.
* **Canlı Ön Panel & Çift Telsiz (VHF + UHF):** Anlık frekans, kanal, röle shift, CTCSS ton, 5 kademeli dijital histerezisli squelch, HI/LO güç, VFO/MR ve ağdaki ikinci telsizi otomatik keşfedip yan yana kontrol etme.
* **Canlı Web Ses RX/TX:** Tarayıcı üzerinden 8 kHz dinleme ve Web Bas-Konuş (PTT) + açık CORS REST API (`/api/live`, `/api/audio_rx`, `/api/audio_tx`, `/api/sstv_tx`).
* **APRS Beacon:** Konum, SSID, durum mesajı, periyodik gönderim ve kara/ISS frekans ayarları.
* **50 Hafıza Kanalı (CHIRP CSV):** CHIRP uyumlu CSV dışa/içe aktarma ve EEPROM saklama.
* **Kablosuz OTA Güncelleme:** LittleFS (1.5 MB) destekli `.bin` OTA güncelleme ve uzaktan yeniden başlatma / fabrika ayarları.

---

## ⚙️ Donanım Notu (5V Regülatör Yükseltmesi)
Orijinal ASELSAN 4822/4826 K3 kartındaki **`TD1` (`LP2950-5.0`, TO-92)** regülatör yalnızca **100 mA** akım verebildiğinden, Raspberry Pi Pico 2 W'nin WiFi AP açılışındaki tepe akımında (200–300 mA) 5V hattı çökebilir.
* **Önerilen Yükseltme:** `TD1` regülatörünü **`78M05` (500 mA)**, **`LM7805` (1A)**, **`AMS1117-5.0` (800 mA)** veya 3 bacaklı anahtarlamalı **`Recom R-78E5.0-0.5` / `Traco TSR 1-2450`** ile değiştirmeniz önerilir *(bacak dizilimini lehimlemeden önce multimetre ile doğrulayınız)*.

---

## 🛠️ Derleme ve Yükleme (PlatformIO)
```bash
cd RaspiPico_TA2DMX/Firmware
pio run -e rpipico2w
pio run -e rpipico2w -t upload
```
*(Alternatif olarak derlenen `.pio/build/rpipico2w/firmware.bin` dosyası WebUI **6. Sistem & Güncelleme** sekmesinden kablosuz OTA ile yüklenebilir.)*

## Geliştirici
[Uğur ALTINSOY (TA2DMX)](https://github.com/uguraltinsoy)
