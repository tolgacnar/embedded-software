# 🚀 MPU6050 Aviyonik Sistem ve Web Görselleştirme Projesi

Bu proje, bir **Arduino Uno** ve **MPU6050 (İvmeölçer ve Jiroskop)** sensörü kullanılarak donanımdan web arayüzüne kadar uzanan tam teşekküllü bir aviyonik (havacılık elektroniği) laboratuvarıdır. Sensörden alınan ham veriler karmaşık matematiksel filtrelere (Kalman ve Complementary) sokulmuş, ardından çift integral ve kinematik matrislerle işlenerek web üzerinde gerçek zamanlı bir 3D simülasyona ve uzay oyunlarına dönüştürülmüştür.

---

## 💻 1. Gömülü Sistem (Donanım ve Firmware)

Sistemin kalbi olan Arduino kodu (`src/main.cpp`), ham sensör verilerini anlamlı fiziksel niceliklere çevirmek için şu algoritmaları kullanır:

### a) I2C Okuması ve İlk İşleme
`Adafruit_MPU6050` kütüphanesi ile ivme (`ax, ay, az`) ve jiroskop (`gx, gy, gz`) verileri saniyede ~50 defa (50Hz) okunur. İvmeölçer verileri trigonometrik `atan2` fonksiyonuyla kaba `Pitch` ve `Roll` açılarına dönüştürülür.

### b) Kalman Filtresi (KalmanFilter.h)
İvmeölçer uzun vadede doğru açıyı verse de çok titreşimlidir. Jiroskop ise anlık olarak kusursuzdur ancak zamanla (drift) kayma yapar. Projemizde yer alan özel bir **Kalman Filtresi**, bu iki sensörün iyi yanlarını alır: Jiroskobun anlık hızını ivmeölçerin yerçekimi referansıyla düzeltir. Sonuç: Titreşimsiz ve sapma yapmayan mükemmel `kalPitch` ve `kalRoll` açıları.

### c) Euler Kinematik ve Complementary (Tamamlayıcı) Filtre
Gelişmiş havacılık standartlarında, sensörün gövde eksenindeki (Body-Frame) dönüş hızları doğrudan Euler (Global) açıları değildir.
- **Rotation Matrix (Rotasyon Matrisi):** `gx, gy, gz` hızları, karmaşık trigonometrik matris denklemleriyle uzaydaki gerçek Euler dönüş hızlarına (`rollRate, pitchRate, yawRate`) çevrilir.
- **Complementary Filtre:** Bu hızlar, ivmeölçerden gelen açılarla %96 (Jiroskop) ve %4 (İvmeölçer) oranında basit ama etkili bir formülle harmanlanır. Çıktı olarak `compPitch, compRoll, compYaw` elde edilir.

### d) 3D Mesafe Ölçümü (Çift İntegral)
Sensörün hangi açıda durduğunu bulduktan sonra, yerçekiminin (1G = 9.81 m/s²) etkisini X, Y, Z ivmelerinden çıkarıyoruz. Geriye sadece roketin/sensörün "net itki ivmesi" kalıyor.
- **1. İntegral:** İvme x Zaman = **Hız** (Drifti engellemek için hafif sürtünme uygulanır).
- **2. İntegral:** Hız x Zaman = **Konum (Mesafe)**.
Bu sayede `distX, distY, distZ` fiziksel öteleme değerleri hesaplanır.

---

## 🔌 2. Haberleşme (Serial Protokol)

Arduino, ürettiği bu 9 farklı veriyi saniyede 50 kere bilgisayara gönderir. Veriler basit, hızlı ve ayrıştırması kolay olan virgülle ayrılmış **CSV** formatında gönderilir. Baud rate gecikmeyi minimuma indirmek için **115200** olarak ayarlanmıştır.

`Örnek Çıktı: 12.45, -5.32, 45.10, 0.002, -0.015, 0.040, 12.50, -5.20, 45.05`
*(Sırasıyla: Kalman P/R/Y, Mesafe X/Y/Z, Complementary P/R/Y)*

---

## 🌐 3. Web Arayüzü (Web Serial API & Three.js)

`visualizer/index.html` dosyası projenin beynidir. Hiçbir harici Python veya Node.js sunucusuna ihtiyaç duymadan, modern tarayıcıların **Web Serial API**'sini kullanarak doğrudan USB portundan Arduino ile konuşur. Gelen CSV verilerini anında ayrıştırır ve ekrana yansıtır.

### 📊 Dashboard (Analiz Modu)
Gelen veriler büyük göstergelerle (Gauges) anlık olarak ekrana basılır ve `Chart.js` kütüphanesi kullanılarak son 150 verinin çizgi grafikleri canlı olarak oluşturulur.

### 📐 3D Transform Modu
Arduino'da hesaplanan **Complementary Euler Açıları** ve **Çift İntegral Mesafeleri**, `Three.js` oyun motoru ile ekranda dönen ve ilerleyen bir 3D Sensör Kutusuna aktarılır. Siz fiziksel sensörü ittikçe ekrandaki model de ilerler. Altından kayan grid (ızgara) animasyonuyla ilerleme hissi pekiştirilir.

---

## 🎮 4. Oyunlaştırma (3D Oyun Motoru)

Sadece veri analiziyle kalmayıp, sensörü bir oyun denetleyicisine (Joystick) çevirdik!

### Oyun 1: Engelden Kaçış
Sensörün **Kalman Pitch ve Roll** açılarını kullanarak uçağınızı (roket) ekranda sağa-sola, yukarı-aşağı yatırırsınız. Üzerinize gelen küplerden kaçarak hayatta kalmaya çalışırsınız. Kısa kablo veya masaüstü kullanımına uygun şekilde, milimetrik bilek hareketlerine duyarlı (1.5x çarpan) bir yapısı vardır.

### Oyun 2: Mekanik Uçuş ve Turbo
Bu modda oyun mekaniği tam bir Uçuş Simülatörüne döner. 
- Roket otomatik olarak sonsuz uzayda ileri uçar. Siz sensörü bir Joystick gibi eğerek (Açısal olarak) rotayı değiştirir, yeşil halkaları toplamaya çalışırsınız.
- **Turbo/Boost Mekaniği:** Sensörü masada "Mesafe Algoritmasını" tetikleyecek şekilde aniden **ileri ittiğinizde**, oyun bu fiziksel ivmeyi algılar ve roketin hızını 3.5 katına çıkararak ekranda bir turbo flaşı patlatır!

---

## 🛠️ Kurulum ve Çalıştırma

1. **Gömülü Yazılım:** `src/main.cpp` dosyasını PlatformIO (veya Arduino IDE) ile derleyip Arduino Uno'nuza yükleyin.
2. **Web Sunucusu:** Terminalden `visualizer` klasörüne girip `python -m http.server 8080` komutuyla yerel bir sunucu başlatın.
3. Tarayıcınızdan `http://localhost:8080/` adresine gidin.
4. **"🔌 Bağlan"** butonuna tıklayıp listeden Arduino'nun bağlı olduğu portu seçin.
5. Verilerin akmasını izleyin ve menüden istediğiniz moda geçin!
