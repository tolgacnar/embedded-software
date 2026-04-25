#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include "KalmanFilter.h"

Adafruit_MPU6050 mpu;

// Pitch (X ekseni) ve Roll (Y ekseni) için ayrı Kalman filtreleri
KalmanFilter kalmanPitch;
KalmanFilter kalmanRoll;

// Zamanlama
unsigned long prevTime = 0;

// RAD_TO_DEG zaten Arduino.h içinde tanımlı (57.2957...)

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println("MPU6050 + Kalman Filtresi Baslatiliyor...");

  if (!mpu.begin()) {
    Serial.println("HATA: MPU6050 bulunamadi!");
    while (1) { delay(10); }
  }
  Serial.println("MPU6050 bulundu!");

  // Sensör ayarları
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // İlk ölçümü al ve Kalman filtrelerinin başlangıç açısını ayarla
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  float accelPitch = atan2(accel.acceleration.y,
                           sqrt(accel.acceleration.x * accel.acceleration.x +
                                accel.acceleration.z * accel.acceleration.z)) * RAD_TO_DEG;
  
  float accelRoll  = atan2(-accel.acceleration.x,
                            accel.acceleration.z) * RAD_TO_DEG;

  kalmanPitch.setAngle(accelPitch);
  kalmanRoll.setAngle(accelRoll);

  prevTime = micros();

  Serial.println();
  Serial.println("Pitch(deg)  Roll(deg)  AccPitch  AccRoll  Sicaklik(C)");
  Serial.println("------------------------------------------------------");
  delay(100);
}

void loop() {
  // Zaman farkını hesapla (saniye cinsinden)
  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0f;
  prevTime = now;

  // Sensör verilerini oku
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  // === İvmeölçerden açı hesapla (referans, gürültülü) ===
  float accelPitch = atan2(accel.acceleration.y,
                           sqrt(accel.acceleration.x * accel.acceleration.x +
                                accel.acceleration.z * accel.acceleration.z)) * RAD_TO_DEG;

  float accelRoll  = atan2(-accel.acceleration.x,
                            accel.acceleration.z) * RAD_TO_DEG;

  // === Jiroskop açısal hızları (derece/saniye) ===
  float gyroPitchRate = gyro.gyro.x * RAD_TO_DEG;
  float gyroRollRate  = gyro.gyro.y * RAD_TO_DEG;

  // === Kalman filtresi uygula ===
  float kalPitch = kalmanPitch.update(accelPitch, gyroPitchRate, dt);
  float kalRoll  = kalmanRoll.update(accelRoll, gyroRollRate, dt);

  // Yaw (Z ekseni rotasyonu) - Kalman için basit integral (oyunlarda hala kullanılıyor)
  static float kalYaw = 0;
  float gyroYawRate = gyro.gyro.z * RAD_TO_DEG;
  if (abs(gyroYawRate) > 1.0) { kalYaw += gyroYawRate * dt; }

  // =========================================================
  // === COMPLEMENTARY FILTER VE EULER KİNEMATİK MATRİSİ ===
  // =========================================================
  
  static float compPitch = 0, compRoll = 0, compYaw = 0;
  
  // Açıları radyana çevir (Kinematik matris için önceki durum gereklidir)
  float phi = compRoll * DEG_TO_RAD;
  float theta = compPitch * DEG_TO_RAD;

  // Jiroskop verileri (Radyan/sn)
  float p = gyro.gyro.x;
  float q = gyro.gyro.y;
  float r = gyro.gyro.z;

  // Rotation Matrix kullanılarak Body-Frame'den Global Euler Hızlarına Dönüşüm
  // (Uzay mekiği ve havacılıkta kullanılan standart rotasyon kinematik denklemleri)
  float rollRate  = p + sin(phi)*tan(theta)*q + cos(phi)*tan(theta)*r;
  float pitchRate = cos(phi)*q - sin(phi)*r;
  float yawRate   = (sin(phi)/cos(theta))*q + (cos(phi)/cos(theta))*r;

  // Hızları derece/sn'ye çevir
  rollRate *= RAD_TO_DEG;
  pitchRate *= RAD_TO_DEG;
  yawRate *= RAD_TO_DEG;

  // Complementary Filter Katsayısı (Alfa: Jiroskop ağırlığı, İvmeölçer: 1-Alfa)
  float alpha = 0.96;

  // İvmeölçer zaten accelPitch ve accelRoll olarak hesaplanmıştı
  compRoll  = alpha * (compRoll + rollRate * dt) + (1.0 - alpha) * accelRoll;
  compPitch = alpha * (compPitch + pitchRate * dt) + (1.0 - alpha) * accelPitch;
  
  // Yaw için ivmeölçerde mutlak referans (kuzey) yok, sadece jiroskop integrali kullanıyoruz
  if (abs(yawRate) > 1.0) { // Deadzone
      compYaw += yawRate * dt;
  }

  // =========================================================
  // === TRANSFORM ALGORİTMASI VE 3D ROKET MESAFESİ HESABI ===
  // =========================================================
  
  // Açıları radyona çevir
  float pitchRad = kalPitch * DEG_TO_RAD;
  float rollRad  = kalRoll * DEG_TO_RAD;

  // Ham ivme verileri (m/s^2)
  float ax = accel.acceleration.x;
  float ay = accel.acceleration.y;
  float az = accel.acceleration.z;

  // Dönüşüm Matrisi (Rotation Matrix) hesaplamaları
  float cosP = cos(pitchRad);
  float sinP = sin(pitchRad);
  float cosR = cos(rollRad);
  float sinR = sin(rollRad);

  // Sensör eğildiğinde yerçekimi bileşenlerini X, Y, Z'den arındırma
  // İvmeyi Dünya'nın global koordinatlarına dönüştürüyoruz
  float globalAx = ax * cosP + ay * sinR * sinP + az * cosR * sinP;
  float globalAy = ay * cosR - az * sinR;
  // Yerçekimini (yaklaşık 9.81) global Z ekseninden çıkarıyoruz (roketin gerçek net itki ivmesi)
  float globalAz = -ax * sinP + ay * sinR * cosP + az * cosR * cosP - 9.81;

  // Gürültü ve Titreşim Filtresi (Ölü Bant) - Sadece belirgin ivmeleri dikkate al
  if (abs(globalAx) < 0.15) globalAx = 0;
  if (abs(globalAy) < 0.15) globalAy = 0;
  if (abs(globalAz) < 0.20) globalAz = 0; // Z ekseni genelde daha gürültülüdür

  // Statik değişkenler ile Hız ve Mesafe (Konum) takibi
  static float velX = 0, velY = 0, velZ = 0;
  static float distX = 0, distY = 0, distZ = 0;

  // 1. İntegral: Hız = Hız + (İvme * Zaman)
  velX += globalAx * dt;
  velY += globalAy * dt;
  velZ += globalAz * dt;

  // Drift (Kayma) Sönümleyici - Sensör durduğunda hızın sıfırlanmasına yardımcı olur
  velX *= 0.95;
  velY *= 0.95;
  velZ *= 0.95;

  // 2. İntegral: Mesafe = Mesafe + (Hız * Zaman)
  distX += velX * dt;
  distY += velY * dt;
  distZ += velZ * dt;

  // Merkezcil sönümleme (Masanın üstünde dururken sonsuza kaymasını engeller)
  distX *= 0.99;
  distY *= 0.99;
  distZ *= 0.99;

  // === Sonuçları CSV formatında yazdır ===
  // Yeni Format: kalPitch,kalRoll,kalYaw,distX,distY,distZ,compPitch,compRoll,compYaw
  Serial.print(kalPitch, 2);    Serial.print(",");
  Serial.print(kalRoll, 2);     Serial.print(",");
  Serial.print(kalYaw, 2);      Serial.print(",");
  Serial.print(distX, 3);       Serial.print(",");
  Serial.print(distY, 3);       Serial.print(",");
  Serial.print(distZ, 3);       Serial.print(",");
  Serial.print(compPitch, 2);   Serial.print(",");
  Serial.print(compRoll, 2);    Serial.print(",");
  Serial.println(compYaw, 2);

  delay(20); // ~50Hz güncelleme hızı
}