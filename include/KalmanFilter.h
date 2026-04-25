#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

/**
 * Kalman Filtresi - MPU6050 için
 * 
 * İvmeölçer (gürültülü ama kayma yok) ve jiroskop (düzgün ama kayma var)
 * verilerini birleştirerek kararlı açı tahmini yapar.
 * 
 * Durum vektörü: [açı, bias]
 *   - açı: tahmin edilen açı (derece)
 *   - bias: jiroskop kayma hatası (derece/saniye)
 */
class KalmanFilter {
public:
    KalmanFilter() {
        // Açı ve bias başlangıç değerleri
        angle = 0.0f;
        bias = 0.0f;

        // Hata kovaryans matrisi P (2x2)
        P[0][0] = 0.0f;
        P[0][1] = 0.0f;
        P[1][0] = 0.0f;
        P[1][1] = 0.0f;

        // Proses gürültüsü kovaryansı Q
        Q_angle = 0.001f;   // Açı proses gürültüsü
        Q_bias  = 0.003f;   // Bias proses gürültüsü

        // Ölçüm gürültüsü kovaryansı R
        R_measure = 0.03f;  // İvmeölçer ölçüm gürültüsü
    }

    /**
     * Kalman filtresi güncelleme fonksiyonu
     * 
     * @param newAngle  İvmeölçerden hesaplanan açı (derece)
     * @param newRate   Jiroskoptan okunan açısal hız (derece/saniye)
     * @param dt        Zaman adımı (saniye)
     * @return          Filtrelenmiş açı tahmini (derece)
     */
    float update(float newAngle, float newRate, float dt) {
        // ========== 1. ADIM: TAHMİN (Prediction) ==========
        
        // Jiroskop bias'ını çıkararak düzeltilmiş açısal hız
        float rate = newRate - bias;
        
        // Açıyı jiroskop ile ileriye tahmin et
        angle += dt * rate;

        // Hata kovaryans matrisini güncelle
        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;

        // ========== 2. ADIM: DÜZELTME (Update) ==========
        
        // İnovasyon (ölçüm hatası): ivmeölçer açısı - tahmin edilen açı
        float y = newAngle - angle;

        // İnovasyon kovaryansı
        float S = P[0][0] + R_measure;

        // Kalman kazancı (2x1 vektör)
        float K[2];
        K[0] = P[0][0] / S;
        K[1] = P[1][0] / S;

        // Durum vektörünü düzelt
        angle += K[0] * y;
        bias  += K[1] * y;

        // Hata kovaryans matrisini düzelt
        float P00_temp = P[0][0];
        float P01_temp = P[0][1];
        P[0][0] -= K[0] * P00_temp;
        P[0][1] -= K[0] * P01_temp;
        P[1][0] -= K[1] * P00_temp;
        P[1][1] -= K[1] * P01_temp;

        return angle;
    }

    // Mevcut açı tahminini al
    float getAngle() { return angle; }
    
    // Başlangıç açısını ayarla (ilk ölçümde kullanılır)
    void setAngle(float newAngle) { angle = newAngle; }

    // --- Filtre parametrelerini ayarlama ---
    // Küçük Q_angle = jiroskopa daha çok güven (düzgün ama kayabilir)
    // Büyük Q_angle = ivmeölçere daha çok güven (gürültülü ama kararlı)
    void setQangle(float q)   { Q_angle = q; }
    void setQbias(float q)    { Q_bias = q; }
    void setRmeasure(float r) { R_measure = r; }

    float getQangle()   { return Q_angle; }
    float getQbias()    { return Q_bias; }
    float getRmeasure() { return R_measure; }

private:
    float angle;       // Filtrelenmiş açı (derece)
    float bias;        // Jiroskop kayma hatası (derece/saniye)
    float P[2][2];     // Hata kovaryans matrisi
    float Q_angle;     // Açı proses gürültüsü
    float Q_bias;      // Bias proses gürültüsü
    float R_measure;   // Ölçüm gürültüsü
};

#endif // KALMAN_FILTER_H
