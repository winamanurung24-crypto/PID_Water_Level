# PID Water Level · STM32F411

Prototipe pengisian tangki air otomatis untuk tugas besar **Sistem Kendali dan Mekanika, Kelompok 5**. Pengguna memutar potensiometer untuk memilih tinggi air antara **2 dan 7 cm**. STM32 membaca sensor ultrasonik, menghitung keluaran PID, dan mengatur pompa DC melalui L298N. LCD menampilkan tinggi air, target, keluaran PID, dan PWM.

[Program C](Core/Src/main.c) · [Koneksi dan konfigurasi](docs/perangkat.md) · [Hasil uji](docs/pengujian.md)

```mermaid
flowchart LR
    P[Potensiometer] -->|Target| M[STM32F411 · PID]
    M -->|PWM dan arah| D[L298N]
    D --> B[Pompa DC]
    B -->|Air dari wadah sumber| T[Tangki 15 cm]
    T -->|Permukaan air| S[HC-SR04]
    S -->|Durasi ECHO| M
    M --> L[LCD 16 × 2]
```

## Menjalankan proyek

Firmware **PWM V4** tersedia di `Core/Src/main.c`. Gunakan proyek STM32CubeIDE untuk STM32F411CEU6 yang sudah berisi HAL, kode inisialisasi periferal, startup, dan linker script. Berkas hasil generasi CubeMX dan konfigurasi IDE asli tidak disertakan.

1. Cadangkan proyek lokal. Cocokkan pin dan periferal dengan [konfigurasi V4](docs/perangkat.md).
2. Setelah membuat kode periferal, salin `Core/Src/main.c` dari repositori ini ke lokasi yang sama di **salinan** proyek. Pastikan hanya satu fungsi `main()` yang ikut dikompilasi.
3. Lepaskan daya motor. Lakukan build, lalu program papan melalui ST-LINK menggunakan SWD. Periksa tampilan LCD dan pembacaan sensor tanpa menggerakkan pompa.
4. Ikuti [urutan uji](docs/pengujian.md) sebelum mengaktifkan motor. Awasi alat selama pengisian.

## Cara kontrol bekerja

| Parameter V4 | Pengaturan |
|---|---|
| Periode pengambilan sampel | 200 ms |
| Kp, Ki, Kd | 12, 0,8 dan 2 |
| Frekuensi PWM | 1 kHz |
| Duty cycle ketika mengisi | 70–100% |
| Ambang berhenti | Selisih target dan level ≤ 0,1 cm |
| Syarat mulai mengisi kembali | Level minimal 0,4 cm di bawah target |
| Penguncian saat air tidak naik | Kenaikan kurang dari 0,2 cm dalam 4 detik pemompaan |
| Batas akumulasi pompa aktif | 30 detik sejak reset |

Pengendali menggunakan median tiga sampel jarak, interpolasi kalibrasi, pembatasan integral, dan turunan terfilter dari pengukuran level. Selama pengisian, permintaan PID 50% menghasilkan PWM 85%. Saat pengisian dihentikan, PWM menjadi 0%.

## Uji logika di komputer

Dengan Python 3 dan GCC, jalankan dari direktori utama repositori.

```sh
python3 tests/test_control.py
```

Uji ini menjalankan bagian kendali dari sumber C menggunakan masukan buatan. Pengujian perangkat keras, keluaran listrik, dan debit air perlu dilakukan terpisah.
