# Perangkat dan konfigurasi V4

Pemetaan mengikuti fungsi `Setup_IO()`, `Setup_Timers()`, dan `Read_Distance()` pada [main.c](../Core/Src/main.c). Gunakan PB6 untuk TRIG pada versi ini.

| Perangkat | Pin STM32F411CEU6 | Fungsi |
|---|---|---|
| Potensiometer target | PA0 | ADC1_IN0, masukan analog dari kaki tengah |
| LCD paralel | PA1 dan PA2 | RS dan E |
| LCD paralel | PA3, PA4, PA5, PA6 | D4, D5, D6, D7 secara berurutan |
| L298N | PA7 | ENA, TIM3_CH2, AF2. Lepas jumper ENA untuk kendali PWM |
| L298N | PB0 dan PB1 | IN1 dan IN2 |
| HC-SR04 | PB6 | TRIG |
| HC-SR04 | PB7 | ECHO melalui pembagi tegangan |
| LED papan | PC13 | Indikator pembaruan sampel |
| ST-LINK | PA13 dan PA14 | SWDIO dan SWCLK |

LCD bekerja dalam mode 4 bit dengan RW ke GND. Potensiometer kontras terhubung ke VO LCD dan terpisah dari pengaturan target. Pompa menggunakan OUT1 dan OUT2 kanal A. Gunakan referensi GND bersama untuk sinyal kendali. Periksa konfigurasi suplai dan jumper modul penggerak sesuai perangkat yang digunakan.

## Proyek dasar di STM32CubeMX

- Pilih STM32F411CEU6. Gunakan HSI 16 MHz dengan pembagi AHB, APB1, dan APB2 bernilai 1. Kode memeriksa bahwa PCLK1 bernilai 16 MHz.
- Aktifkan ADC1 kanal 0, resolusi 12 bit, rata kanan, satu konversi melalui pemicu perangkat lunak.
- Aktifkan TIM2 dengan clock internal dan TIM3 kanal 2 pada PA7. Firmware mengatur TIM2 sebagai pencacah mikrodetik dan TIM3 dengan PSC 15 serta ARR 999.
- Aktifkan Serial Wire untuk SWD. Gunakan berkas terpisah per periferal agar tersedia `adc.h`, `tim.h`, `gpio.h` dan `main.h`.
- Pastikan proyek mendefinisikan `hadc1`, `htim2`, `htim3` serta fungsi `MX_GPIO_Init`, `MX_ADC1_Init`, `MX_TIM2_Init`, dan `MX_TIM3_Init`. Deklarasikan `Error_Handler(void)` di `main.h`.
- Periksa kembali perubahan pada main.c setiap kali membuat ulang kode melalui CubeMX.

## Kalibrasi sensor

| Tinggi acuan (cm) | Jarak dalam firmware (cm) |
|---:|---:|
| 0 | 13,200 |
| 3 | 8,688 |
| 5 | 7,704 |
| 7 | 4,920 |

Titik 3, 5, dan 7 cm adalah perkiraan dari tampilan LCD versi sebelumnya. Jarak kosong bergantung pada posisi transduser. Ukur ulang dengan penggaris bila sensor, wadah, atau selang berpindah. Uji juga pada titik di antara acuan, misalnya 4 cm.
