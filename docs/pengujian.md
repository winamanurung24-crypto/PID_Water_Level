# Pengujian dan pembacaan LCD

## Hasil prototipe

| Pengamatan | Target | Level akhir | PID / PWM akhir |
|---|---:|---:|---:|
| Pengisian mencapai target | 7,0 cm | 7,0 cm | 0% / 0% |
| Pengisian berhenti lebih awal | Tidak tercatat | 2,2 cm | Tidak tercatat |

Pada satu percobaan, pembacaan akhir sama dengan target dan kendali mematikan pompa. Percobaan lain berhenti lebih awal. Kedua pengamatan ini belum cukup untuk menentukan waktu tunak atau akurasi sensor. Untuk mengukur respons transien, catat waktu, target, tinggi awal, tinggi terukur, PID, dan PWM setiap sampel.

## Urutan uji dengan pengawasan

1. Dengan daya motor terputus, periksa pemasangan sensor di atas tangki. Pastikan selang berada di luar jalur pantulan. Jauhkan rangkaian dan sambungan listrik dari air.
2. Putar pengatur target ke minimum hingga muncul `SIAP OFF`. Bandingkan `L` dengan tinggi air yang diukur menggunakan penggaris. Huruf `D` menunjukkan jarak dari sensor ke permukaan air.
3. Siapkan pasokan air dan jalur keluar. Saat pengendali siap dan pompa masih mati, aktifkan suplai motor. Naikkan target secara bertahap sambil memantau kedua wadah.
4. Amati `L` (level), `T` (target), `PID` (permintaan kendali), dan `PWM` (perintah ke driver). Periksa aliran secara langsung. Saat mode otomatis aktif, pompa dapat menyala kembali jika level turun.
5. Putar ke minimum untuk menghentikan pengisian, lalu putuskan suplai motor. Jangan menghentikan CPU dengan debugger ketika pompa mendapat daya.

## Jika pompa berhenti

| Pesan | Tindakan pemeriksaan |
|---|---|
| KE MIN | Turunkan pengatur target sampai pengendali siap. |
| E2 ECHO LOW | Periksa suplai sensor, TRIG PB6, ECHO PB7, dan sambungan GND. |
| E5 JARAK JAUH | Periksa arah sensor, letak permukaan, dan referensi jarak kosong. |
| AIR TIDAK NAIK | Periksa pasokan air, aliran selang, posisi sensor, dan suplai motor. |
| BATAS 30s ON | Periksa penyebab waktu operasi kumulatif mencapai batas. |
| TERKUNCI | Putuskan daya motor, periksa penyebab gangguan, kembalikan target ke minimum, lalu reset tanpa daya motor. |

Program tidak mendeteksi semua kebocoran, penyumbatan, atau kondisi sumber kosong. Hentikan uji dan putuskan suplai motor jika pembacaan menyimpang atau air tidak mengalir.
