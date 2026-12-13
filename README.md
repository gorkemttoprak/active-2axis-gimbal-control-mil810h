# Tubitak_Gimbal_Bot

Zirhli arac ustu elektro-optik sistemler icin Bulanik Mantik (Fuzzy-PID) tabanli aktif gimbal stabilizasyonu simulasyon ve test ortami.

## Klasor Yapisi
- `src/`: `config_gimbal.m`, `build_gimbal_fis.m`, `run_all_gimbal_tests.m`
- `scripts/`: `plot_gimbal_response.m`, `plot_gimbal_tuned.m`, `generate_mil810h_disturbance.m`, `eval_mil810h_error.m`, `eval_mil810h_fuzzy.m`, `eval_mil810h_hybrid.m`
- `models/`: `gimbal_fis.fis`
- `results/`: Uretilen grafik ve veri ciktilari

## Ozet Performans (MIL-STD-810H)
- Sabit PID (Kp=25.0, Ki=12.0, Kd=1.50): RMS = 2.46 mrad
- Fuzzy-PID Hibrit: RMS = 0.87 mrad (< 1.0 mrad hedefi)
