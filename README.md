# FPV Стенд — Телеметрия

Система мониторинга для испытательного стенда FPV-дронов.

## Архитектура

```
Arduino Mini Pro  →  (Bluetooth)  →  Arduino Nano  →  (UART / UDP)  →  Python GUI
  - 4x NTC (температуры)              - 2x HX711 (тяга)
  - 4x TCRT (обороты RPM)             - HW-484 (звук дБ)
  - ADXL345 (вибрация)                - W5100 Ethernet
```

## Требования

```bash
pip install pyserial PyQt6 pyqtgraph numpy
```

## Запуск

```bash
python3 main.py
```

## Скетчи Arduino

- `stend_fpv_2k_mini/` — Arduino Mini Pro (первый контур: температуры, RPM, вибрация)
- `stend_fpv_2k_nano_ino/` — Arduino Nano (второй контур: тяга, звук, Ethernet/UDP)
