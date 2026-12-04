# Загрузчик Kit

`bootloader_kit.bin` — второй загрузчик ESP-IDF v5.3.2 (Apache-2.0) для ESP32-S3 с небольшим патчем `kit_bootloader.patch`.
Правило запуска: чужое приложение из раздела `ota_0` стартует только после программной перезагрузки,
которую сделал сам Kit, иначе загружается Kit. Строка `CPKIT-BL1` внутри нужна, чтобы Kit узнавал свой загрузчик.

Пересборка: взять ESP-IDF v5.3.2, применить патч (`git apply kit_bootloader.patch` в корне IDF),
положить `sdkconfig.defaults` в проект и выполнить `idf.py set-target esp32s3` и `idf.py bootloader`.
Готовый файл заменяет `bootloader_kit.bin`.
