@echo off
set /p PORTA="Escribe el puerto COM de tu ESP32 (ej. COM5): "
esptool.exe --chip esp32 --port %PORTA% --baud 460800 write_flash -z 0x0 Decodificador_PACE_BMS_ESP32.ino.merged.bin
pause
