# Test firmware for the ESP32-S3-Touch-LCD-1.46

Built from branch lcd146 (a7e0d52). Unzip and flash the merged .bin at 0x0:

    python -m esptool --chip esp32s3 write_flash 0x0 popkawatch-lcd146-test-merged.bin

App only (built from lcd146 6b0b0f0 with the editor's 1.46 face: clock 130 px, London, 24 h), flash at 0x10000 over the full image above:

    python -m esptool --chip esp32s3 write_flash 0x10000 popkawatch-lcd146-app.bin
