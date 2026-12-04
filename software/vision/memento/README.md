# MEMENTO USB camera setup

Double-press RESET to enter the MEMENTO's UF2 bootloader. Copy
`circuitpython-memento.uf2` to the boot drive. This replaces the running
firmware with CircuitPython 10.3.1 for Adafruit ESP32-S3 Camera.
When CIRCUITPY mounts, back up any existing code.py and copy this directory's
code.py to the drive root. The camera waits for a frame request over USB.

From the detector folder, install requirements and start the preview:
```sh
python -m pip install -r requirements.txt
ls /dev/cu.usbmodem*
python detect.py --memento /dev/cu.usbmodem2101
```
Use the port listed after the board restarts. No SD card or Wi-Fi is needed.
Firmware source: https://circuitpython.org/board/adafruit_esp32s3_camera/
