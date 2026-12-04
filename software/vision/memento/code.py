"""CircuitPython USB frame server for Adafruit MEMENTO."""
import usb_cdc

import board
import espcamera

camera = espcamera.Camera(
    data_pins=board.CAMERA_DATA,
    external_clock_pin=board.CAMERA_XCLK,
    pixel_clock_pin=board.CAMERA_PCLK,
    vsync_pin=board.CAMERA_VSYNC,
    href_pin=board.CAMERA_HREF,
    powerdown_pin=board.CAMERA_PWDN,
    reset_pin=board.CAMERA_RESET,
    pixel_format=espcamera.PixelFormat.JPEG,
    frame_size=espcamera.FrameSize.VGA,
    i2c=board.I2C(),
    external_clock_frequency=20_000_000,
    framebuffer_count=1,
)
camera.vflip = True
port = usb_cdc.console
port.write_timeout = 2


def send(data):
    remaining = memoryview(data)
    while remaining:
        sent = port.write(remaining)
        if not sent:
            return False
        remaining = remaining[sent:]
    return True


while True:
    if port.readline().strip() != b"FRAME":
        continue
    jpeg = camera.take(1)
    if not jpeg:
        send(b"MEMENTO ERROR\n")
        continue
    if send(("MEMENTO BIN %d\n" % len(jpeg)).encode()):
        send(jpeg)
