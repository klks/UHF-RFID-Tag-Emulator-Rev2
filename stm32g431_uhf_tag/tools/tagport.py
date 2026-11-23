"""tagport.py - find the tag emulator's console port.

The tag firmware's USB virtual COM port enumerates as 0483:5740 (app/usb.c) with the G431's 96-bit
unique ID, 24 hex digits, as its serial number. That VID:PID is ST's generic virtual COM port, so
the serial-number shape is used to tell the tag from other ST boards. With no USB console present
the old UART adapter port (COM52) is used.

    python tagport.py          print the port the tools will use
"""
import re
import time

import serial
from serial.tools import list_ports

USB_VID, USB_PID = 0x0483, 0x5740
UART_FALLBACK = 'COM52'


def usb_ports():
    """Tag USB console ports present now, best match first."""
    ps = [p for p in list_ports.comports() if p.vid == USB_VID and p.pid == USB_PID]
    ps.sort(key=lambda p: not re.fullmatch(r'[0-9A-F]{24}', p.serial_number or ''))
    return [p.device for p in ps]


def find(fallback=UART_FALLBACK):
    """The tag's USB console port if one is present, else `fallback`."""
    u = usb_ports()
    return u[0] if u else fallback


def is_usb(port):
    return port in usb_ports()


def reopen(port, baud=115200, timeout=10.0, settle=0.3):
    """Open `port` after the tag re-enumerates (MCU reset): retry until Windows has it back."""
    time.sleep(0.5)                       # let the old device go away first
    end = time.time() + timeout
    while True:
        try:
            s = serial.Serial(port, baud, timeout=0.05)
            time.sleep(settle)
            s.reset_input_buffer()
            return s
        except serial.SerialException:
            if time.time() > end:
                raise
            time.sleep(0.2)


if __name__ == '__main__':
    u = usb_ports()
    print(find(), '(USB console)' if u else '(no USB console found: UART fallback)')
