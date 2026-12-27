"""Stands in for a MicroStrain sensor: a make-believe serial port that says what it is, as the sensors do.

The question and the answer are those of MicroStrain's MIP protocol, as in the code of its driver (mip_sdk,
mip/definitions/commands_base.hpp).
"""
import os
import pty
import select
import struct
import threading
import tty

BASE, IMU = 0x01, 0x80  # descriptor sets
WHAT_ARE_YOU = 0x03
DONE, UNKNOWN = 0, 1


def packet(kind, *fields):
    """fields: (descriptor, content)"""
    body = b"".join(bytes([len(content) + 2, descriptor]) + content for descriptor, content in fields)
    text = bytes([0x75, 0x65, kind, len(body)]) + body
    first = second = 0
    for byte in text:
        first = (first + byte) % 256
        second = (second + first) % 256
    return text + bytes([first, second])


class StandIn:
    """with StandIn("3DM-GQ7") as sensor: ... sensor.port is its serial port, sensor.asked the commands it got.

    silent: does not answer, as the second port of a GQ7 that is busy with corrections.
    sending: already sends measurements, as after a driver has used it.
    """

    def __init__(self, model="3DM-GX5-25", serial="6200.000001", firmware=1176, silent=False, sending=False):
        self.model, self.serial, self.firmware, self.silent, self.sending = model, serial, firmware, silent, sending
        self.asked = []

    def __enter__(self):
        self.end, self._other = pty.openpty()  # the other end stays open, so that the port is there before and after someone uses it
        tty.setraw(self._other)
        self.port = os.ttyname(self._other)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._thread.join()
        os.close(self._other)
        os.close(self.end)

    def _run(self):
        waiting = b""
        while not self._stop.is_set():
            if select.select([self.end], [], [], 0.002)[0]:
                waiting = self._answer(waiting + os.read(self.end, 4096))
            if self.sending:
                self._send(packet(IMU, (0x04, struct.pack(">3f", 0, 0, -1))))

    def _send(self, data):
        if select.select([], [self.end], [], 0)[1]:  # nobody reads: it is lost, as with a real port
            os.write(self.end, data)

    def _answer(self, data):
        while len(data) >= 4 and len(data) >= data[3] + 6:
            kind, length = data[2:4]
            field, data = data[4:4 + length], data[length + 6:]
            command = field[1]
            self.asked.append((kind, command))
            answers = [(0xF1, bytes([command, DONE if (kind, command) == (BASE, WHAT_ARE_YOU) else UNKNOWN]))]
            if answers[0][1][1] == DONE:
                texts = self.model, "6200-0000", self.serial, "I-00000", "8g, 300d/s"
                answers.append((0x81, struct.pack(">H", self.firmware) + b"".join(t.rjust(16).encode() for t in texts)))
            if not self.silent:
                self._send(packet(kind, *answers))
        return data
