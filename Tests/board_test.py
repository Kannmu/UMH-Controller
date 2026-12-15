"""USB v8 acceptance test on a digital-only UMH-84. Requires pyserial."""

import argparse
from struct import Struct, pack, unpack, unpack_from
from time import perf_counter, sleep

import serial

HEADER = Struct("<HBBIHH")
STATUS = Struct("<4I2H8B")
RAW = bytes([0, 0, 255, 0, 0, 0, 0, 0]) + bytes([35, 16]) * 84


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


class Board:
    def __init__(self, port):
        self.port = port
        self.seq = 0
        self.buf = bytearray()

    def send(self, op, data=b""):
        self.seq += 1
        self.port.write(HEADER.pack(0x384D, op, 0, self.seq, len(data), 0) + data)

    def fill(self, size):
        while len(self.buf) < size:
            chunk = self.port.read(max(1, self.port.in_waiting))
            check(chunk, "CDC timeout")
            self.buf += chunk

    def receive(self):
        self.fill(HEADER.size)
        magic, op, result, seq, n, reserved = HEADER.unpack_from(self.buf)
        check(magic == 0x384D and n <= 1088 and not reserved, "invalid CDC header")
        end = HEADER.size + n
        self.fill(end)
        data = bytes(self.buf[HEADER.size : end])
        del self.buf[:end]
        return op, result, seq, data

    def command(self, op, data=b"", expected=0, on_data=None):
        self.send(op, data)
        deadline = perf_counter() + 3
        while perf_counter() < deadline:
            code, result, seq, payload = self.receive()
            if code == 0x43 and on_data:
                check(not result, "MIC_DATA error")
                on_data(seq, payload)
                continue
            check(
                (code, result, seq) == (op, expected, self.seq),
                f"unexpected reply {code:02x}/{result}/{seq} for {op:02x}/{expected}/{self.seq}",
            )
            return payload
        raise TimeoutError("missing response")

    def status(self):
        return STATUS.unpack(self.command(2))

    def stopped(self):
        self.command(3)
        s = self.status()
        check(s[4] == s[6] == s[8] == s[9] == 0 and s[7] == 0x19, f"not idle {s}")
        return s


def gates(a):
    a.command(4, bytes([1, 0, 0, 0]))
    a.command(0x20, RAW, expected=3)
    a.command(4, bytes(4))
    a.command(0x22, bytes([8, 16, 4]))
    a.command(0x20, RAW)
    for flags, stride in [(0, 16), (2, 8)]:
        for width in [1, 4, 64]:
            a.command(0x40, pack("<HH4B", 2, width, width, 64, flags, 0))
            a.command(0x42, bytes([0, 64]), expected=5)
            a.command(0x20, RAW)
            sleep((2 + width * 64) * 25e-6 + 0.01)
            data = a.command(0x42, bytes([0, 64]))
            check(
                len(data) == 64 * stride and a.command(0x42, bytes([0, 64])) == data,
                "gate repeat",
            )
            check(
                a.command(0x42, bytes([7, 12])) == data[7 * stride : 19 * stride],
                "indexed gate",
            )
            values = unpack(f"<{len(data) // 2}h", data)
            check(
                any(values)
                and all(abs(x) <= 100 * width and x % 2 == 0 for x in values),
                "gate values",
            )
            a.command(0x41)
    a.command(0x23)
    print(
        "PASS unlocked follower rejection, repeated TX trigger and indexed four-mic gates"
    )


def play(a, sources, hz, keep=False):
    kernel = b"".join(
        pack("<iiiBBH", i * 1000, 0, 0, 255, i * 30, 0) for i in range(sources)
    )
    cfg = pack(
        "<4BHH4I",
        2 if sources else 1,
        8 if keep else 0,
        2 if sources else 1,
        sources,
        2,
        hz,
        0,
        2048,
        0,
        0,
    )
    data = (
        b"".join(pack("<iii4B", i, 0, 80000, 128, 0, 0, 0) for i in (-10000, 10000))
        if sources
        else bytes(range(168))
    )
    a.command(0x28, cfg + kernel)
    a.command(0x29, pack("<I", 0) + data[:13])
    a.command(0x2A, expected=5)
    a.command(0x29, pack("<I", 13) + data[13:])
    a.command(0x2A)


def sequences(a):
    for sources, hz in [(0, 10000), (1, 10000), (2, 5000), (4, 3000), (8, 2000)]:
        before = a.status()
        play(a, sources, hz)
        sleep(0.7)
        after = a.status()
        a.command(0x23)
        kind = f"{sources} sources" if sources else "Phase"
        print(f"{kind}, {hz} Hz, missed {after[3] - before[3]}, load {after[5]}/1000")
        check(
            after[6] == 2 and after[7] & 2 and after[3] == before[3], "sequence timing"
        )
    play(a, 1, 2000)
    play(a, 2, 2000, True)
    a.command(0x2B, pack("<II", 32768, 10))
    a.command(0x2C, pack("<6i", 100, 200, 300, 0, 0, 45000))
    check(a.status()[6] == 2, "hot swap")
    a.command(0x23)


def duplex(a, flags, seconds):
    stride = 8 if flags & 2 else 16
    total = 0
    first = None
    last = 0

    def consume(seq, data):
        nonlocal first, last, total
        index, t, n, f, width, overflow = unpack_from("<IIBBBB", data)
        check(index == seq == total and not overflow, f"gap or overflow at {total}")
        check(
            n and width == 1 and f == flags and len(data) == 12 + n * stride,
            "sample header",
        )
        samples = unpack_from(f"<{n * stride // 2}h", data, 12)
        check(max(samples) <= 100 and min(samples) >= -100, "sample range")
        if first is None:
            first = t
        last = t
        total += n

    before = a.status()
    play(a, 0, 10000)
    a.command(0x40, pack("<HH4B", 0, 1, 1, 1, flags, 0), on_data=consume)
    deadline = perf_counter() + seconds
    while perf_counter() < deadline:
        op, rc, i, data = a.receive()
        check((op, rc) == (0x43, 0), "unexpected packet")
        consume(i, data)
    s = STATUS.unpack(a.command(2, on_data=consume))
    a.command(0x41, on_data=consume)
    a.command(0x23)
    span = (last - first) & 0xFFFFFFFF
    print(
        f"10 kHz + flags {flags}, {total} samples in ~{span / 1e6:.3f}s, missed {s[3] - before[3]}, load {s[5]}/1000"
    )
    check(
        span > 0
        and abs(total * 25 - span) < 3200
        and s[6] == 2
        and s[7] & 2
        and not s[7] & 32
        and s[3] == before[3],
        "duplex timing",
    )


def envelopes(a):
    for hz in (20000, 40000):
        a.command(
            0x30, pack("<IHH", 48000, hz, 8192) + bytes([3, 0, 255, 0]) + bytes(4)
        )
        a.command(0x31)
        start = perf_counter()
        for _ in range(112):
            a.send(0x32, bytes(range(128)) * 8)
        buffered, fifo, started, ppm = unpack("<IHHl", a.command(0x33))
        elapsed = perf_counter() - start
        s = a.status()
        check(
            started
            and 54000 < buffered <= 57344
            and 0 < fifo <= 1024
            and abs(ppm) <= 2000
            and elapsed > 1
            and s[7] & 4
            and not s[7] & 128,
            "envelope feed",
        )
        a.command(0x23)
        print(
            f"PASS {hz} Hz, buffered {buffered}, FIFO {fifo}, 112 KiB in {elapsed:.3f}s"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument(
        "--driver-power-off",
        action="store_true",
        required=True,
        help="confirm the ultrasonic driver supply is disconnected",
    )
    args = parser.parse_args()
    if not 0.1 <= args.seconds <= 3600:
        parser.error("--seconds must be in [0.1, 3600]")
    with serial.Serial(args.port, 115200, timeout=1, write_timeout=4) as port:
        a = Board(port)
        profile = a.command(1)
        check(
            len(profile) == 1040
            and unpack_from("<8sHH", profile) == (b"UMH-84\0\0", 8, 84),
            "wrong device",
        )
        try:
            initial = a.stopped()
            print("initial", initial)
            a.command(0x21, bytes([8, 255]))
            gates(a)
            sequences(a)
            for flags in (1, 3):
                duplex(a, flags, args.seconds)
            envelopes(a)
            final = a.stopped()
            check(
                final[1:4] == initial[1:4],
                f"new faults, EEPROM change or missed updates {final}",
            )
            print("PASS idle", final)
        except BaseException:
            a.send(3)
            raise


if __name__ == "__main__":
    main()
