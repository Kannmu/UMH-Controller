"""USB v8 acceptance test on a digital-only UMH-84. Requires pyserial."""

import argparse
from math import ceil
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

    def send(self, op, data=b"", flags=0):
        self.seq += 1
        self.port.write(HEADER.pack(0x384D, op, 0, self.seq, len(data), flags) + data)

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

    def command(self, op, data=b"", expected=0, on_data=None, flags=0):
        self.send(op, data, flags)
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

    def stop(self):
        self.command(0x23)
        deadline = perf_counter() + 0.1
        while True:
            s = self.status()
            if s[7] & 1:
                check(s[6] == 0 and not s[7] & 6 and not s[4], f"fade incomplete {s}")
                return
            check(perf_counter() < deadline, "hardware fade timeout")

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
            sleep((2 + width * 64) / a.hz + 0.01)
            data = a.command(0x42, bytes([0, 64]))
            check(
                len(data) == 64 * stride and a.command(0x42, bytes([0, 64])) == data,
                "gate repeat",
            )
            check(
                a.command(0x42, bytes([7, 12])) == data[7 * stride : 19 * stride],
                "indexed gate",
            )
            origin = unpack("<I", a.command(0x44))[0]
            check(origin and unpack("<I", a.command(0x44))[0] == origin, "gate origin")
            values = unpack(f"<{len(data) // 2}h", data)
            check(
                any(values)
                and all(abs(x) <= ceil(4e6 * width / a.hz) and (a.hz != 40000 or x % 2 == 0) for x in values),
                "gate values",
            )
            a.command(0x41)
    a.stop()
    print(
        "PASS unlocked follower rejection, repeated TX trigger and indexed four-mic gates"
    )


def play(a, sources, hz, keep=False, wait=False):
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
    a.command(0x2A, flags=2 if wait else 0)


def sequences(a):
    for sources, hz in [(0, 10000), (1, 10000), (2, 5000), (4, 3000), (8, 2000)]:
        before = a.status()
        play(a, sources, hz)
        sleep(0.7)
        after = a.status()
        a.stop()
        kind = f"{sources} sources" if sources else "Phase"
        print(f"{kind}, {hz} Hz, missed {after[3] - before[3]}, load {after[5]}/1000")
        check(
            after[6] == 2 and after[7] & 2 and after[3] == before[3], "sequence timing"
        )
    before = a.status()
    play(a, 1, 10000)
    a.command(0x40, pack("<HH4B", 0, 1, 1, 64, 0, 0))
    sleep(0.01)
    gates = a.command(0x42, bytes([0, 64]))
    for _ in range(4):
        check(len(a.command(1)) == 1040, "descriptor during playback")
        check(
            len(gates) == 1024 and a.command(0x42, bytes([0, 64])) == gates,
            "gated DMA slices",
        )
    check(a.status()[3] == before[3], "gated read timing")
    a.command(0x41)
    a.stop()
    print("PASS 10 kHz single source + five 64-gate reads")
    play(a, 1, 2000)
    play(a, 2, 2000, True)
    a.command(0x2B, pack("<II", 32768, 10))
    a.command(0x2C, pack("<6i", 100, 200, 300, 0, 0, 45000))
    check(a.status()[6] == 2, "hot swap")
    a.stop()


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
        check(max(map(abs, samples)) <= ceil(4e6 / a.hz), "sample range")
        if first is None:
            first = t
        check(t == first, "origin changed")
        last = (t + round(index * width * 1e6 / a.hz)) & 0xFFFFFFFF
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
    check(unpack("<I", a.command(0x44, on_data=consume))[0] == first, "origin mismatch")
    a.command(0x41, on_data=consume)
    a.stop()
    span = (last - first) & 0xFFFFFFFF
    check(abs(total / a.hz - seconds) < 0.05, "host time vs sample rate")
    print(
        f"10 kHz + flags {flags}, {total} samples in ~{span / 1e6:.3f}s, missed {s[3] - before[3]}, load {s[5]}/1000"
    )
    check(
        span > 0
        and abs(total * 1e6 / a.hz - span) < 3200
        and s[6] == 2
        and s[7] & 2
        and not s[7] & 32
        and s[3] == before[3],
        "duplex timing",
    )


def envelopes(a):
    for hz in (a.hz // 2, a.hz):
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
            and 62000 < buffered <= 65536
            and 0 < fifo <= 1024
            and abs(ppm) <= 2000
            and elapsed > 0.9
            and s[7] & 4
            and not s[7] & 128,
            "envelope feed",
        )
        a.stop()
        print(
            f"PASS {hz} Hz, buffered {buffered}, FIFO {fifo}, 112 KiB in {elapsed:.3f}s"
        )


def controls(a):
    a.command(6, pack("<I", 0), expected=1)
    for speed in [330000000, 343000000]:
        a.command(6, pack("<I", speed))
        check(unpack_from("<I", a.command(1), 20)[0] == speed, "sound speed")
    a.command(0x20, RAW, flags=2, expected=1)
    a.command(0x20, RAW, flags=4, expected=1)
    a.command(0x20, bytes(3), flags=1, expected=1)
    for i in range(100):
        a.send(0x20, RAW, flags=1)
        a.send(0x22, bytes([0, i, 0]), flags=1)
    check(a.status()[7] & 2, "silent direct stream")
    a.command(0x21, bytes([32, 255, 0]))
    sleep(0.002)
    check(not a.status()[7] & 2, "gain zero")
    a.command(0x21, bytes([32, 255, 255]))
    sleep(0.002)
    check(a.status()[7] & 2, "gain restored")
    a.stop()
    a.command(
        0x28,
        pack("<4BHH4I", 2, 0, 1, 1, 1, 1000, 0, 1000, 0, 0)
        + pack("<iiiBBH", 0, 0, 0, 255, 0, 0),
    )
    a.command(0x29, bytes(4) + pack("<iii4B", 0, 0, 80000, 32, 0, 0, 0))
    a.command(0x2A)
    for i in range(16):
        a.send(0x2B, pack("<II", 65536, 10), flags=1)
        a.send(0x2C, pack("<6i", 0, 0, 0, 0, 0, i * 1000), flags=1)
        a.send(0x2D, pack("<iii4B", i * 500, 0, 80000, 32, 0, 0, 0), flags=1)
    check(a.status()[6] == 2, "silent control stream")
    a.stop()
    print("PASS medium, gain, NO_ACK control streams and explicit errors")


def cold(a):
    for steps in range(2, 33):
        a.command(0x21, bytes([steps, 255, 255]))
        before = a.status()[3]
        for _ in range(12):
            play(a, 1, 10000)
            sleep(0.025)
            a.stop()
        check(a.status()[3] == before, f"cold start {steps}")
    print("PASS 372 cold starts at 10 kHz, 12 each for guard 2..32")
    a.command(0x21, bytes([8, 255, 255]))


def waiting(a):
    # No external source attached. Verify indefinite hold and cancellation.
    for env in (False, True):
        a.command(0x40, pack("<HH4B", 0, 1, 1, 1, 1, 0), flags=2)
        if env:
            a.command(
                0x30,
                pack("<IHH", a.hz, a.hz, 1024) + bytes([3, 0, 255, 0]) + bytes(4),
            )
            a.command(0x31, flags=2, expected=5)
            a.send(0x32, bytes([16]) * 1024)
            a.command(0x31, flags=2)
            for _ in range(63):
                a.send(0x32, bytes(1024))
            a.command(0x32, bytes(1024), expected=5)
        else:
            play(a, 1, 10000, wait=True)
        sleep(0.075)
        s = a.status()
        check(not s[7] & 3 and not s[8], f"early release {s}")
        a.command(0x44, expected=5)
        a.stopped()
    print("PASS WAIT_SYNC hold across watchdog interval, cancellation")


def steer(a, hz, seconds):
    a.command(0x30, pack("<IHH", 48000, hz, 8192) + bytes([3, 0, 255, 0]) + bytes(4))
    a.command(0x31)
    feed = bytes(range(128)) * 8
    for _ in range(24):
        a.send(0x32, feed)
    total = 0
    origin = None

    def consume(i, d):
        nonlocal total, origin
        j, t, n, f, w, o = unpack_from("<IIBBBB", d)
        if origin is None:
            origin = t
        check(
            i == j == total
            and t == origin
            and (f, w, o) == (1, 1, 0)
            and len(d) == 12 + n * 16,
            f"steer sample {i=} {j=} {total=} {t=} {origin=} {f=} {w=} {o=} {n=}",
        )
        total += n

    a.command(0x40, pack("<HH4B", 0, 1, 1, 1, 1, 0), on_data=consume)
    start = perf_counter()
    writes = updates = 0
    while perf_counter() - start < seconds:
        op, rc, i, data = a.receive()
        check((op, rc) == (0x43, 0), "steer reply")
        consume(i, data)
        elapsed = perf_counter() - start
        if elapsed * 48000 >= (writes + 1) * 1024:
            a.send(0x32, feed)
            writes += 1
        if elapsed * 200 >= updates + 1:
            phi = updates % 256
            payload = (
                bytes([1, 1, 255, 0]) + bytes(4) + bytes([phi]) * 84
                if updates % 2
                else bytes([2, 0, 255, 1])
                + bytes(4)
                + pack("<iiiBBH", (phi - 128) * 100, 0, 80000, 128, 0, 0)
            )
            a.send(0x20, payload, flags=1)
            updates += 1
    s = STATUS.unpack(a.command(2, on_data=consume))
    a.command(0x41, on_data=consume)
    a.stop()
    check(
        s[6] == 3 and (s[7] & 0xA6) == 6 and updates >= seconds * 190 and s[4],
        f"envelope state {s}",
    )
    print(f"PASS {hz} Hz + IQ, {updates} steering updates, {total} frames")


def no_echo(a):
    before = a.stopped()
    a.command(0x21, bytes([32, 255, 0]))
    a.command(0x60)
    deadline = perf_counter() + 5
    active = False
    while True:
        s = a.status()
        active |= s[6] == 4 and bool(s[7] & 2)
        if s[6] == 0:
            break
        check(perf_counter() < deadline, "probe timeout")
    state, progress, quality = a.command(0x61)[:3]
    check(
        active and (state, progress, quality) == (6, 100, 32),
        "expected probe and no echo",
    )
    check(s[1] == (before[1] | 8) and before[2] == s[2], "unexpected EEPROM or fault")
    a.command(0x20, RAW)
    sleep(0.003)
    check(not a.status()[7] & 2, "master gain was not preserved")
    a.stop()
    a.command(0x21, bytes([8, 255, 255]))
    print(
        "PASS probe independent of zero gain, expected range failure, EEPROM unchanged"
    )


def scan(a):
    # Deliberately crosses the sustainable rate. Run separately, then reset the MCU.
    for n, start in [(1, 10000), (2, 5000), (4, 3000), (8, 2000)]:
        for hz in range(start, 10001, 250):
            before = a.status()
            play(a, n, hz)
            sleep(0.85)
            after = a.status()
            a.stop()
            check(after[6] == 2 and after[7] & 2, "inactive sequence")
            print(n, hz, after[3] - before[3], after[5])
            if before[3] != after[3]:
                break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument(
        "--scan",
        action="store_true",
        help="measure until the first missed frame, latches FAULT_TIMING",
    )
    parser.add_argument(
        "--no-echo",
        action="store_true",
        help="exercise calibration on the unpowered driver, latches FAULT_CAL",
    )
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
        a.hz = unpack_from("<I", profile, 12)[0]
        check(36000 <= a.hz <= 44000, "carrier")
        check(
            len(profile) == 1040
            and unpack_from("<I", profile, 24)[0] == 65536
            and unpack_from("<8sHH", profile) == (b"UMH-84\0\0", 8, 84),
            "wrong device",
        )
        try:
            initial = a.stopped()
            print("initial", initial)
            a.command(0x21, bytes([8, 255, 255]))
            if args.no_echo:
                no_echo(a)
                print("probe idle", a.stopped())
                return
            if args.scan:
                scan(a)
                print("scan idle", a.stopped())
                return
            controls(a)
            cold(a)
            waiting(a)
            gates(a)
            sequences(a)
            for flags in (1, 3):
                duplex(a, flags, args.seconds)
            envelopes(a)
            for hz in (a.hz // 2, a.hz):
                steer(a, hz, min(args.seconds, 5))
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
