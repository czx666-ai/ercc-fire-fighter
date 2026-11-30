from pathlib import Path
import re
import subprocess


ROOT = Path(__file__).resolve().parent
BUILD = ROOT / "build"


def check_source():
    source = (ROOT / "dage.c").read_text(encoding="utf-8")
    state = source[source.index("#define STOP_LEFT"):
                   source.index("static unsigned int timer_read")]
    logic = source[source.index("static void stop(void) {"):source.index("void main(void)")]
    harness = state + r"""
static unsigned int now;
static int injected;
static unsigned char ack = 1;
static unsigned int timer_read(void) { return now; }
static unsigned char read_raw(void) { raw = injected; return ack; }
static unsigned char mpu_write_reg(unsigned char reg, unsigned char value) { return 0; }
static unsigned char begin_sensor(void) {
    sensor = 1; delay_frames = 6; cal_count = 0;
    budget = 0; lo = 32767; hi = -32767;
    return 1;
}
""" + logic
    harness = re.sub(r"\b__(?:idata|data|code)\b", "", harness)
    for c_type, native_type in (("unsigned int", "uint16_t"), ("int", "int16_t"), ("long", "int32_t")):
        harness = re.sub(rf"\b{c_type}\b", native_type, harness)

    harness += r"""
static void send(const char *s) { while (*s) receive(*s++); }
static void expect(const char *s) {
    assert(used == strlen(s));
    assert(memcmp(out, s, used) == 0);
}
static void frames(unsigned int n) { while (n--) end_frame(); }
static void tick(void) { now += 18432U; sample(); }

static void check_defaults_and_timed_moves(void) {
    static const uint16_t expected[4][4] = {
        {1410, 1377, 0, 50}, {1505, 1270, 150, 50},
        {1328, 1324, 50, 50}, {1448, 1459, 50, 50}
    };
    static const char *const snapshot_lines[] = {
        "CAL3 DAGE hz=11059200 tick=625/576us frame=20ms\n",
        "S,1410,1377,0000,0050\r\n", "F,1505,1270,0150,0050\r\n",
        "L,1328,1324,0050,0050\r\n", "R,1448,1459,0050,0050\r\n",
        "A,1369,1351,0090\r\n", "B,1429,1418,0090\r\n",
        "P,0015,0010,0500,0010\r\n", "T,0300,+0001,0000\r\n",
        "LIVE,0000,1410,1377,0000,0000\r\n",
        "MPU,0000,+0000,+0000,+0000,0000\r\n", "END\r\n"
    };
    assert(memcmp(cfg, expected, sizeof(cfg)) == 0);
    assert(active_l == 1410 && active_r == 1377 && !mode);
    assert(angle_pulses_valid(0) && angle_pulses_valid(1));
    send("?");
    for (unsigned int i = 0; i < sizeof(snapshot_lines) / sizeof(*snapshot_lines); i++) {
        assert(stage);
        chunk();
        assert(used <= sizeof(out));
        expect(snapshot_lines[i]);
    }
    assert(!stage);

    for (int i = 1; i <= 3; i++) {
        char command[] = {'G', '0' + i, '\n', '\0'};
        send(command);
        expect("\r\nOK\r\n");
        assert(mode == i && remaining == expected[i][2]);
        assert(active_l == expected[i][0] && active_r == expected[i][1]);
        frames(remaining - 1);
        assert(mode == i && remaining == 1);
        end_frame();
        assert(mode == 4 && observation == 50 && active_l == 1410 && active_r == 1377);
        send(command);
        expect("\r\nBUSY\r\n");
        frames(50);
        assert(!mode);
    }
}

static void check_angle_control(void) {
    send("G4\n");
    expect("\r\nMPUERR\r\n");
    send("I\n");
    assert(mode == 7);
    injected = 40;
    for (int i = 0; i < 70; i++) tick();
    assert(sensor == 3 && bias == 40 && !mode && !sign_confirmed);

    send("T,300,1,1\nG4\n");
    assert(mode == 5 && active_l == 1328 && active_r == 1324);
    yaw = 80000; tick();
    assert(active_l == 1369 && active_r == 1351);
    yaw = 90000;
    for (int i = 0; i < 10; i++) tick();
    assert(mode == 4 && reason == 1 && active_l == 1410 && active_r == 1377);

    frames(50); send("G5\n");
    assert(mode == 6 && active_l == 1448 && active_r == 1459);
    yaw = -80000; tick();
    assert(active_l == 1429 && active_r == 1418);
    yaw = -90000;
    for (int i = 0; i < 10; i++) tick();
    assert(mode == 4 && reason == 1);

    frames(50); send("A,1304,1307,90\nG4\n");
    expect("\r\nTURNERR\r\n");  /* Older CAL3 left presets are faster than the Dage turn. */
    assert(!mode);
    send("A,1369,1351,90\nB,1377,1370,90\nG5\n");
    expect("\r\nTURNERR\r\n");  /* Older CAL3 right presets are below Dage neutral. */
    assert(!mode);
    send("B,1429,1418,90\nG4\n");
    ack = 0; tick();
    assert(reason == 2 && sensor == 4 && mode == 4 && active_l == 1410);
    ack = 1;

    frames(50); sensor = 3; send("G4\n"); now += 40000; sample();
    assert(reason == 4 && mode == 4);
    frames(50); sensor = 3; send("G4\n"); budget = 1; tick();
    assert(reason == 5 && mode == 4);
    frames(50); send("G4\n"); yaw = -6000; tick();
    assert(reason == 6 && mode == 4);
    frames(50); send("G4\n"); yaw = 92000; tick();
    assert(reason == 7 && mode == 4);
    frames(50); send("G4\n!");
    assert(mode == 4 && !remaining && active_l == 1410 && active_r == 1377);
    frames(50); send("I\n!");
    assert(sensor == 0 && mode == 4);
    frames(50); send("I\n");
    for (int i = 0; i < 70; i++) { injected = i % 2 ? 500 : 0; tick(); }
    assert(sensor == 4 && reason == 3 && !mode);

    sensor = 3; bias = 0; injected = 1310; yaw = fraction = 0; stamp = now;
    for (int i = 0; i < 50; i++) tick();
    assert(yaw >= 9998 && yaw <= 10001);
    yaw_sign = -1; yaw = 0;
    for (int i = 0; i < 50; i++) tick();
    assert(yaw <= -9998 && yaw >= -10001);
    yaw = -180000; raw = -32768; bias = 2000; send("?");
    int chunks = 0;
    while (stage) { chunk(); assert(used <= sizeof(out)); chunks++; }
    assert(chunks == 12);
}

static void check_settings_and_stop(void) {
    send("C1,1550,1250,3,2\nG1\n");
    assert(mode == 1 && active_l == 1550 && active_r == 1250 && remaining == 3);
    send("C0,1411,1391,0,50\n");
    expect("\r\nBUSY\r\n");
    send("C1,xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx!");
    assert(!count && !overflow && !remaining && observation == 2);
    assert(active_l == 1410 && active_r == 1377);
    frames(2); send("C0,1411,1391,0,50\n");
    expect("\r\nOK\r\n");
    assert(active_l == 1410 && cfg[0][0] == 1411);
    send("\x1B");
    assert(active_l == 1411 && active_r == 1391);
    frames(2);

    const char *invalid[] = {
        "C1\n", "C1,1505,1270,0,50\n", "C1,1505,1270,151,50\n",
        "P,0,10,500,10\n", "A,1369,1351,171\n", "T,501,1,1\n"
    };
    for (unsigned int i = 0; i < sizeof(invalid) / sizeof(*invalid); i++) {
        send(invalid[i]);
        expect("\r\nERR\r\n");
    }
}

int main(void) {
    check_defaults_and_timed_moves();
    check_angle_control();
    check_settings_and_stop();
    return 0;
}
"""
    c_path = BUILD / "regression.c"
    exe_path = BUILD / "regression.exe"
    c_path.write_text("#include <assert.h>\n#include <stdint.h>\n#include <string.h>\n" + harness)
    subprocess.run(["gcc", "-std=c99", c_path.name, "-o", exe_path.name], cwd=BUILD, check=True)
    subprocess.run([str(exe_path)], check=True)
    print("PASS: firmware defaults, timed motion, settings, stop, snapshots and MPU angle control")


def check_hex():
    rom = {}
    eof = False
    for line in (ROOT / "dage.hex").read_text(encoding="ascii").splitlines():
        assert line.startswith(":") and not eof, line
        record = bytes.fromhex(line[1:])
        assert len(record) >= 5 and len(record) == record[0] + 5, line
        assert sum(record) % 256 == 0, line
        start = int.from_bytes(record[1:3], "big")
        if record[3] == 1:
            assert start == 0 and record[0] == 0, line
            eof = True
        else:
            assert record[3] == 0 and record[0] > 0, line
            for address, byte in enumerate(record[4:-1], start):
                assert address < 8192 and address not in rom, line
                rom[address] = byte
    assert eof and min(rom) == 0
    print(f"PASS: HEX record lengths, checksums, EOF, no overlap, 8 KB range "
          f"(0x0000-0x{max(rom):04X}, {len(rom)} bytes)")
    return rom


def check_pins(rom):
    # Use symbol addresses from the linked listing and read the bytes from the shipped HEX.
    listing = (BUILD / "dage.rst").read_text(encoding="latin-1")

    def addr(label):
        match = re.search(rf"^\s*([0-9A-F]{{6}}) +\d+ +{label}:", listing, re.MULTILINE)
        assert match, label
        return int(match[1], 16)

    def check_bytes(start, expected):
        actual = bytes(rom[start + offset] for offset in range(len(expected)))
        assert actual == expected, f"0x{start:04X}: {actual.hex(' ')} != {expected.hex(' ')}"

    startup = addr("___sdcc_external_startup")
    main = addr("_main")
    check_bytes(0, bytes.fromhex("02 00 06"))
    check_bytes(0x0009, b"\x12" + startup.to_bytes(2, "big"))
    check_bytes(startup, bytes.fromhex("C2 A7 C2 A6 C2 82 C2 94 75 82 00 22"))
    check_bytes(0x0003, b"\x02" + main.to_bytes(2, "big"))
    check_bytes(main, bytes.fromhex(
        "C2 AF C2 A7 C2 A6 C2 82 C2 94 "
        "C2 B6 C2 B4 C2 80 C2 A5 C2 87 D2 85 D2 86 D2 B0 D2 B1 "
        "75 89 21 75 8D E8 75 8B E8 75 87 00 75 98 50 D2 8E"
    ))
    check_bytes(addr("_i2c_start"), bytes.fromhex("D2 85 D2 86"))
    for label, pin in (("_pulse_l", 0x82), ("_pulse_r", 0x94)):
        check_bytes(addr(label), bytes.fromhex(
            f"C2 8C C2 8D 85 83 8C 85 82 8A D2 {pin:02X} D2 8C "
            f"30 8D FD C2 {pin:02X} C2 8C 22"
        ))
    print("PASS: shipped machine code uses left P0.2, right P1.4, fan off P2.6/P2.7, "
          "MPU P0.5/P0.6/P0.7, UART P3.0/P3.1 at 1200 8N1")


if __name__ == "__main__":
    check_source()
    check_pins(check_hex())
