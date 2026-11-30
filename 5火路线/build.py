import argparse
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parent
BUILD = ROOT / 'build'
SOURCE = ROOT / 'src' / 'core.c'


def build(name, *defines):
    BUILD.mkdir(exist_ok=True)
    image = BUILD / f'{name}.ihx'
    hex_file = ROOT / f'{name}.hex'
    subprocess.run([
        'sdcc', '--model-small', '--stack-auto', '--iram-size', '256',
        '--stack-size', '96', '--code-size', '8192', '--opt-code-size',
        *defines, '-o', str(image), str(SOURCE),
    ], check=True, cwd=BUILD)
    packed = subprocess.run(['packihx', str(image)], capture_output=True,
                            text=True, check=True).stdout
    addresses = set()
    eof = False
    for line in packed.splitlines():
        assert line.startswith(':') and not eof
        record = bytes.fromhex(line[1:])
        size, high, low, kind = record[:4]
        assert len(record) == size + 5 and sum(record) % 256 == 0
        if kind == 0:
            start = high * 256 + low
            for address in range(start, start + size):
                assert address < 8192 and address not in addresses
                addresses.add(address)
        else:
            assert kind == 1 and size == high == low == 0
            eof = True
    assert eof and addresses
    hex_file.write_text(packed, encoding='ascii')
    print(f'{hex_file.name}: {len(addresses)} bytes, max address 0x{max(addresses):04X}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--check-three', action='store_true', help='build the stationary three-input test')
    if parser.parse_args().check_three:
        build('s2-fire-check3', '-DFIRE_INPUT_TEST')
    else:
        build('s2-fire-beta')
