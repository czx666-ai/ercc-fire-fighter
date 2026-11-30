import hashlib
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent
(root / 'build').mkdir(exist_ok=True)
subprocess.run([
    'sdcc', '--model-small', '--stack-auto', '--stack-size', '80',
    '--iram-size', '256', '--code-size', '8192', '--opt-code-size',
    '-o', 'build/erge.ihx', 'calab.c',
], cwd=root, check=True)
packed = subprocess.run(['packihx', 'build/erge.ihx'], cwd=root, check=True,
                        stdout=subprocess.PIPE, text=True, encoding='ascii')
hex_file = root / 'erge.hex'
hex_file.write_text(packed.stdout, encoding='ascii')
print(f'{hex_file.name} SHA-256 {hashlib.sha256(hex_file.read_bytes()).hexdigest()}')
