from pathlib import Path
import hashlib
import subprocess


root = Path(__file__).resolve().parent
build_dir = root / "build"
build_dir.mkdir(exist_ok=True)
ihx = build_dir / "dage.ihx"

subprocess.run([
    "sdcc", "--model-small", "--stack-auto", "--stack-size", "80",
    "--iram-size", "256", "--code-size", "8192", "--opt-code-size",
    "-o", str(ihx), str(root / "dage.c"),
], cwd=root, check=True)

packed = subprocess.run(["packihx", str(ihx)], capture_output=True, check=True)
hex_path = root / "dage.hex"
hex_path.write_bytes(packed.stdout.replace(b"\r\n", b"\n"))
print(f"{hex_path.name} SHA-256 {hashlib.sha256(hex_path.read_bytes()).hexdigest()}")
