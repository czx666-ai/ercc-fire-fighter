import argparse
from pathlib import Path
import re
import subprocess
import tempfile


PROJECT = Path(__file__).resolve().parent
FIRE_BITS = {"1": 0x01, "9": 0x02, "3": 0x04, "2": 0x08}
MODES = {
    "fire": ("s3-fire-beta", 96, []),
    "route-only": ("s3-route-only-beta", 96, ["-DROUTE_ONLY"]),
    "trace": ("s3-route-trace-beta", 128, ["-DROUTE_ONLY", "-DROUTE_TRACE"]),
}


def verify_hex(data: bytes) -> None:
    lines = data.splitlines()
    if not lines or lines[-1] != b":00000001FF":
        raise ValueError("HEX 缺少结束记录")

    used_addresses = set()
    for line in lines[:-1]:
        if not line.startswith(b":"):
            raise ValueError("HEX 记录格式错误")
        record = bytes.fromhex(line[1:].decode("ascii"))
        if len(record) < 5 or len(record) != record[0] + 5 or sum(record) % 256:
            raise ValueError("HEX 记录长度或校验和错误")
        address = int.from_bytes(record[1:3], "big")
        end = address + record[0]
        if record[3] != 0 or end > 8192:
            raise ValueError("HEX 超出 AT89S52 的 8 KB 程序空间")
        addresses = range(address, end)
        if any(byte_address in used_addresses for byte_address in addresses):
            raise ValueError("HEX 中存在重叠记录")
        used_addresses.update(addresses)
    if not used_addresses:
        raise ValueError("HEX 缺少程序数据")


def main() -> int:
    parser = argparse.ArgumentParser(description="按 S3 上路火号生成灭火小车固件")
    parser.add_argument("fires", nargs="*", metavar="火号", help="支持 1、2、3、9，省略时生成全路线")
    parser.add_argument("--mode", choices=MODES, default="fire")
    parser.add_argument("--output-dir", type=Path, default=PROJECT)
    args = parser.parse_args()

    requested = set(re.sub(r"[\s,，、]+", "", " ".join(args.fires))) if args.fires else set(FIRE_BITS)
    if not requested or requested.difference(FIRE_BITS):
        parser.error("请输入 1、2、3、9 中的一个或多个火号，例如 19 或 1 9")

    canonical = "".join(fire for fire in FIRE_BITS if fire in requested)
    mask = sum(FIRE_BITS[fire] for fire in requested)
    stem, stack, defines = MODES[args.mode]
    if len(requested) != len(FIRE_BITS):
        stem += "-" + canonical

    output_dir = args.output_dir.resolve()
    output = output_dir / (stem + ".hex")
    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="s3-build-", dir=output_dir) as temporary:
            staging = Path(temporary)
            ihx = staging / (stem + ".ihx")
            subprocess.run([
                "sdcc", *defines, f"-DS3_FIRE_MASK={mask}", "--model-small", "--stack-auto",
                "--stack-size", str(stack), "--iram-size", "256", "--code-size", "8192",
                "--opt-code-size", "-o", str(ihx), "s3-fire-beta.c",
            ], cwd=PROJECT, check=True)
            data = subprocess.run(["packihx", str(ihx)], check=True, stdout=subprocess.PIPE).stdout
            verify_hex(data)
            staged_output = staging / output.name
            staged_output.write_bytes(data)
            staged_output.replace(output)
    except (OSError, subprocess.CalledProcessError, ValueError) as error:
        parser.exit(1, f"构建失败，请检查 SDCC、packihx 和输出目录。{error}\n")

    print(f"火点 {' → '.join(canonical)}。固件 {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
