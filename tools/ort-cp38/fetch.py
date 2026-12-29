"""Populate the upstream CMake mirror using only checked source archives."""

import hashlib
import subprocess
import tarfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SOURCE = "870ee3772d265d1c7b0799ac7280071f8ecd55b11ee3f11868a3e79c7f4cab0f"
EIGEN = "a50ef69dad8d694136806051841a382f09290c9af811b13a2955b56640484007"
NEEDED = set("""abseil_cpp date dlpack eigen flatbuffers google_nsync json microsoft_gsl
mp11 onnx protobuf protoc_linux_aarch64 pybind11 pytorch_cpuinfo re2 safeint utf8_range""".split())


def download(entry):
    name, url, checksum = entry
    path = Path("cache") / url.split("https://", 1)[1]
    path.parent.mkdir(exist_ok=True, parents=True)
    if not path.exists():
        temp = path.with_suffix(".part")
        subprocess.run(["curl", "--retry", "3", "-fLsS", url, "-o", temp], check=True)
        temp.replace(path)
    data = path.read_bytes()
    valid = hashlib.sha256(data).hexdigest() == EIGEN if name == "eigen" else hashlib.sha1(data).hexdigest() == checksum
    if not valid:
        raise ValueError(f"Checksum mismatch for {path}")


if __name__ == "__main__":
    if hashlib.sha256(Path("ort.tar.gz").read_bytes()).hexdigest() != SOURCE:
        raise ValueError("Unexpected ONNX Runtime source archive")
    with tarfile.open("ort.tar.gz") as archive:
        lines = archive.extractfile("onnxruntime-1.19.2/cmake/deps.txt").read().decode().splitlines()
    entries = [line.split(";") for line in lines if line.split(";")[0] in NEEDED]
    if {entry[0] for entry in entries} != NEEDED:
        raise ValueError("Missing required dependency")
    with ThreadPoolExecutor(5) as pool:
        list(pool.map(download, entries))
