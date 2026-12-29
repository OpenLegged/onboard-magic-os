"""Compile the actual ARM write block with synthetic cpuinfo records."""
import subprocess
import tempfile
from pathlib import Path

source = Path("onnxruntime/core/common/cpuid_info.cc").read_text()
start = source.index("auto coreid = proc->linux_id;")
block = source[start:source.index("\n    }", start)]
test = """
#include <cassert>
#include <cstddef>
#include <vector>
int main() {
  constexpr int cpuinfo_uarch_cortex_a53=1, cpuinfo_uarch_cortex_a55r0=2, cpuinfo_uarch_cortex_a55=3;
  struct Core { int uarch; } core{1};
  const auto* corep = &core;
  for (int count : {4,8}) {
    for (int id : {0,3,4,7,-1}) {
      std::vector<unsigned> core_uarchs_(count);
      std::vector<bool> is_armv8_narrow_ld_(count);
      struct Processor { int linux_id; } p{id};
      for (auto* proc : {&p}) {
        BLOCK
      }
      for (int i=0; i<count; ++i) {
        assert(core_uarchs_[i] == (i==id));
        assert(is_armv8_narrow_ld_[i] == (i==id));
      }
    }
  }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / "bounds"
    subprocess.run(["g++", "-std=c++17", "-D_GLIBCXX_ASSERTIONS", "-x", "c++", "-", "-o", binary],
                   input=test.replace("BLOCK", block), text=True, check=True)
    subprocess.run([binary], check=True)
