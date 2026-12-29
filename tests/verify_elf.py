"""Check the GCC image against the AT32F435RGT7 build profile. Run from the BSP root."""
import argparse
from pathlib import Path
import struct
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--sd-bench", action="store_true")
args = parser.parse_args()
nm = subprocess.check_output(["arm-none-eabi-nm", "rtthread.elf"], text=True)
symbols = {}
for line in nm.splitlines():
    cols = line.split()
    if len(cols) == 3:
        symbols[cols[2]] = int(cols[0], 16)
binary = Path("rtthread.bin").read_bytes()
sp, reset = struct.unpack_from("<II", binary)
assert 0x20000000 < sp <= 0x20060000 and sp % 8 == 0
assert sp == symbols["_estack"] == symbols["_sstack"] + 2048
assert reset == (symbols["Reset_Handler"] | 1)
assert 0x08000000 < reset < 0x08000000 + len(binary) <= 0x08100000
assert not {"__fsym_fc_arm", "__fsym_fc_motor", "__fsym_sdcard_test_start"}.intersection(symbols)
if args.sd_bench:
    assert {"__fsym_blackbox_test_start", "__fsym_reboot", "__fsym_pin"}.issubset(symbols)
    assert not {"flight_control_start", "dshot600_prepare", "dshot600_commit", "rx_init"}.intersection(symbols)
else:
    required = {"flight_control_start", "rx_init", "IMUupdate", "dshot600_prepare", "dshot600_commit",
                "__fsym_fc_status", "__fsym_fc_rates", "__rt_init_cortexm_cputime_init"}
    assert required.issubset(symbols), required.difference(symbols)
    assert not {"__fsym_blackbox_test_start", "__fsym_fatfs_test", "__fsym_reboot",
                "__fsym_pin", "__fsym_imu_calibrate"}.intersection(symbols)
    for ch in range(3, 7):
        assert f" T DMA1_Channel{ch}_IRQHandler" not in nm
    # External IRQ 25 in the CMSIS header. Vector table also contains 16 core entries.
    vector, = struct.unpack_from("<I", binary, (16 + 25) * 4)
    assert vector == (symbols["TMR1_OVF_TMR10_IRQHandler"] | 1)
    assert " T TMR1_OVF_TMR10_IRQHandler" in nm
print(f"PASS {len(binary)} bytes, SP={sp:#010x}, reset={reset:#010x}, vectors and profile symbols")
