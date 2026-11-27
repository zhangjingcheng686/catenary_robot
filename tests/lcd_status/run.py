"""Compile production C for ARM and execute offline tests with Unicorn.

Requires arm-none-eabi-gcc on PATH, unicorn==2.1.4 and pyelftools==0.32.
Run from the repository root: python tests/lcd_status/run.py
"""
import io
import json
import shutil
import struct
import subprocess
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

root = Path(__file__).resolve().parents[2]
build = root / 'build/verification_lcd_status'
build.mkdir(parents=True, exist_ok=True)
source = (root / 'source/task/MotorControl.c').read_text(encoding='utf-8')
start = source.index('static volatile RobotMode_t requested_mode')
end = source.index('extern osMessageQueueId_t TeachTargetQueueHandle;')
(build / 'control_status.inc').write_text(source[start:end], encoding='utf-8')
compiler = shutil.which('arm-none-eabi-gcc')
if not compiler:
    raise RuntimeError('arm-none-eabi-gcc is required on PATH')
elf_path = build / 'regression.elf'
command = [compiler, '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft',
           '-std=gnu11', '-O1', '-g', '-ffunction-sections', '-fdata-sections',
           '-nostartfiles', '--specs=nosys.specs',
           '-I' + str(root / 'tests/lcd_status/stubs'),
           '-I' + str(build), '-I' + str(root / 'source/task'),
           '-I' + str(root / 'source/module/LCD'), '-I' + str(root / 'source/bsp/lcd'),
           '-I' + str(root / 'source/module/HostComm'), '-I' + str(root / 'source/bsp/uart'),
           str(root / 'tests/lcd_status/regression.c'),
           str(root / 'source/module/LCD/lcd_status.c'),
           '-Wl,--gc-sections', '-Wl,-e,TestMain', '-Wl,-Ttext=0x08000000',
           '-Wl,-Tdata=0x20000000', '-Wl,--defsym=__end__=0x20010000',
           '-lm', '-o', str(elf_path)]
compiled = subprocess.run(command, cwd=root, text=True, capture_output=True)
(build / 'linker.log').write_text(compiled.stdout + compiled.stderr, encoding='utf-8')
if compiled.returncode:
    raise RuntimeError(compiled.stdout + compiled.stderr)
elf = ELFFile(io.BytesIO(elf_path.read_bytes()))
machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
machine.mem_map(0x07FF0000, 0x00210000)
machine.mem_map(0x20000000, 0x00100000)
for segment in elf.iter_segments():
    if segment['p_type'] == 'PT_LOAD':
        machine.mem_write(segment['p_vaddr'], segment.data())
symbols = {symbol.name: symbol['st_value'] for symbol in elf.get_section_by_name('.symtab').iter_symbols()}
stop = 0x080F0000
machine.reg_write(UC_ARM_REG_SP, 0x200FFFE0)
machine.reg_write(UC_ARM_REG_LR, stop | 1)
machine.emu_start(symbols['TestMain'] | 1, stop, timeout=60_000_000, count=50_000_000)
count = struct.unpack('<I', machine.mem_read(symbols['test_count'], 4))[0]
failed = struct.unpack('<I', machine.mem_read(symbols['test_failures'], 4))[0]
lines = struct.unpack('<256I', machine.mem_read(symbols['test_results'], 1024))
if machine.reg_read(UC_ARM_REG_PC) != stop:
    raise RuntimeError(f'Emulation did not finish: PC={machine.reg_read(UC_ARM_REG_PC):08x}, checks={count}')
if failed:
    raise AssertionError(f'{failed}/{count} checks failed at C lines {[line for line in lines if line]}')
def read_word(name):
    return struct.unpack('<I', machine.mem_read(symbols[name], 4))[0]

row_count = read_word('preview_rows')
columns = read_word('preview_columns')
color_offset = read_word('preview_color_offset')
size = read_word('preview_size')
row_y = struct.unpack(f'<{row_count}H', machine.mem_read(symbols['preview_row_y'], row_count * 2))
for name in ('preview_page', 'preview_old_page', 'preview_rl_page'):
    raw = machine.mem_read(symbols[name], size)
    rows = [bytes(raw[i * (columns + 1):i * (columns + 1) + columns]).decode('ascii') for i in range(row_count)]
    colors = struct.unpack(f'<{row_count}H', raw[color_offset:color_offset + row_count * 2])
    dimensions = {key: read_word('preview_' + key) for key in
                  ('width', 'height', 'divider_x', 'divider_y', 'divider_width')}
    (build / f'{name}.json').write_text(json.dumps({'rows': rows, 'colors': colors, 'row_y': row_y, **dimensions}, indent=2), encoding='utf-8')
print(f'PASS: {count} ARM checks: views, expiry/wraparound, motor codes, screw/teach behavior, atomic publication and partial drawing.')
