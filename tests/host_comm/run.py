"""Run real ARM protocol, DMA transport and HostComm helpers with mocked I/O."""
import io
import shutil
import struct
import subprocess
import zlib
import runpy
from pathlib import Path
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

root = Path(__file__).resolve().parents[2]
build = root / 'build/verification_host_comm'
build.mkdir(parents=True, exist_ok=True)
compiler = shutil.which('arm-none-eabi-gcc')
if not compiler:
    raise RuntimeError('arm-none-eabi-gcc is required')
includes = ['tests/host_comm/stubs', 'tests/lcd_status/stubs', 'source/task',
            'source/bsp/uart', 'source/module/HostComm']
elf_path = build / 'regression.elf'
command = [compiler, '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft', '-std=gnu11',
           '-O1', '-g', '-Wall', '-Wextra', '-ffunction-sections', '-fdata-sections',
           '-nostartfiles', '--specs=nosys.specs']
command += ['-I' + str(root / path) for path in includes]
command += [str(root / 'tests/host_comm/regression.c'),
            str(root / 'source/module/HostComm/host_protocol.c'),
            '-Wl,--gc-sections', '-Wl,-e,TestMain', '-Wl,-Ttext=0x08000000',
            '-Wl,-Tdata=0x20000000', '-Wl,--defsym=__end__=0x20010000',
            '-lm', '-o', str(elf_path)]
result = subprocess.run(command, capture_output=True, text=True, cwd=root)
(build / 'compiler.log').write_text(result.stdout + result.stderr, encoding='utf-8')
if result.returncode:
    raise RuntimeError(result.stdout + result.stderr)
elf = ELFFile(io.BytesIO(elf_path.read_bytes()))
machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
machine.mem_map(0x07FF0000, 0x00210000)
machine.mem_map(0x20000000, 0x00100000)
for segment in elf.iter_segments():
    if segment['p_type'] == 'PT_LOAD':
        machine.mem_write(segment['p_vaddr'], segment.data())
symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
stop = 0x080F0000
machine.reg_write(UC_ARM_REG_SP, 0x200FFFE0)
machine.reg_write(UC_ARM_REG_LR, stop | 1)
machine.emu_start(symbols['TestMain'] | 1, stop, timeout=60_000_000, count=100_000_000)
def word(name):
    return struct.unpack('<I', machine.mem_read(symbols[name], 4))[0]
count, failures = word('test_count'), word('test_failures')
if machine.reg_read(UC_ARM_REG_PC) != stop:
    raise RuntimeError(f'Emulation did not finish after {count} checks')
if failures:
    lines = struct.unpack('<1024I', machine.mem_read(symbols['test_results'], 4096))
    raise AssertionError(f'{failures}/{count} failed at C lines {[line for line in lines if line]}')
payload = struct.pack('<B3x4I9f', 2, 0x12345678, 7, 1234567890, 77, *[i / 10.0 for i in range(9)])
header = b'\xa5\x5a' + struct.pack('<BHH', 1, 65535, len(payload))
golden = header + payload + struct.pack('<I', zlib.crc32(header + payload)) + b'\r\n'
actual = bytes(machine.mem_read(symbols['golden_frame'], len(golden)))
assert actual == golden, 'ARM encoder differs from Python struct/zlib'
(build / 'golden_target.hex').write_text(golden.hex(' '), encoding='ascii')
codec = runpy.run_path(str(root / 'tools/host_comm_probe.py'))
assert codec['encode_target'](65535, 0x12345678, 7, 1234567890, 77, [i / 10.0 for i in range(9)]) == actual
for split in range(len(golden) + 1):
    parser = codec['Parser']()
    decoded = parser.feed(golden[:split], 1.0) + parser.feed(golden[split:], 1.01)
    assert decoded == [(1, 65535, payload)], f'Python split {split}'
parser = codec['Parser']()
damaged = bytearray(golden)
damaged[10] ^= 1
assert parser.feed(b'noise' + damaged + golden + golden, 2.0) == [(1, 65535, payload)] * 2
assert parser.crc_errors == 1
parser = codec['Parser']()
assert not parser.feed(b'\xa5\x5a\x01\0\0\xff\0' + golden, 3.0)
assert parser.feed(b'', 3.101) == [(1, 65535, payload)]
feedback_frame = bytes(machine.mem_read(symbols['golden_feedback'], 161))
parsed_feedback = codec['Parser']().feed(feedback_frame, 4.0)
assert len(parsed_feedback) == 1 and parsed_feedback[0][:2] == (2, 77)
feedback = codec['decode_feedback'](parsed_feedback[0][2])
assert feedback['mode'] == 'RL' and feedback['rc'] is True
assert feedback['rl_execution_connected'] is True and feedback['observed_target_sequence'] == 65535
assert len(feedback['motors']) == 9 and abs(feedback['motors'][-1]['position_rad'] - 0.8) < 1e-6
assert all(motor['valid'] for motor in feedback['motors'])
rdk_codec = runpy.run_path(str(root / 'tools/rdk_h7/h7_protocol.py'))
rdk_feedback = rdk_codec['decode_feedback'](parsed_feedback[0][2])
assert rdk_feedback['claw_clamped'] == {'left': 0, 'right': 0}
claw_frame = bytes(machine.mem_read(symbols['golden_claw_feedback'], 162))
[(cmd, seq, claw_payload)] = rdk_codec['Parser']().feed(claw_frame, 4.0)
assert (cmd, seq) == (2, 78)
claw_feedback = rdk_codec['decode_feedback'](claw_payload)
assert claw_feedback['mode'] == 'RL'
assert claw_feedback['claw_clamped'] == {'left': 1, 'right': 0}
assert claw_feedback['jaw_state'] == {'left': 'CLOSED', 'right': 'OPEN'}
compact_frame = bytes(machine.mem_read(symbols['golden_compact_feedback'], 156))
full_frame = bytes(machine.mem_read(symbols['golden_compact_full_feedback'], 162))
[(cmd, _, compact_payload)] = codec['Parser']().feed(compact_frame, 4.0)
assert cmd == 2 and len(compact_payload) == 143
small = rdk_codec['decode_feedback'](compact_payload)
full = rdk_codec['decode_feedback'](full_frame[7:-6])
assert small == codec['decode_feedback'](compact_payload)
assert small['mode'] == 'RL' and small['rc'] is True and small['compact_feedback']
assert small['adopted_target_sequence'] == 12 and small['observed_target_sequence'] == 13
assert small['target_generated_ms'] == 12345
assert full['command_age_ms'] == 50 and full['target_status'] is not None and full['link_rejection'] is not None
for name in ('target_status', 'command_age_ms', 'link_rejection'):
    assert small[name] is None
    full[name] = None
assert small == dict(full, compact_feedback=True)
tracker = codec['FeedbackSequenceTracker']()
for seq, uptime in [(65534, 1000), (65535, 1020), (0, 1040), (2, 1080), (2, 1080), (1, 1100), (0, 5)]:
    tracker.observe(seq, uptime)
assert tracker.missing == 1 and tracker.duplicate_or_old == 2 and tracker.baseline_resets == 1
assert codec['encode_session'](1, 123)[2] == 4
(build / 'golden_feedback.hex').write_text(feedback_frame.hex(' '), encoding='ascii')
(build / 'heartbeat.hex').write_text(codec['encode'](3, 1).hex(' ').upper(), encoding='ascii')
(build / 'session.hex').write_text(codec['encode_session'](1, 123).hex(' ').upper(), encoding='ascii')
print(f'PASS: {count} ARM checks, Python codec split/recovery checks and C/Python interoperability.')
