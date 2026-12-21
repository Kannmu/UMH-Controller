"""Build and program UMH v8 from this checkout."""
import argparse
import re
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parent
FPGA = ROOT / 'FPGA'
DIAMOND = Path('D:/Software/Lattice Diamond/diamond/3.13/bin/nt64')


def tool(name, folder):
    found = shutil.which(name) or folder / name
    if not Path(found).is_file():
        raise FileNotFoundError(f'请将 {name} 所在目录加入 PATH')
    return found


def prepare_fpga(work):
    # Diamond needs a clean project, preferably outside paths containing spaces.
    for name in ('UMH_8.ldf', 'UMH_8.lpf', 'UMH_81.sty', 'build_full.tcl'):
        shutil.copy(FPGA / name, work)
    shutil.copytree(FPGA / 'src', work / 'src')
    subprocess.run([tool('pnmainc.exe', DIAMOND), 'build_full.tcl'], cwd=work, check=True)
    jed = work / 'impl/UMH_8_impl.jed'
    checksum = re.search(rb'^C([0-9A-Fa-f]{4})\*', jed.read_bytes(), re.M)
    if not checksum:
        raise ValueError('JED 缺少校验码')
    template = (FPGA / 'board.xcf.in').read_text(encoding='utf-8')
    for step, operation in [('program', 'FLASH Erase,Program,Verify'), ('refresh', 'FLASH Refresh')]:
        config = template.format(file=escape(jed.as_posix()), checksum=checksum[1].decode(),
                                 time=datetime.fromtimestamp(jed.stat().st_mtime).strftime('%m/%d/%y %H:%M:%S'),
                                 operation=operation)
        (work / f'{step}.xcf').write_text(config, encoding='utf-8')


def flash_fpga(work, programmer):
    for step in ('program', 'refresh'):
        print(f'FPGA: {step}', flush=True)
        log = work / f'{step}.log'
        # Cable Server inherits the working directory and can outlive pgrcmd.
        subprocess.run([programmer, '-infile', work / f'{step}.xcf', '-logfile', log],
                       cwd=ROOT, check=True)
        if b'Operation: successful.' not in log.read_bytes():
            raise RuntimeError(f'FPGA {step} 未确认成功')


def main():
    parser = argparse.ArgumentParser(description='UMH v8 烧录。请先断开换能器驱动电源！')
    parser.add_argument('target', choices=['mcu', 'fpga', 'both'], type=str.lower)
    parser.add_argument('--build-only', action='store_true', help='仅验证构建，不连接设备')
    args = parser.parse_args()
    mcu = args.target != 'fpga'
    fpga = args.target != 'mcu'
    if not args.build_only:
        print('请确保换能器驱动电源已断开，仅保留数字板供电！', flush=True)
        if mcu:
            ocd = tool('openocd.exe', Path('D:/Software/OpenOCD/bin'))
        if fpga:
            programmer = tool('pgrcmd.exe', DIAMOND)

    # Fresh outputs only. Finish all builds before touching either device.
    (ROOT / 'build').mkdir(exist_ok=True)
    with TemporaryDirectory(dir=ROOT / 'build') as out, TemporaryDirectory(ignore_cleanup_errors=True) as work:
        if mcu:
            folder = Path(out).relative_to(ROOT).as_posix()
            image = f'{folder}/UMH_Controller.elf'
            subprocess.run(['make', '-s', '-j8', f'BUILD_DIR={folder}', image], cwd=ROOT, check=True)
            if not (ROOT / image).stat().st_size:
                raise ValueError('MCU ELF 为空')
        if fpga:
            prepare_fpga(Path(work))
        if args.build_only:
            print('构建验证通过，未烧录。')
            return
        if fpga:
            flash_fpga(Path(work), programmer)
        if mcu:
            print('MCU: program, verify, reset', flush=True)
            subprocess.run([ocd, '-f', 'openocd.cfg', '-c', f'program {image} verify reset exit'],
                           cwd=ROOT, check=True)
    print(f'{args.target} 烧录完成。')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(f'已停止：{exc}')
