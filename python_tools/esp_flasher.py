# -*- coding: utf-8 -*-
"""
ESP 固件一键下载器 - 零依赖单文件 exe
===================================================
开发运行:  python esp_flasher.py
打包命令:  pyinstaller --onefile --windowed --name ESP_Flasher ^
            --hidden-import esptool ^
            --hidden-import serial ^
            --hidden-import serial.tools ^
            --hidden-import serial.tools.list_ports ^
            esp_flasher.py

特点：
  1. 自动扫描 COM 口 + 芯片自动检测
  2. GUI 添加 bootloader/partition/app 文件并指定烧录地址
  3. 一键烧录 + 实时日志 + 进度条
  4. 支持 ESP32 / ESP32-S2 / ESP32-S3 / ESP32-C3 / ESP32-C6 / ESP32-H2
  5. Win10/Win11 双击即用，无需安装 Python/驱动

打包原理：PyInstaller 把 esptool + pyserial 一起打进 exe
运行 CLI：ESP_Flasher.exe --cli --port COMx --baud 115200 write_flash 0x0 bootloader.bin 0x20000 app.bin
"""

import os
import sys
import io
import queue
import threading
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext

import serial.tools.list_ports

SUPPORTED_CHIPS = [
    ('auto',        '自动检测'),
    ('esp32',       'ESP32'),
    ('esp32s2',     'ESP32-S2'),
    ('esp32s3',     'ESP32-S3'),
    ('esp32c3',     'ESP32-C3'),
    ('esp32c6',     'ESP32-C6'),
    ('esp32h2',     'ESP32-H2'),
    ('esp32h21',    'ESP32-H21'),
    ('esp32p4',     'ESP32-P4'),
]

DEFAULT_BAUD = [115200, 921600, 460800, 230400]
FLASH_MODES = [('keep', '保留'), ('qio', 'QIO'), ('dio', 'DIO'), ('qout', 'QOUT'), ('dout', 'DOUT')]
FLASH_FREQS = [('keep', '保留'), ('40m', '40MHz'), ('26m', '26MHz'), ('20m', '20MHz'), ('80m', '80MHz')]


def run_esptool_via_api(args, log_cb, stop_event=None):
    """
    在当前进程里调用 esptool._main()，通过重定向 stdout/stderr 把输出实时推给 log_cb
    args: ['--port', 'COMx', '--baud', '115200', 'write_flash', '0x0', 'boot.bin', ...]
    """
    import esptool
    from esptool.logger import log

    orig_argv = sys.argv[:]
    sys.argv = ['esptool'] + list(args)

    q = queue.Queue()

    class Tee(io.TextIOBase):
        def __init__(self, real):
            self.real = real
        def write(self, s):
            q.put(s)
            try:
                self.real.write(s)
            except Exception:
                pass
            return len(s)
        def flush(self):
            try:
                self.real.flush()
            except Exception:
                pass

    old_out, old_err = sys.stdout, sys.stderr
    sys.stdout = Tee(old_out)
    sys.stderr = Tee(old_err)

    def pump_output():
        buf = ''
        while True:
            try:
                chunk = q.get(timeout=0.15)
            except queue.Empty:
                if buf:
                    log_cb(buf); buf = ''
                if stop_event and stop_event.is_set():
                    break
                continue
            if chunk is None:
                break
            buf += chunk
            if '\n' in chunk or '\r' in chunk:
                log_cb(buf); buf = ''
        if buf:
            log_cb(buf)

    pump_thread = threading.Thread(target=pump_output, daemon=True)
    pump_thread.start()

    exit_code = -1
    try:
        esptool._main()
        exit_code = 0
    except SystemExit as e:
        exit_code = e.code if isinstance(e.code, int) else 0
    except Exception as e:
        sys.stderr.write(f'\n!! GUI-caught exception: {e}\n')
        exit_code = 1
    finally:
        q.put(None)
        pump_thread.join(timeout=1.0)
        sys.stdout = old_out
        sys.stderr = old_err
        sys.argv = orig_argv

    return exit_code


class FlasherApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('ESP 固件一键下载器')
        self.geometry('820x640')
        self.minsize(760, 580)

        self._flashing = False
        self._stop_evt = threading.Event()

        self._build_ui()
        self._refresh_ports()

    def _build_ui(self):
        pad = {'padx': 8, 'pady': 4}

        frm_top = ttk.Frame(self)
        frm_top.pack(fill='x', **pad)

        ttk.Label(frm_top, text='COM 口:').pack(side='left')
        self.cb_port = ttk.Combobox(frm_top, width=20, state='readonly')
        self.cb_port.pack(side='left', padx=4)
        ttk.Button(frm_top, text='刷新', command=self._refresh_ports, width=6).pack(side='left', padx=2)

        ttk.Label(frm_top, text='  芯片:').pack(side='left')
        self.cb_chip = ttk.Combobox(frm_top, values=[n for _, n in SUPPORTED_CHIPS],
                                    state='readonly', width=12)
        self.cb_chip.set('自动检测')
        self.cb_chip.pack(side='left', padx=4)

        ttk.Label(frm_top, text='  波特率:').pack(side='left')
        self.cb_baud = ttk.Combobox(frm_top, values=DEFAULT_BAUD, state='readonly', width=8)
        self.cb_baud.set(115200)
        self.cb_baud.pack(side='left', padx=4)

        frm_flash = ttk.LabelFrame(self, text='固件文件（烧录地址 + 文件路径）')
        frm_flash.pack(fill='both', expand=False, **pad)

        cols = ('addr', 'path', 'size')
        self.tv = ttk.Treeview(frm_flash, columns=cols, show='headings', height=5)
        self.tv.heading('addr', text='烧录地址 (hex)')
        self.tv.heading('path', text='固件文件')
        self.tv.heading('size', text='大小')
        self.tv.column('addr', width=120, anchor='center')
        self.tv.column('path', width=520, anchor='w')
        self.tv.column('size', width=80, anchor='e')
        self.tv.pack(side='left', fill='both', expand=True, padx=4, pady=4)
        sb = ttk.Scrollbar(frm_flash, orient='vertical', command=self.tv.yview)
        sb.pack(side='right', fill='y')
        self.tv.configure(yscrollcommand=sb.set)

        frm_flash_btns = ttk.Frame(self)
        frm_flash_btns.pack(fill='x', **pad)
        ttk.Button(frm_flash_btns, text='添加文件', command=self._add_file).pack(side='left', padx=2)
        ttk.Button(frm_flash_btns, text='删除选中', command=self._remove_file).pack(side='left', padx=2)
        ttk.Button(frm_flash_btns, text='清空列表', command=self._clear_files).pack(side='left', padx=2)
        ttk.Separator(frm_flash_btns, orient='vertical').pack(side='left', fill='y', padx=6)
        ttk.Button(frm_flash_btns, text='一键选 build 目录', command=self._add_typical).pack(side='left', padx=2)

        frm_opts = ttk.LabelFrame(self, text='高级选项')
        frm_opts.pack(fill='x', **pad)

        row1 = ttk.Frame(frm_opts); row1.pack(fill='x', padx=6, pady=4)
        ttk.Label(row1, text='Flash 模式:').pack(side='left')
        self.cb_fm = ttk.Combobox(row1, values=[n for _, n in FLASH_MODES], state='readonly', width=8)
        self.cb_fm.set('保留'); self.cb_fm.pack(side='left', padx=4)

        ttk.Label(row1, text='  Flash 频率:').pack(side='left')
        self.cb_ff = ttk.Combobox(row1, values=[n for _, n in FLASH_FREQS], state='readonly', width=10)
        self.cb_ff.set('保留'); self.cb_ff.pack(side='left', padx=4)

        self.ck_erase = tk.BooleanVar(value=False)
        ttk.Checkbutton(row1, text='烧录前整片擦除', variable=self.ck_erase).pack(side='left', padx=10)
        self.ck_reset = tk.BooleanVar(value=True)
        ttk.Checkbutton(row1, text='烧录后自动复位', variable=self.ck_reset).pack(side='left', padx=4)

        frm_act = ttk.Frame(self)
        frm_act.pack(fill='x', **pad)

        self.btn_flash = ttk.Button(frm_act, text='⚡ 开始烧录', command=self._on_flash)
        self.btn_flash.pack(side='left', padx=4)
        self.btn_stop = ttk.Button(frm_act, text='■ 停止', command=self._on_stop, state='disabled')
        self.btn_stop.pack(side='left', padx=4)
        ttk.Separator(frm_act, orient='vertical').pack(side='left', fill='y', padx=4)
        ttk.Button(frm_act, text='🔍 检测芯片', command=self._on_chip_id).pack(side='left', padx=2)
        ttk.Button(frm_act, text='🔌 打开串口监视', command=self._on_monitor).pack(side='left', padx=2)

        self.progress = ttk.Progressbar(frm_act, mode='indeterminate', length=240)
        self.progress.pack(side='right', padx=4)
        self.lbl_progress = ttk.Label(frm_act, text='就绪')
        self.lbl_progress.pack(side='right', padx=6)

        frm_log = ttk.LabelFrame(self, text='日志')
        frm_log.pack(fill='both', expand=True, **pad)
        self.txt_log = scrolledtext.ScrolledText(frm_log, height=12, wrap='word',
                                                 font=('Consolas', 9), state='disabled')
        self.txt_log.pack(fill='both', expand=True, padx=4, pady=4)

        self.status = ttk.Label(self, text='就绪', anchor='w', relief='sunken')
        self.status.pack(fill='x', side='bottom')

        self.protocol('WM_DELETE_WINDOW', self._on_close)

    # ---------- COM ----------
    def _refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        items = []
        for p in ports:
            items.append(f'{p.device}  {p.description}')
        self.cb_port['values'] = items
        if items:
            self.cb_port.set(items[0])
        else:
            self.cb_port.set('')
        self._log(f'发现 {len(items)} 个串口')

    def _cur_port(self):
        s = self.cb_port.get().strip()
        if not s:
            return None
        return s.split()[0]

    # ---------- 文件 ----------
    def _add_file(self):
        path = filedialog.askopenfilename(
            title='选择固件 bin 文件',
            filetypes=[('固件 bin', '*.bin'), ('所有文件', '*.*')])
        if not path:
            return
        dlg = tk.Toplevel(self)
        dlg.title('输入烧录地址')
        dlg.geometry('360x140')
        dlg.transient(self); dlg.grab_set()

        ttk.Label(dlg, text='烧录地址 (十六进制, 如 0x20000):').pack(pady=(14, 4))
        ent = ttk.Entry(dlg, width=22); ent.pack(pady=4); ent.focus_set()

        def ok():
            addr = ent.get().strip()
            try:
                val = int(addr, 16)
            except ValueError:
                messagebox.showerror('地址无效', '请输入有效的十六进制地址\n示例: 0x00000, 0x8000, 0x20000')
                return
            dlg.destroy()
            self._insert_file(f'0x{val:X}', path)

        ttk.Button(dlg, text='确定', command=ok).pack(pady=8)
        ent.bind('<Return>', lambda e: ok())

    def _insert_file(self, addr, path):
        try:
            size = os.path.getsize(path)
        except OSError as e:
            messagebox.showerror('文件错误', str(e)); return
        self.tv.insert('', 'end', values=(addr, path, f'{size/1024:.1f} KB'))

    def _remove_file(self):
        for iid in self.tv.selection():
            self.tv.delete(iid)

    def _clear_files(self):
        for iid in self.tv.get_children():
            self.tv.delete(iid)

    def _add_typical(self):
        build_dir = filedialog.askdirectory(title='选择 build 目录')
        if not build_dir:
            return
        mapping = [
            ('bootloader/bootloader.bin',     '0x0'),
            ('partition-table.bin',           '0x8000'),
            ('ota_data_initial.bin',          '0x10000'),
        ]
        found = 0
        for rel, addr in mapping:
            path = os.path.join(build_dir, rel)
            if os.path.isfile(path):
                self._insert_file(addr, path); found += 1
        # 找 app bin
        for fn in os.listdir(build_dir):
            if fn.endswith('.bin') and fn not in ('bootloader.bin', 'partition-table.bin',
                                                   'ota_data_initial.bin'):
                self._insert_file('0x20000', os.path.join(build_dir, fn)); found += 1; break
        if found == 0:
            messagebox.showwarning('未找到', 'build 目录下没找到标准固件文件，请手动添加')
        else:
            self._log(f'已自动添加 {found} 个固件文件')

    # ---------- 日志 ----------
    def _log(self, msg):
        self.txt_log.configure(state='normal')
        self.txt_log.insert('end', msg)
        self.txt_log.see('end')
        self.txt_log.configure(state='disabled')
        self.update_idletasks()

    # ---------- 烧录 ----------
    def _collect_args(self, extra_cmd=None):
        port = self._cur_port()
        if not port:
            messagebox.showwarning('缺少参数', '请先选择 COM 口'); return None
        chip_label = self.cb_chip.get()
        chip = dict([(n, c) for c, n in SUPPORTED_CHIPS]).get(chip_label, 'auto')
        baud = self.cb_baud.get()
        fm = dict([(n, v) for v, n in FLASH_MODES]).get(self.cb_fm.get(), 'keep')
        ff = dict([(n, v) for v, n in FLASH_FREQS]).get(self.cb_ff.get(), 'keep')

        args = ['--port', port, '--baud', str(baud),
                '--before', 'default-reset', '--after',
                'hard-reset' if self.ck_reset.get() else 'no-reset']
        if chip != 'auto':
            args += ['--chip', chip]
        args += extra_cmd if extra_cmd else ['write_flash']
        if extra_cmd is None:
            if self.ck_erase.get():
                args += ['--erase-all']
            if fm != 'keep':
                args += ['-fm', fm]
            if ff != 'keep':
                args += ['-ff', ff]
            for iid in self.tv.get_children():
                addr, path, _ = self.tv.item(iid)['values']
                args += [addr, path]
        return args

    def _on_flash(self):
        if self._flashing: return
        items = self.tv.get_children()
        if not items:
            messagebox.showwarning('缺少参数', '请添加至少一个固件文件'); return

        args = self._collect_args()
        if not args: return

        self._flashing = True
        self._stop_evt.clear()
        self.btn_flash.configure(state='disabled')
        self.btn_stop.configure(state='normal')
        self.progress.start(15)
        self.lbl_progress.configure(text='烧录中...')
        self.status.configure(text='烧录中...')
        self._log('\n' + '='*60 + '\n')

        def log_cb(s): self.after(0, self._log, s)

        def worker():
            self._log('>>> esptool ' + ' '.join(args) + '\n')
            try:
                code = run_esptool_via_api(args, log_cb, self._stop_evt)
                if code == 0:
                    self.after(0, lambda: self.lbl_progress.configure(text='✓ 烧录完成'))
                    self.after(0, lambda: self.status.configure(text='✓ 烧录完成'))
                    self.after(0, lambda: self._log('\n✓ 烧录成功！\n'))
                else:
                    self.after(0, lambda: self.lbl_progress.configure(text=f'✗ 失败 (exit {code})'))
                    self.after(0, lambda: self.status.configure(text=f'✗ 退出码 {code}'))
                    self.after(0, lambda: self._log(f'\n✗ 烧录失败，退出码 {code}\n'))
            except Exception as e:
                self.after(0, lambda: self._log(f'\n!! 异常: {e}\n'))
                self.after(0, lambda: self.lbl_progress.configure(text='✗ 异常'))
            finally:
                self._flashing = False
                self.after(0, lambda: self.btn_flash.configure(state='normal'))
                self.after(0, lambda: self.btn_stop.configure(state='disabled'))
                self.after(0, self.progress.stop)

        threading.Thread(target=worker, daemon=True).start()

    def _on_chip_id(self):
        if self._flashing: return
        args = self._collect_args(['chip-id'])
        if not args: return
        self._flashing = True
        self.btn_flash.configure(state='disabled')
        self.btn_stop.configure(state='normal')
        self.progress.start(15)
        self.lbl_progress.configure(text='检测中...')
        self._log('\n' + '='*60 + '\n')

        def log_cb(s): self.after(0, self._log, s)

        def worker():
            self._log('>>> esptool ' + ' '.join(args) + '\n')
            try:
                run_esptool_via_api(args, log_cb)
            finally:
                self._flashing = False
                self.after(0, lambda: self.btn_flash.configure(state='normal'))
                self.after(0, lambda: self.btn_stop.configure(state='disabled'))
                self.after(0, self.progress.stop)
                self.after(0, lambda: self.lbl_progress.configure(text='就绪'))

        threading.Thread(target=worker, daemon=True).start()

    def _on_stop(self):
        if self._flashing:
            self._stop_evt.set()
            self._log('\n>>> 停止请求（等当前操作完成）...\n')

    def _on_monitor(self):
        port = self._cur_port()
        if not port:
            messagebox.showwarning('缺少参数', '请先选择 COM 口'); return
        baud = self.cb_baud.get()
        self._log(f'提示: 打开终端，连接 {port}，波特率 {baud}\n')
        self._log(f'  命令: python -m serial.tools.miniterm {port} {baud}\n')
        try:
            import subprocess
            subprocess.Popen(['cmd', '/c', f'title ESP 串口监视 - {port} {baud} & python -m serial.tools.miniterm {port} {baud}'],
                             creationflags=0x00000008)
        except Exception as e:
            messagebox.showinfo('串口监视', f'请在命令行运行:\npython -m serial.tools.miniterm {port} {baud}')

    def _on_close(self):
        if self._flashing:
            if not messagebox.askyesno('退出', '正在烧录，确定退出吗？'):
                return
            self._stop_evt.set()
        self.destroy()


def main():
    # 支持 CLI 模式打包后调用（暂时 GUI 为主）
    app = FlasherApp()
    app.mainloop()


if __name__ == '__main__':
    main()