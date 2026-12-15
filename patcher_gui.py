#!/usr/bin/env python3
"""
HRT Performance Map Switch Patcher - GUI

Drag & drop an original 512 KB full read. The tool detects the ECU
(MS43X001 or MS43 430069), patches the 3-slot map switch in and writes the
patched bin + a matching XDF for TunerPro.

Start:   python patcher_gui.py     (or double-click MapSwitch_Patcher.bat)
Optional for real drag & drop:  pip install tkinterdnd2

IMPORTANT: correct the checksum afterwards (e.g. with the MS4x tool), then flash.
Bench test with a recovery path (bootmode/BDM) is mandatory.

(c) 2026 HRT Performance - https://hrtperformance-ulm.de
License: GPL-3.0 with additional terms (attribution) - see LICENSE and NOTICE.md
Original: https://github.com/HRT-Bin/MS43-Map-Switch-Patcher
"""
import os
import sys
import traceback
import webbrowser
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

if getattr(sys, 'frozen', False):
    APP_DIR = os.path.dirname(os.path.abspath(sys.executable))
    BUNDLE_DIR = getattr(sys, '_MEIPASS', APP_DIR)
else:
    APP_DIR = os.path.dirname(os.path.abspath(__file__))
    BUNDLE_DIR = APP_DIR
sys.path.insert(0, BUNDLE_DIR)
sys.path.insert(0, APP_DIR)

import engines
import version

try:
    from tkinterdnd2 import TkinterDnD, DND_FILES
    HAS_DND = True
except Exception:
    HAS_DND = False

# HRT Performance brand colours (same as the website)
BG = '#060607'
SURFACE = '#101012'
SURFACE2 = '#16161a'
LINE = '#2d2d33'
TEXT = '#f2f2f0'
DIM = '#9b9ba3'
BRAND = '#ff6a1f'
BRAND_SOFT = '#ff8c4d'
OK = '#4cc38a'
WARN = '#f5b544'
ERR = '#ff5c5c'
FONT = 'Segoe UI'

VARIANT_LABEL = {
    'ms43x': 'Pedal map switch  -  switch at standstill with brake + throttle',
    'ms43xlive': 'Live map switch  -  switch while driving with the cruise control "+" button',
}


def asset(name):
    return os.path.join(BUNDLE_DIR, 'assets', name)


def clean_drop_path(data):
    data = data.strip()
    if data.startswith('{'):
        return data[1:data.index('}')] if '}' in data else data[1:]
    return data.split()[0] if ' ' in data and not os.path.exists(data) else data


class App:
    def __init__(self, root):
        self.root = root
        self.bin_path = None
        self.raw = None
        self.engine = None
        root.title('%s %s' % (version.PRODUCT, version.TAG))
        root.geometry('760x760')
        root.minsize(660, 660)
        root.configure(bg=BG)
        try:
            root.iconbitmap(asset('hrt.ico'))
        except Exception:
            pass
        self._style()

        # ---- header: logo + product name + release ----
        head = tk.Frame(root, bg=BG)
        head.pack(fill='x', padx=18, pady=(16, 10))
        self.logo = None
        try:
            self.logo = tk.PhotoImage(file=asset('hrt_logo.png'))
            tk.Label(head, image=self.logo, bg=BG).pack(side='left')
        except Exception:
            tk.Label(head, text='HRT PERFORMANCE', bg=BG, fg=TEXT,
                     font=(FONT, 16, 'bold')).pack(side='left')
        right = tk.Frame(head, bg=BG)
        right.pack(side='left', padx=16)
        tk.Label(right, text='Map Switch Patcher', bg=BG, fg=TEXT,
                 font=(FONT, 17, 'bold')).pack(anchor='w')
        tk.Label(right, text='Release %s  (%s)  -  free and open source'
                 % (version.TAG, version.DATE), bg=BG, fg=DIM,
                 font=(FONT, 9)).pack(anchor='w')
        tk.Frame(root, bg=BRAND, height=3).pack(fill='x')

        body = tk.Frame(root, bg=BG)
        body.pack(fill='both', expand=True, padx=18, pady=12)
        self.body = body

        tk.Label(body, text='Supported: BMW Siemens MS43 with MS43X001 custom firmware '
                 '(pedal or live switch) and MS43 430069.',
                 bg=BG, fg=DIM, font=(FONT, 9), anchor='w',
                 justify='left').pack(fill='x', pady=(0, 8))

        # ---- drop zone ----
        self.drop = tk.Label(
            body, text='Drop the original BIN here\n(or click to choose a file)',
            bg=SURFACE, fg=TEXT, font=(FONT, 12), height=5, cursor='hand2',
            highlightthickness=2, highlightbackground=LINE, highlightcolor=BRAND)
        self.drop.pack(fill='x')
        self.drop.bind('<Button-1>', lambda e: self.browse_bin())
        self.drop.bind('<Enter>', lambda e: self.drop.config(highlightbackground=BRAND))
        self.drop.bind('<Leave>', lambda e: self.drop.config(highlightbackground=LINE))
        if HAS_DND:
            self.drop.drop_target_register(DND_FILES)
            self.drop.dnd_bind('<<Drop>>', self.on_drop)
        else:
            self.drop.config(text=self.drop.cget('text') +
                             '\n(for drag & drop: pip install tkinterdnd2)')

        self.prod = tk.Label(body, text='', bg=BG, fg=TEXT, anchor='w',
                             justify='left', font=(FONT, 10, 'bold'))
        self.prod.pack(fill='x', pady=(10, 0))

        # variant choice, only visible if several products detect the bin
        self.varvar = tk.StringVar(value='')
        self.varbox = tk.LabelFrame(body, text=' Variant ', bg=BG, fg=BRAND,
                                    font=(FONT, 9, 'bold'), bd=1, relief='solid',
                                    highlightbackground=LINE)

        self.status = tk.Label(body, text='No file loaded.', bg=BG, fg=DIM,
                               anchor='w', justify='left', font=(FONT, 10))
        self.status.pack(fill='x', pady=(6, 8))

        # ---- output folder ----
        row = tk.Frame(body, bg=BG)
        row.pack(fill='x', pady=4)
        tk.Label(row, text='Output folder', bg=BG, fg=DIM,
                 font=(FONT, 9)).pack(side='left')
        self.outdir = ttk.Entry(row, style='HRT.TEntry')
        self.outdir.pack(side='left', fill='x', expand=True, padx=8)
        ttk.Button(row, text='Browse', style='Ghost.TButton',
                   command=self.browse_outdir).pack(side='left')

        # ---- action ----
        self.btn = ttk.Button(body, text='Patch & save', style='Brand.TButton',
                              command=self.run)
        self.btn.pack(fill='x', pady=(10, 8))
        self.btn.state(['disabled'])

        warn = tk.Label(body, text='Correct the checksum afterwards (e.g. MS4x tool), '
                        'then flash. Always have a recovery path (bootmode/BDM) '
                        'before flashing.', bg=BG, fg=WARN, font=(FONT, 9),
                        anchor='w', justify='left')
        warn.pack(fill='x')
        warn.bind('<Configure>', lambda e: warn.config(wraplength=e.width))

        self.log = tk.Text(body, height=10, font=('Consolas', 9), bg=SURFACE,
                           fg='#d6d6d2', insertbackground=TEXT, relief='flat',
                           highlightthickness=1, highlightbackground=LINE)
        self.log.pack(fill='both', expand=True, pady=(8, 0))

        # ---- footer ----
        tk.Frame(root, bg=LINE, height=1).pack(fill='x')
        foot = tk.Frame(root, bg=BG)
        foot.pack(fill='x', padx=18, pady=8)
        tk.Label(foot, text='© %s' % version.VENDOR, bg=BG, fg=DIM,
                 font=(FONT, 9)).pack(side='left')
        link = tk.Label(foot, text=version.URL.replace('https://', ''), bg=BG,
                        fg=BRAND, cursor='hand2', font=(FONT, 9, 'underline'))
        link.pack(side='left', padx=10)
        link.bind('<Button-1>', lambda e: webbrowser.open(version.URL))
        tk.Label(foot, text='GPL-3.0', bg=BG, fg=DIM,
                 font=(FONT, 9)).pack(side='left')
        ttk.Button(foot, text='About', style='Ghost.TButton',
                   command=self.about).pack(side='right')

        self.logln('%s %s (%s)' % (version.PRODUCT, version.TAG, version.DATE))
        self.logln('by %s - %s' % (version.VENDOR, version.URL))
        self.logln('Products: ' + ', '.join(e.id for e in engines.all_products()))
        for e in engines.all_products():
            if not e.base_xdf or not os.path.exists(e.base_xdf):
                self.logln('WARNING: base XDF for %s missing - no XDF output '
                           'for this product.' % e.id)

    def _style(self):
        st = ttk.Style(self.root)
        try:
            st.theme_use('clam')
        except tk.TclError:
            pass
        st.configure('Brand.TButton', background=BRAND, foreground='#111',
                     font=(FONT, 11, 'bold'), padding=10, borderwidth=0)
        st.map('Brand.TButton',
               background=[('disabled', SURFACE2), ('active', BRAND_SOFT)],
               foreground=[('disabled', '#55555c')])
        st.configure('Ghost.TButton', background=SURFACE2, foreground=TEXT,
                     font=(FONT, 9), padding=(10, 4), borderwidth=1,
                     bordercolor=LINE)
        st.map('Ghost.TButton', background=[('active', LINE)])
        st.configure('HRT.TEntry', fieldbackground=SURFACE, foreground=TEXT,
                     insertcolor=TEXT, bordercolor=LINE, lightcolor=LINE,
                     darkcolor=LINE)
        st.configure('HRT.TRadiobutton', background=BG, foreground=TEXT,
                     font=(FONT, 10), indicatorcolor=SURFACE)
        st.map('HRT.TRadiobutton', background=[('active', BG)],
               indicatorcolor=[('selected', BRAND)])

    def logln(self, s):
        self.log.insert('end', s + '\n')
        self.log.see('end')
        self.root.update_idletasks()

    def on_drop(self, event):
        self.load_bin(clean_drop_path(event.data))

    def browse_bin(self):
        p = filedialog.askopenfilename(
            title='Choose the original bin',
            filetypes=[('Bin files', '*.bin'), ('All files', '*.*')])
        if p:
            self.load_bin(p)

    def browse_outdir(self):
        p = filedialog.askdirectory(title='Output folder')
        if p:
            self.outdir.delete(0, 'end')
            self.outdir.insert(0, p)

    def fail(self, msg, log):
        self.prod.config(text='')
        self.status.config(text=msg, fg=ERR)
        self.logln(log)
        self.engine = None
        self.btn.state(['disabled'])

    def load_bin(self, path):
        if not path or not os.path.exists(path):
            return
        self.bin_path = path
        self.engine = None
        self.drop.config(text='\U0001F4C4  ' + os.path.basename(path), fg=TEXT)
        if not self.outdir.get():
            self.outdir.insert(0, os.path.dirname(path))
        self.logln('\n=== Loaded: %s ===' % os.path.basename(path))
        try:
            self.raw = open(path, 'rb').read()
        except Exception as e:
            self.fail('Read error: %s' % e, 'Read error: %s' % e)
            return

        cands = engines.detect_products(self.raw)
        self.show_variants(cands)
        if not cands:
            pe, pinfo = engines.detect_patched(self.raw)
            if pe:
                self.fail('✗ This bin is ALREADY patched: %s, %s.\n'
                          'Please use the original (unpatched) read.' % (pe.id, pinfo),
                          'Already patched: %s %s' % (pe.id, pinfo))
                return
            self.fail('✗ No supported ECU detected (neither MS43X001 nor '
                      'MS43 430069). Is it a 512 KB full read?',
                      'NOT detected - no matching engine.')
            return
        self.select_engine(cands[0])

    def show_variants(self, cands):
        """If several products detect the same bin (MS43X001: pedal AND live),
        let the user choose the variant. Otherwise hide the choice."""
        for w in self.varbox.winfo_children():
            w.destroy()
        if len(cands) < 2:
            self.varbox.pack_forget()
            return
        self.varvar.set(cands[0].id)
        for e in cands:
            ttk.Radiobutton(self.varbox, text=VARIANT_LABEL.get(e.id, e.name),
                            variable=self.varvar, value=e.id, style='HRT.TRadiobutton',
                            command=lambda: self.select_engine(
                                engines.get(self.varvar.get()))
                            ).pack(anchor='w', padx=10, pady=2)
        self.varbox.pack(fill='x', pady=(6, 2), after=self.prod)

    def select_engine(self, eng):
        self.engine = eng
        self.prod.config(text='⚙  Detected: %s\n     %s' % (eng.name, eng.ecu), fg=TEXT)
        self.status.config(text='✓ Ready to patch (%s).' % eng.id, fg=OK)
        self.btn.state(['!disabled'])
        self.logln('Detected: %s' % eng.id)

    def run(self):
        if not self.bin_path or not self.engine:
            messagebox.showwarning('No file', 'Load a supported bin first.')
            return
        eng = self.engine
        outdir = self.outdir.get().strip() or os.path.dirname(self.bin_path)
        if not os.path.isdir(outdir):
            messagebox.showerror('Folder', 'The output folder does not exist.')
            return
        self.logln('\nPatching %s ...' % eng.id)
        try:
            out, info = eng.patch(self.raw)
        except ValueError as e:
            self.logln('ERROR: %s' % e)
            messagebox.showerror('Patch aborted', str(e))
            return
        except Exception:
            self.logln('UNEXPECTED ERROR:\n' + traceback.format_exc())
            messagebox.showerror('Error', 'See the log.')
            return
        for line in info.get('log', []):
            self.logln('   ' + line)

        stem = os.path.splitext(os.path.basename(self.bin_path))[0]
        stem = '%s_%s_%s' % (stem, eng.id.upper(), version.TAG)
        out_bin = os.path.join(outdir, stem + '_MAPSWITCH.bin')
        try:
            open(out_bin, 'wb').write(out)
        except Exception as e:
            messagebox.showerror('Write error', str(e))
            return
        self.logln('--- BIN written: %s' % out_bin)

        xdf_path = None
        if eng.base_xdf and os.path.exists(eng.base_xdf):
            try:
                xdf_path = os.path.join(outdir, stem + '.xdf')
                open(xdf_path, 'w', encoding='utf-8').write(eng.xdf())
                self.logln('--- XDF written: %s' % xdf_path)
            except Exception as e:
                xdf_path = None
                self.logln('XDF error: %s' % e)
                messagebox.showwarning('XDF', 'Bin done, but XDF error:\n%s' % e)
        else:
            self.logln('XDF skipped (no base XDF for %s).' % eng.id)

        self.status.config(text='✓ Done: %s' % os.path.basename(out_bin), fg=OK)
        msg = 'Done!  (%s, release %s)\n\nBin:  %s\n' % (eng.id, version.TAG, out_bin)
        if xdf_path:
            msg += 'XDF:  %s\n' % xdf_path
        msg += ('\n⚠ Correct the checksum (e.g. MS4x tool), THEN flash.\n'
                'A bench test with a recovery path (bootmode/BDM) is mandatory.')
        messagebox.showinfo('Done', msg)

    def about(self):
        messagebox.showinfo(
            'About',
            '%s %s (%s)\n\n'
            'A 3-slot map switch for BMW Siemens MS43 ECUs\n'
            '(MS43X001 custom firmware and MS43 430069).\n\n'
            'Made by %s\n%s\n\n'
            'Free and open source under the GPL-3.0 (see NOTICE.md).\n'
            'Forks and re-releases must publish their full source\n'
            'and credit the original project:\n'
            'github.com/HRT-Bin/MS43-Map-Switch-Patcher\n'
            'Base XDFs by the MS4x Dev Team (ms4x.net).\n\n'
            'Use at your own risk. For off-road / motorsport use only.'
            % (version.PRODUCT, version.TAG, version.DATE, version.VENDOR, version.URL))


def main():
    root = TkinterDnD.Tk() if HAS_DND else tk.Tk()
    App(root)
    root.mainloop()


if __name__ == '__main__':
    main()
