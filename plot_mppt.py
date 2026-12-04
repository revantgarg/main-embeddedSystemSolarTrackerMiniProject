"""
plot_mppt.py  -  live plots for the Solar MPPT controller (runs on the PC)

Reads the LaunchPad's UART log and shows four plots:
  1. I-V curve of the panel (from the last sweep)
  2. P-V curve with the maximum power point and the live MPPT operating point
  3. Panel power over time (MPPT green, FIXED red)
  4. Battery voltage and servo angle over time
plus a live summary line: mean power in MPPT and FIXED, the MPPT gain,
tracking efficiency, energy, charge state, servo angle, temperature.

Install once:   pip install pyserial matplotlib
Live:           python plot_mppt.py COM5          (Linux/Mac: /dev/ttyACM0)
Saved log:      python plot_mppt.py --file putty.log   (draws once and saves a PNG)

Keys in the plot window:
  s = sweep the P-V curve      m = toggle MPPT / FIXED      p = save a PNG of the window
Close PuTTY / the CCS terminal first: only one program can open the COM port.
Files written: curve_<time>.csv for each sweep, log_<time>.csv for every status line,
and summary_<time>.txt when you close the window (numbers for the report).
"""
import re, sys, time, threading, collections, datetime
import matplotlib.pyplot as plt

NUM = r'(-?[\d.]+)'
STATUS = re.compile(r'^(WAIT|BULK|ABSRB|FLOAT|FAULT)\s+(MPPT|FIXED)\s+Vpv=' + NUM + ' Ipv=' + NUM + ' P=' + NUM +
                    ' Vbat=' + NUM + r' D=(\d+)% E=' + NUM + r'Wh'
                    r'(?: Servo=(\d+))?(?: LDR E/W=(\d+)/(\d+))?(?: T=(-?[\d.]+)C| T=--)?')
POINT = re.compile(r'^' + NUM + ',' + NUM + ',' + NUM + r',(\d+)$')
END = re.compile(r'^CURVE_END Pmax=' + NUM + ' Vmp=' + NUM + ' Imp=' + NUM + r' D=(\d+)%')

stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
curve, new_curve = [], []          # finished sweep, sweep in progress: (V, I, P, D)
mpp = None                         # (Pmax, Vmp, Imp, D)
best_mpp = None                    # largest Pmax seen in this run
live = collections.deque(maxlen=1200)   # (t, V, I, P, mode, state, Vbat, servo)
stats = {'MPPT': [0.0, 0], 'FIXED': [0.0, 0]}   # sum of P, count (only while converting)
last = {}                          # newest values for the summary line
sweeps = 0
in_sweep = False
lock = threading.Lock()
t0 = time.time()
logf = None
RUN = ('BULK', 'ABSRB', 'FLOAT')

def handle(line, now):
    global in_sweep, curve, new_curve, mpp, best_mpp, sweeps
    line = line.strip()
    if not line:
        return
    with lock:
        if line == 'V,I,P,D':
            return
        if line.startswith('CURVE_START'):
            in_sweep, new_curve = True, []
            return
        m = END.match(line)
        if m:
            in_sweep = False
            sweeps += 1
            curve, mpp = new_curve, tuple(float(x) for x in m.groups())
            if best_mpp is None or mpp[0] > best_mpp[0]:
                best_mpp = mpp
            name = 'curve_%s.csv' % datetime.datetime.now().strftime('%H%M%S_%f')[:-3]
            with open(name, 'w') as f:
                f.write('V,I,P,D\n')
                for r in curve:
                    f.write('%.3f,%.3f,%.3f,%d\n' % r)
            print('Sweep saved to %s: Pmax %.2f W at %.2f V, %.3f A' % (name, mpp[0], mpp[1], mpp[2]))
            return
        m = POINT.match(line)
        if m and in_sweep:
            v, i, p, d = m.groups()
            new_curve.append((float(v), float(i), float(p), int(d)))
            return
        m = STATUS.match(line)
        if m:
            st, mode, v, i, p, vb, d, e, servo, le, lw, t = m.groups()
            servo = int(servo) if servo else None
            live.append((now, float(v), float(i), float(p), mode, st, float(vb), servo))
            if st in RUN:
                stats[mode][0] += float(p)
                stats[mode][1] += 1
            last.update(state=st, mode=mode, E=float(e), Vbat=float(vb), servo=servo,
                        ldr=(le, lw) if le else None, T=t)
            if logf:
                logf.write('%.1f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' %
                           (now, st, mode, v, i, p, vb, d, e, servo or '', le or '', lw or '', t or ''))
            return
    print(line)        # anything else (start message, errors) goes to the console

def mean(mode):
    s, n = stats[mode]
    return s / n if n else None

def efficiency():
    """mean power of the last 10 MPPT points divided by Pmax of the last sweep"""
    if not mpp or mpp[0] <= 0:
        return None
    pts = [r[3] for r in list(live)[-10:] if r[4] == 'MPPT' and r[5] in RUN]
    if len(pts) < 5:
        return None
    return 100.0 * sum(pts) / len(pts) / mpp[0]

def summary_text():
    pm, pf = mean('MPPT'), mean('FIXED')
    parts = []
    parts.append('MPPT avg %.2f W' % pm if pm is not None else 'MPPT avg --')
    parts.append('FIXED avg %.2f W' % pf if pf is not None else 'FIXED avg --')
    if pm and pf and pf > 0:
        parts.append('MPPT gain %+.0f %%' % (100.0 * (pm - pf) / pf))
    eff = efficiency()
    if eff:
        parts.append('tracking eff %.1f %%' % eff)
    if last:
        parts.append('E %.3f Wh' % last['E'])
        parts.append('%s  Vbat %.2f V' % (last['state'], last['Vbat']))
        if last.get('servo') is not None:
            parts.append('servo %d°' % last['servo'])
        if last.get('T'):
            parts.append('T %.1f °C' % float(last['T']))
    return '   |   '.join(parts)

def draw(axs):
    a1, a2, a3, a4 = axs
    with lock:
        c, mp, lv = list(curve), mpp, list(live)
    a4r = getattr(draw, 'a4r', None)
    if a4r is None:
        a4r = draw.a4r = a4.twinx()
    for a in (a1, a2, a3, a4, a4r):
        a.cla()
    for a in (a1, a2, a3, a4):
        a.grid(alpha=0.3)
    a1.set_title('I-V curve'); a1.set_xlabel('Panel voltage (V)'); a1.set_ylabel('Current (A)')
    a2.set_title('P-V curve'); a2.set_xlabel('Panel voltage (V)'); a2.set_ylabel('Power (W)')
    a3.set_title('Panel power over time'); a3.set_xlabel('Time (s)'); a3.set_ylabel('Power (W)')
    a4.set_title('Battery voltage and servo angle'); a4.set_xlabel('Time (s)'); a4.set_ylabel('Battery (V)', color='#1f6fb2')
    a4r.set_ylabel('Servo angle (°)', color='#8e44ad'); a4r.yaxis.set_label_position('right')
    if c:
        a1.plot([r[0] for r in c], [r[1] for r in c], '.-', color='#1f6fb2')
        a2.plot([r[0] for r in c], [r[2] for r in c], '.-', color='#1f6fb2', label='sweep')
    if mp:
        a2.plot(mp[1], mp[0], '*', ms=16, color='#e0a000', label='MPP %.2f W @ %.1f V' % (mp[0], mp[1]))
    if lv:
        tail = [r for r in lv[-10:] if r[5] in RUN]
        if tail:
            a2.plot([r[1] for r in tail], [r[3] for r in tail], 'o', color='#c0392b', alpha=0.6, label='operating now')
            a1.plot([r[1] for r in tail], [r[2] for r in tail], 'o', color='#c0392b', alpha=0.6)
        for mode, col in (('MPPT', '#2e8b57'), ('FIXED', '#c0392b')):
            xs = [r[0] for r in lv if r[4] == mode]
            ys = [r[3] for r in lv if r[4] == mode]
            if xs:
                a3.plot(xs, ys, '.', ms=4, color=col, label='%s (avg %.2f W)' % (mode, mean(mode) or 0))
        if a3.get_legend_handles_labels()[0]:
            a3.legend(loc='lower left', fontsize=8)
        a4.plot([r[0] for r in lv], [r[6] for r in lv], '-', color='#1f6fb2', lw=1.2)
        sv = [(r[0], r[7]) for r in lv if r[7] is not None]
        if sv:
            a4r.plot([x[0] for x in sv], [x[1] for x in sv], '-', color='#8e44ad', lw=1.0)
            a4r.set_ylim(0, 180)
    if a2.get_legend_handles_labels()[0]:
        a2.legend(loc='lower left', fontsize=8)
    fig = plt.gcf()
    fig.suptitle('Solar MPPT   (s = sweep, m = MPPT/FIXED, p = save PNG)\n' + summary_text(), fontsize=10.5)

def write_summary():
    pm, pf = mean('MPPT'), mean('FIXED')
    lines = ['Solar MPPT run summary  %s' % stamp,
             'Run time: %.0f s' % (time.time() - t0),
             'Sweeps: %d' % sweeps]
    if best_mpp:
        lines.append('Best sweep: Pmax %.2f W at Vmp %.2f V, Imp %.3f A, duty %d %%' % best_mpp)
    if mpp:
        lines.append('Last sweep: Pmax %.2f W at Vmp %.2f V, Imp %.3f A, duty %d %%' % mpp)
    lines.append('Mean power in MPPT : ' + ('%.2f W over %d samples' % (pm, stats['MPPT'][1]) if pm is not None else 'no data'))
    lines.append('Mean power in FIXED: ' + ('%.2f W over %d samples' % (pf, stats['FIXED'][1]) if pf is not None else 'no data'))
    if pm and pf and pf > 0:
        lines.append('MPPT gain over FIXED: %+.1f %%' % (100.0 * (pm - pf) / pf))
    eff = efficiency()
    if eff:
        lines.append('Tracking efficiency (last 10 MPPT points / last Pmax): %.1f %%' % eff)
    if last:
        lines.append('Final state: %s, Vbat %.3f V, energy %.4f Wh' % (last['state'], last['Vbat'], last['E']))
    name = 'summary_%s.txt' % stamp
    with open(name, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines)); print('Saved', name)

def main():
    global logf
    fig, axs = plt.subplots(2, 2, figsize=(14, 8.5))
    axs = axs.flatten()
    if len(sys.argv) >= 3 and sys.argv[1] == '--file':
        with open(sys.argv[2], errors='ignore') as f:
            for k, line in enumerate(f):
                handle(line, k * 0.5)
        draw(axs); plt.tight_layout(rect=(0, 0, 1, 0.93))
        out = sys.argv[2] + '.png'
        plt.savefig(out, dpi=150); print('Saved', out)
        write_summary()
        return
    if len(sys.argv) < 2:
        print(__doc__); return
    import serial
    ser = serial.Serial(sys.argv[1], 115200, timeout=0.2)
    logf = open('log_%s.csv' % stamp, 'w')
    logf.write('t,state,mode,Vpv,Ipv,P,Vbat,D,E,servo,ldrE,ldrW,T\n')

    def reader():
        buf = b''
        while True:
            buf += ser.read(256)
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                handle(line.decode(errors='ignore'), time.time() - t0)

    threading.Thread(target=reader, daemon=True).start()

    def key(ev):
        if ev.key in ('s', 'm'):
            ser.write(ev.key.encode())
        if ev.key == 'p':
            name = 'plot_%s.png' % datetime.datetime.now().strftime('%H%M%S')
            fig.savefig(name, dpi=150); print('Saved', name)
    for name in [n for n in plt.rcParams if n.startswith('keymap.')]:   # free s, m, p for our use
        plt.rcParams[name] = [k for k in plt.rcParams[name] if k not in ('s', 'm', 'p')]
    fig.canvas.mpl_connect('key_press_event', key)
    plt.ion(); plt.show()
    try:
        while plt.fignum_exists(fig.number):
            draw(axs); plt.tight_layout(rect=(0, 0, 1, 0.93))
            plt.pause(0.5)
            logf.flush()
    except KeyboardInterrupt:
        pass
    fig.savefig('final_%s.png' % stamp, dpi=150)
    logf.close()
    write_summary()

if __name__ == '__main__':
    main()
