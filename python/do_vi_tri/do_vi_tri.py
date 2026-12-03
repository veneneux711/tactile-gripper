#!/usr/bin/env python3
"""Đo vị trí, độ song song và độ rơ của má kẹp bằng thước cặp (firmware gripper_grip hoặc gripper_kiem_chung).

Chạy:  python3 python/do_vi_tri.py [--port /dev/ttyACM0] [--lan 5]
Script tự gửi M1 + H (ngón cứng, về vị trí gốc), rồi với mỗi khe hở 10, 30, 50, 70, 85 mm:
  lặp n lần, xen kẽ đi tới từ phía MỞ (từ khe hở + 15 mm) và từ phía ĐÓNG (từ khe hở - 8 mm),
  dừng lại để bạn đo bằng thước cặp: khe hở ở MÉP TRÊN và MÉP DƯỚI của má kẹp (mm).
Kết quả: do_vi_tri/ket_qua/vi_tri_<thời gian>/vi_tri.csv + tom_tat.txt
  (sai số so với lệnh, độ lặp, độ không song song = |trên - dưới|, độ rơ = TB(phía mở) - TB(phía đóng)).
"""
import argparse, os, time, csv, statistics as st
from datetime import datetime
import serial

def wait_ok(ser, timeout=60):
    t = time.time(); last = ''
    while time.time() - t < timeout:
        s = ser.readline().decode('utf8', 'replace').strip()
        if s:
            print('<< ' + s); last = s
            if s.startswith('OK,khe ho'): return float(s.split('=')[1].split()[0])
            if s.startswith('OK,HOME xong'): return 0.0
            if s.startswith('ERR'): raise RuntimeError(s)
    raise RuntimeError('het thoi gian cho phan hoi (dong cuoi: %s)' % last)

def send(ser, cmd):
    print('>> ' + cmd); ser.write((cmd + '\n').encode())

def ask(msg):
    while True:
        try: return float(input(msg).replace(',', '.'))
        except ValueError: print('  nhap so, vd 30.12')

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--port', default='/dev/ttyACM0'); ap.add_argument('--lan', type=int, default=5)
    ap.add_argument('--khong-home', action='store_true'); a = ap.parse_args()
    ser = serial.Serial(a.port, 115200, timeout=0.5); time.sleep(2)
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ket_qua', 'vi_tri_' + datetime.now().strftime('%Y-%m-%d_%H%M%S'))
    os.makedirs(d)
    res = float(input('Do phan giai thuoc cap (mm, vd 0.02): ').replace(',', '.') or 0.02)
    if not a.khong_home:
        send(ser, 'M1'); time.sleep(1); send(ser, 'H'); wait_ok(ser, 90); time.sleep(1)
        ser.reset_input_buffer()
    rows = []
    for g in (10, 30, 50, 70, 85):
        for k in range(a.lan):
            side = 'mo' if k % 2 == 0 else 'dong'
            pre = min(g + 15, 85) if side == 'mo' else max(g - 8, 1)
            if side == 'mo' and g == 85: pre = 85; side = 'mo'  # khong mo qua 85
            send(ser, 'D %g' % pre); wait_ok(ser)
            send(ser, 'D %g' % g); enc = wait_ok(ser)
            print('\n--- Khe hở lệnh %g mm, lần %d, đi tới từ phía %s; encoder báo %.1f mm ---' % (g, k + 1, side.upper(), enc))
            top = ask('  Khe hở MÉP TRÊN má kẹp (mm): '); bot = ask('  Khe hở MÉP DƯỚI má kẹp (mm): ')
            rows.append(dict(lenh_mm=g, lan=k + 1, phia=side, encoder_mm=enc, tren_mm=top, duoi_mm=bot))
            with open(os.path.join(d, 'vi_tri.csv'), 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    out = ['Do phan giai thuoc cap: %.3f mm' % res, '%6s %8s %8s %8s %10s %10s' % ('lenh', 'TB_do', 'sai_so', 'SD', 'song_song', 'do_ro')]
    for g in (10, 30, 50, 70, 85):
        r = [x for x in rows if x['lenh_mm'] == g]
        m = [(x['tren_mm'] + x['duoi_mm']) / 2 for x in r]
        par = st.mean(abs(x['tren_mm'] - x['duoi_mm']) for x in r)
        mo = [(x['tren_mm'] + x['duoi_mm']) / 2 for x in r if x['phia'] == 'mo']
        dg = [(x['tren_mm'] + x['duoi_mm']) / 2 for x in r if x['phia'] == 'dong']
        ro = (st.mean(mo) - st.mean(dg)) if mo and dg else float('nan')
        out.append('%6g %8.3f %8.3f %8.3f %10.3f %10.3f' % (g, st.mean(m), st.mean(m) - g, st.stdev(m) if len(m) > 1 else 0, par, ro))
    txt = '\n'.join(out); open(os.path.join(d, 'tom_tat.txt'), 'w').write(txt + '\n'); print('\n' + txt + '\nLuu o: ' + d)

if __name__ == '__main__':
    main()
