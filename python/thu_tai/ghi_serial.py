"""ghi_serial.py - cau noi Serial don gian cho firmware gripper_grip, ghi log co moc thoi gian.
Dung: python3 ghi_serial.py <duong_dan_log>  ; lenh firmware doc tu stdin (moi dong mot lenh, '__quit' de thoat).
Moi dong log: <giay tu luc mo cong>\t>> lenh gui  hoac  \t<< dong board tra ve.
"""
import serial,sys,time,threading,os
log=sys.argv[1]; os.makedirs(os.path.dirname(log),exist_ok=True)
s=serial.Serial('/dev/ttyACM0',115200,timeout=0.1); t0=time.monotonic(); f=open(log,'a',buffering=1)
def rd():
    buf=b''
    while True:
        b=s.read(256)
        if b:
            buf+=b
            while b'\n' in buf:
                l,buf=buf.split(b'\n',1); f.write(f'{time.monotonic()-t0:.3f}\t<< {l.decode(errors="replace").rstrip()}\n')
threading.Thread(target=rd,daemon=True).start()
for line in sys.stdin:
    line=line.strip()
    if line=='__quit': break
    f.write(f'{time.monotonic()-t0:.3f}\t>> {line}\n'); s.write((line+'\n').encode())
