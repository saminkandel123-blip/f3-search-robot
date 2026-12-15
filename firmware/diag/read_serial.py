import os,termios,time,sys
# 使い方: python3 read_serial.py <秒数> [ポート]（9600bps。IDE のシリアルモニタは閉じておく）
port=sys.argv[2] if len(sys.argv)>2 else '/dev/cu.usbmodem1401'
fd=os.open(port,os.O_RDONLY|os.O_NOCTTY|os.O_NONBLOCK)
a=termios.tcgetattr(fd); a[4]=a[5]=termios.B9600; a[2]|=termios.CLOCAL|termios.CREAD; a[3]=0; termios.tcsetattr(fd,termios.TCSANOW,a)
end=time.time()+float(sys.argv[1]); buf=b''
while time.time()<end:
  try: buf+=os.read(fd,1024)
  except BlockingIOError: time.sleep(0.05)
print(buf.decode('utf-8','replace')[-1500:])
