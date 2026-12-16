import os,termios,time,sys,threading
# 走行ログ用（robot_main Rev.0.8 以降）: python3 log_serial.py <秒数> [保存先] [ポート]
#   環境変数 AUTO_START=<秒> を付けると、Enter を待たずに、その秒数のあとで 's' を送る（Claude から動かすとき用）
#   115200bps。受け取った行に開始からの秒数を付けて、画面とファイルに出す。IDE のシリアルモニタは閉じておく。
#   ポートを開くと Arduino はリセットされる。起動表示が出たら Enter を押すと 's' を送り、約1秒後に走り出す
#   （START_BY_SERIAL=true のとき）。ログは指定の秒数で止まる。途中で止めるときは Ctrl+C（それまでの分は保存される）。
sec=float(sys.argv[1])
out=sys.argv[2] if len(sys.argv)>2 else time.strftime('run_%Y%m%d_%H%M%S.log')
port=sys.argv[3] if len(sys.argv)>3 else '/dev/cu.usbmodem1401'
fd=os.open(port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
a=termios.tcgetattr(fd); a[4]=a[5]=termios.B115200; a[2]|=termios.CLOCAL|termios.CREAD; a[3]=0; termios.tcsetattr(fd,termios.TCSANOW,a)
t0=time.time()
def waitkey():
  try:
    input()
    os.write(fd,b's'); print('>>> s を送った（約1秒後に走り出す）',flush=True)
  except Exception: pass
auto=os.environ.get('AUTO_START')
if auto:
  def autostart():
    time.sleep(float(auto)); os.write(fd,b's'); print('>>> s を送った（約1秒後に走り出す）',flush=True)
  threading.Thread(target=autostart,daemon=True).start()
  print('記録中。%s 秒後に s を送る' % auto,flush=True)
else:
  threading.Thread(target=waitkey,daemon=True).start()
  print('記録中。ロボットの起動表示が出たら Enter で走り出す',flush=True)
buf=b''
try:
  with open(out,'w',encoding='utf-8') as f:
    while time.time()-t0<sec:
      try: buf+=os.read(fd,1024)
      except BlockingIOError: time.sleep(0.01); continue
      while b'\n' in buf:
        line,buf=buf.split(b'\n',1)
        s='%7.2f %s'%(time.time()-t0,line.decode('utf-8','replace').rstrip())
        f.write(s+'\n'); f.flush(); print(s,flush=True)
except KeyboardInterrupt: pass
print('saved:',os.path.abspath(out))
