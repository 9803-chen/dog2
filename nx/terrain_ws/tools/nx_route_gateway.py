import json
import socket
import time


class Gateway:
    def __init__(self, token):
        self.conn=socket.create_connection(('192.168.234.1',44007),timeout=.20)
        self.conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.reader=self.conn.makefile('rb')
        self.token=token
        self.seq=0
        self.closed=False

    def send(self,vx,wz):
        self.seq+=1
        cmd=dict(seq=self.seq,token=self.token,unix_ns=time.time_ns(),vx=vx,wz=wz)
        self.conn.sendall((json.dumps(cmd,allow_nan=False)+'\n').encode())
        ack=json.loads(self.reader.readline(1024))
        if ack['seq']!=self.seq:
            raise RuntimeError('Receiver acknowledgement sequence mismatch')
        return ack

    def close(self):
        if self.closed:
            return
        self.closed=True
        try:
            self.send(0.,0.)
        finally:
            self.reader.close()
            self.conn.close()
