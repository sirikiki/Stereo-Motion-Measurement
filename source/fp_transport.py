"""Length-bounded local binary transport. No pickle or remote listener."""
import socket,struct,time
MAX_MESSAGE=64*1024*1024

def send(sock,data):
    if len(data)>MAX_MESSAGE:raise ValueError('FP message exceeds limit')
    payload=memoryview(struct.pack('!I',len(data))+data)
    deadline=time.monotonic()+60
    while payload:
        if time.monotonic()>deadline:raise TimeoutError('FP send timed out')
        try:n=sock.send(payload)
        except socket.timeout:continue
        if n<=0:raise ConnectionError('FP transport disconnected')
        payload=payload[n:]

def receive(sock,stop=None,timeout=60):
    deadline=time.monotonic()+timeout
    def exact(n):
        chunks=[]
        while n:
            if stop is not None and stop.is_set():raise InterruptedError('FP cancelled')
            if time.monotonic()>deadline:raise TimeoutError('FP transport timed out')
            try:part=sock.recv(min(n,1024*1024))
            except socket.timeout:continue
            if not part:raise ConnectionError('FP transport disconnected')
            chunks.append(part);n-=len(part)
        return b''.join(chunks)
    n=struct.unpack('!I',exact(4))[0]
    if n>MAX_MESSAGE:raise ValueError('FP message exceeds limit')
    return exact(n)
