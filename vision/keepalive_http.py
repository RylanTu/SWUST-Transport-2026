"""按线程复用本地局域网 HTTP 连接；失败关闭，下一次请求重新连接。"""
import http.client
import socket
import threading
import time
from urllib.parse import urlsplit
from urllib.request import urlopen as standard_urlopen

_state=threading.local()


class Reply:
    def __init__(self,response,connection):
        self.response=response;self.connection=connection
        self.accepted_id=response.getheader('X-Request-Accepted')
    def __enter__(self):return self
    def read(self,size):
        try:return self.response.read(size)
        except (OSError,http.client.HTTPException) as exc:
            self.connection.close();raise OSError(str(exc))
    def __exit__(self,kind,value,trace):
        if kind is not None or not self.response.isclosed():self.connection.close()
        self.response.close()
        _state.used=time.monotonic()


def urlopen(request,timeout):
    parts=urlsplit(request.full_url)
    if parts.scheme!='http':return standard_urlopen(request,timeout=timeout)
    key=(parts.hostname,parts.port or 80)
    if getattr(_state,'key',None)!=key:
        if getattr(_state,'connection',None) is not None:_state.connection.close()
        _state.connection=http.client.HTTPConnection(*key,timeout=timeout);_state.key=key
    connection=_state.connection
    if time.monotonic()-getattr(_state,'used',float('-inf'))>1:
        connection.close()
    try:
        if connection.sock is None:connection.connect()
        connection.sock.settimeout(timeout)
        connection.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        connection.request(request.get_method(),parts.path+('?' + parts.query if parts.query else ''),
                           body=request.data,headers=dict(request.header_items()))
        response=connection.getresponse()
        if response.status!=200:
            connection.close();raise OSError('HTTP %s'%response.status)
        return Reply(response,connection)
    except (OSError,http.client.HTTPException) as exc:
        connection.close();raise OSError(str(exc))
