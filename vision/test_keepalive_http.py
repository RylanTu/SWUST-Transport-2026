import threading
import unittest
from http.server import BaseHTTPRequestHandler,HTTPServer
from urllib.request import Request
from keepalive_http import urlopen,_state


class KeepaliveTests(unittest.TestCase):
    def test_reuse_and_reconnect_after_idle(self):
        requests=[]
        class Handler(BaseHTTPRequestHandler):
            protocol_version='HTTP/1.1'
            def log_message(self,*args):pass
            def do_POST(self):
                requests.append(self.client_address)
                self.rfile.read(int(self.headers['Content-Length']))
                self.send_response(200);self.send_header('Content-Length','2');self.end_headers();self.wfile.write(b'{}')
        server=HTTPServer(('127.0.0.1',0),Handler)
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        try:
            req=Request('http://127.0.0.1:%s/test'%server.server_port,data=b'input')
            for _ in range(2):
                with urlopen(req,timeout=1) as reply:self.assertEqual(reply.read(100),b'{}')
            self.assertEqual(requests[0],requests[1])
            _state.used=0
            with urlopen(req,timeout=1) as reply:self.assertEqual(reply.read(100),b'{}')
            self.assertNotEqual(requests[1],requests[2])
        finally:
            _state.connection.close();server.shutdown();server.server_close();thread.join(2)


if __name__=='__main__':unittest.main()
