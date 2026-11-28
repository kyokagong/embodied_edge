#!/usr/bin/env python3
"""Keep the previous PC browser address as a link to the Q1-hosted console.

No proxying of commands, tokens, input streams or model execution.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
from urllib.parse import urlsplit


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--listen',required=True)
    p.add_argument('--target',required=True)
    a=p.parse_args()
    host,port=a.listen.rsplit(':',1);ipaddress.ip_address(host)
    target=urlsplit(a.target)
    if (target.scheme!='http' or not target.hostname or not target.port or target.username
            or target.password or target.query or target.fragment or target.path not in ('','/')):
        raise ValueError('concrete Q1 HTTP authority required')
    ipaddress.ip_address(target.hostname)
    base=a.target.rstrip('/')
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.headers.get('Host')!=a.listen:
                self.send_error(403);return
            path=urlsplit(self.path).path
            if path not in ('/','/blinkmorph','/telemetry','/pico/setup'):
                self.send_error(410,'This PC address no longer hosts the control API');return
            self.send_response(307)
            self.send_header('Location',base+('/blinkmorph' if path=='/' else path))
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length','0')
            self.end_headers()
        def log_message(self,*args):pass
    ThreadingHTTPServer((host,int(port)),Handler).serve_forever()


if __name__=='__main__':main()
