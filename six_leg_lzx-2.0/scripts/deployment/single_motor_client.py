#!/usr/bin/env python3
"""Local diagnostic RPC client. No enable/start subcommand is exposed here."""
import argparse
import json
import socket
import struct


def request(operation,port=8768):
    raw=json.dumps({'operation':operation}).encode()
    with socket.create_connection(('127.0.0.1',port),timeout=2.) as sock:
        sock.sendall(struct.pack('!I',len(raw))+raw)
        def receive(size):
            data=b''
            while len(data)<size:
                part=sock.recv(size-len(data))
                if not part:raise RuntimeError('RPC connection closed')
                data+=part
            return data
        size=struct.unpack('!I',receive(4))[0]
        if not 0<size<262144:raise RuntimeError('Invalid reply length')
        response=json.loads(receive(size))
        if response.get('success') is not True:raise RuntimeError(response.get('error','RPC failed'))
        return response['data']


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('operation',choices=('status','stop','reset','estop_status'))
    args=parser.parse_args()
    try:print(json.dumps(request(args.operation),allow_nan=False))
    except (OSError,RuntimeError,ValueError) as error:
        parser.exit(1,'控制后台请求失败：%s。请检查 hexapod-single-motor 容器日志；若刚启动，请等待启动就绪提示。\n'%error)
