#!/usr/bin/env python3
"""Teste MQTT 3.1.1 real, sem dependencias; nao envia comandos ao rover."""
import argparse
import json
import secrets
import socket
import struct


def string(value):
    raw = value.encode()
    return struct.pack('!H', len(raw)) + raw


def send(sock, kind, data):
    length = len(data)
    encoded = bytearray()
    while True:
        digit = length % 128
        length //= 128
        encoded.append(digit | (128 if length else 0))
        if not length:
            break
    sock.sendall(bytes([kind]) + encoded + data)


def exact(sock, length):
    result = b''
    while len(result) < length:
        part = sock.recv(length-len(result))
        if not part:
            raise RuntimeError('Conexao encerrada')
        result += part
    return result


def receive(sock):
    kind = exact(sock, 1)[0]
    length = 0
    for i in range(4):
        digit = exact(sock, 1)[0]
        length += (digit & 127) * 128**i
        if not digit & 128:
            return kind, exact(sock, length)
    raise RuntimeError('Pacote MQTT invalido')


def connect(host, credentials=None):
    sock = socket.create_connection((host, 1883), timeout=5)
    flags = 2 | (192 if credentials else 0)
    data = string('MQTT') + bytes([4, flags]) + b'\x00\x1e' + string('check-'+secrets.token_hex(6))
    if credentials:
        data += string(credentials['username']) + string(credentials['password'])
    send(sock, 0x10, data)
    kind, ack = receive(sock)
    if kind != 0x20 or len(ack) != 2:
        sock.close()
        raise RuntimeError('CONNACK invalido')
    return sock, ack[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    args = parser.parse_args()
    sub, code = connect(args.host)
    assert code == 0, 'Acesso anonimo recusado'
    topic = 'rover/teste/'+secrets.token_hex(8)
    try:
        send(sub, 0x82, b'\x00\x01'+string(topic)+b'\x00')
        assert receive(sub) == (0x90, b'\x00\x01\x00'), 'SUBACK invalido'
        pub, code = connect(args.host)
        assert code == 0
        try:
            send(pub, 0x30, string(topic)+b'MQTT_OK')
            kind, data = receive(sub)
            assert kind == 0x30 and data == string(topic)+b'MQTT_OK', 'Mensagem divergente'
        finally:
            pub.close()
    finally:
        sub.close()
    print(json.dumps({'host': args.host, 'port': 1883, 'anonymous_access': True, 'publish_subscribe': 'passed'}))


if __name__ == '__main__':
    main()
