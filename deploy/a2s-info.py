#!/usr/bin/env python3
"""Asks a game server for its browser info (Source "A2S_INFO" query).

    python3 a2s-info.py [host] [port]        default: 127.0.0.1 25565

This is the same question the game's server browser asks every server on the
query port. Run it on the server machine to see whether the server answers at
all, and from another machine to see whether the port is reachable from
outside. Read-only; standard library only.
"""
import socket
import struct
import sys

host = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
port = int(sys.argv[2]) if len(sys.argv) > 2 else 25565

REQUEST = b"\xff\xff\xff\xffTSource Engine Query\x00"

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(4)
try:
    sock.sendto(REQUEST, (host, port))
    data, _ = sock.recvfrom(4096)
    if data[4:5] == b"A":  # challenge: repeat the request with it appended
        sock.sendto(REQUEST + data[5:9], (host, port))
        data, _ = sock.recvfrom(4096)
except socket.timeout:
    print(f"{host}:{port}: no answer within 4 s")
    sys.exit(1)
except OSError as e:
    print(f"{host}:{port}: {e}")
    sys.exit(1)

if data[4:5] != b"I":
    print(f"{host}:{port}: unexpected reply type {data[4:5]!r}, {len(data)} bytes")
    sys.exit(1)

pos = 6


def text():
    global pos
    end = data.index(b"\x00", pos)
    value = data[pos:end].decode("utf-8", "replace")
    pos = end + 1
    return value


name, game_map, folder, game = text(), text(), text(), text()
appid, players, max_players, bots = struct.unpack_from("<HBBB", data, pos)
pos += 5
kind, system, password, secure = struct.unpack_from("<ccBB", data, pos)
pos += 4
version = text()
print(f"{host}:{port}: answered, {len(data)} bytes")
print(f"  name={name!r} map={game_map!r} folder={folder!r} game={game!r} appid={appid}")
print(f"  players={players}/{max_players} bots={bots} password={password} version={version!r}")
if pos < len(data):
    flags = data[pos]
    pos += 1
    if flags & 0x80:
        print(f"  game port={struct.unpack_from('<H', data, pos)[0]}")
        pos += 2
    if flags & 0x10:
        print(f"  steamid={struct.unpack_from('<Q', data, pos)[0]}")
        pos += 8
    if flags & 0x40:
        pos += 2
        text()
    if flags & 0x20:
        print(f"  tags={text()!r}")
