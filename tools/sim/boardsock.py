"""The board's sockets (x5emu run/NAME.sock), where the board scene runs.

On the Mac they are unix sockets at those paths. On the Windows PC the emulator offers each as a TCP port on
127.0.0.1; the table of them is a file ({"uart2.sock": 51102, ...}) named by the environment variable X5_PORTS,
the same switch and the same file x5emu's boot.sh and board model take. With X5_PORTS set, a name is its port: a
stream socket is TCP (sent at once, TCP_NODELAY: a unix socket holds nothing back either, and a motor line's reply
is due inside md_control's 1.25 ms), a datagram socket is UDP. The bytes on each are the same in both places.
With X5_PORTS set, a file that cannot be read or a name it does not have is an error; without it, so is asking for
a unix socket where there are none. Nothing here guesses a port or tries another way.
"""
import json
import os
import socket

_tables = {}


def port(path):
    """The TCP/UDP port of the socket at `path` when X5_PORTS names the table; None when the sockets are unix ones."""
    table = os.environ.get("X5_PORTS")
    if not table:
        return None
    stamp = os.path.getmtime(table)
    if _tables.get(table, (None,))[0] != stamp:
        with open(table) as f:
            _tables[table] = (stamp, json.load(f))
    return _tables[table][1][os.path.basename(path)]


def stream(path):
    """A connected stream socket to the board's socket at `path`. OSError while nothing listens there."""
    p = port(path)
    if p is None:
        s = socket.socket(socket.AF_UNIX)
        s.connect(path)
        return s
    # X5_HOST: the machine the board runs on, when it is not this one (x5emu lab/netsock.py offers the board's
    # sockets on its LAN address). Unset: this machine, as before. The sim's own datagram sockets stay local.
    s = socket.create_connection((os.environ.get("X5_HOST") or "127.0.0.1", p))
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return s


def address(path):
    """Where a datagram for the socket at `path` is sent."""
    p = port(path)
    return path if p is None else ("127.0.0.1", p)


def datagram(path):
    """An unbound datagram socket of the kind the socket at `path` is."""
    return socket.socket(socket.AF_UNIX if port(path) is None else socket.AF_INET, socket.SOCK_DGRAM)


def bound(path):
    """A datagram socket bound at `path`: the one place its datagrams arrive."""
    p = port(path)
    if p is None:
        if os.path.exists(path):
            os.unlink(path)
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        s.bind(path)
        return s
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", p))
    return s
