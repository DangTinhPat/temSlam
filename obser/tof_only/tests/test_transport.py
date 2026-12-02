import io
import socket

import pytest

from obser.tof_only.transport import relay


def frame(stamp):
    return f'TOFMAP {stamp} 1 0 0 0 0 0 0 0 .04 .24 0' + ' 1' * 64 + '\n'


def test_relay_preserves_source_time_and_streams_to_mapper():
    log, mapper = io.BytesIO(), io.BytesIO()
    sender, receiver = socket.socketpair()
    with sender, receiver, receiver.makefile('rb') as source:
        first, second = frame(4.2).encode(), frame(4.3).encode()
        sender.sendall(first[:20])
        sender.sendall(first[20:] + second)
        sender.shutdown(socket.SHUT_WR)
        assert relay(source, log, mapper) == 2
    assert log.getvalue() == mapper.getvalue() == first + second


@pytest.mark.parametrize('bad', [
    frame(4.1),
    frame(4.3).rstrip(),
    frame(4.3).replace(' 1\n', ' nan\n'),
    frame(4.3).replace(' 1\n', ' 6\n'),
    'TOFMAP ' + '1' * 9000 + '\n',
])
def test_relay_keeps_valid_prefix_and_rejects_bad_frame(bad):
    first = frame(4.2).encode()
    log, mapper = io.BytesIO(), io.BytesIO()
    with pytest.raises(ValueError):
        relay(io.BytesIO(first + bad.encode()), log, mapper)
    assert log.getvalue() == mapper.getvalue() == first
