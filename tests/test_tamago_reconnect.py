import json
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from acoustic import listener
from native.tamago import BirdSession, TamagoBearing


class ReconnectTests(unittest.TestCase):
    def test_retry(self):
        def failed():
            raise OSError('USB')
            yield

        audio = Mock(hop=10, window=100)
        fresh = Mock(hop=10, window=100)
        fresh.observe.return_value = {'reason': 'calibrating'}
        with patch.object(listener, 'capture', side_effect=[failed(), iter_blocks()]), \
             patch.object(listener, 'Listener', return_value=fresh), \
             patch.object(listener.time, 'sleep'):
            stream = listener.measurements('hw:test', 16000, audio)
            self.assertEqual(next(stream)[1]['reason'], 'mic_disconnected')
            self.assertEqual(next(stream)[1]['reason'], 'calibrating')
            audio.observe.assert_not_called()
            stream.close()

    def test_rearm(self):
        with patch('native.tamago.socket.socket') as sock:
            import socket
            link = sock.return_value
            link.family, link.type = socket.AF_UNIX, socket.SOCK_SEQPACKET
            bird = TamagoBearing(2., 10)
        session = BirdSession()
        session.request = engine_press = time.monotonic() - 1
        session.endpoint = [1., 0.]
        for seq, reason in enumerate(('mic_disconnected', 'calibrating', 'no_bird')):
            link.recv.side_effect = [json.dumps(dict(seq=seq, valid=False,
                capture_mono=time.monotonic(), reason=reason)).encode(), BlockingIOError()]
            bird.drain()
            fault = session.review(SimpleNamespace(zone_press=engine_press), bird, {}, time.monotonic())
            self.assertEqual(fault, 'tamago_mic_not_ready' if seq < 2 else 'tamago_reconfirm_ab')
            self.assertIsNone(session.endpoint)
        self.assertIsNone(bird.input_veto(time.monotonic()))


def iter_blocks():
    yield time.monotonic(), None
