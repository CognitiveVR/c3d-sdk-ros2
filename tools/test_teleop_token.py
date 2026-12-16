"""teleop_token.py: the token it mints is one a server would accept, and says what it should.

Standard library only (repo rule). Run: python3 tools/test_teleop_token.py
"""
import base64
import contextlib
import hashlib
import hmac
import io
import json
import os
import pathlib
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import teleop_token  # noqa: E402


def decode(segment: str) -> dict:
    return json.loads(base64.urlsafe_b64decode(segment + '=' * (-len(segment) % 4)))


class Mint(unittest.TestCase):
    def test_the_signature_is_hs256_over_header_and_payload_with_the_secret(self):
        token = teleop_token.mint('key', 'secret', 'robot:a', {'room': 'r'}, 60, now=1000)
        header, payload, signature = token.split('.')
        self.assertEqual(decode(header), {'alg': 'HS256', 'typ': 'JWT'})
        expected = hmac.new(b'secret', f'{header}.{payload}'.encode(), hashlib.sha256).digest()
        self.assertEqual(base64.urlsafe_b64decode(signature + '=' * (-len(signature) % 4)),
                         expected)
        self.assertNotIn('=', token)

    def test_the_claims_name_the_key_the_identity_and_the_lifetime(self):
        token = teleop_token.mint('key', 'secret', 'robot:a', {'room': 'r'}, 60, now=1000)
        claims = decode(token.split('.')[1])
        self.assertEqual(claims['iss'], 'key')
        self.assertEqual(claims['sub'], 'robot:a')
        self.assertEqual(claims['exp'], 1060)
        self.assertLess(claims['nbf'], 1000)
        self.assertEqual(claims['video'], {'room': 'r'})

    def test_an_operator_cannot_publish_media_and_a_robot_can(self):
        self.assertFalse(teleop_token.grants('operator', 'spot')['canPublish'])
        self.assertTrue(teleop_token.grants('robot', 'spot')['canPublish'])
        for role in ('operator', 'robot'):
            granted = teleop_token.grants(role, 'spot')
            self.assertEqual(granted['room'], 'c3d-robot-spot')
            self.assertTrue(granted['canPublishData'])


class CommandLine(unittest.TestCase):
    def run_main(self, argv, environment):
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.dict(os.environ, environment, clear=True), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                code = teleop_token.main(argv)
            except SystemExit as exit_:
                code = exit_.code
        return code, out.getvalue(), err.getvalue()

    def test_prints_the_token_alone(self):
        keys = {'LIVEKIT_API_KEY': 'key', 'LIVEKIT_API_SECRET': 'secret'}
        code, out, _ = self.run_main(['operator', 'spot-3', 'dana'], keys)
        self.assertEqual(code, 0)
        claims = decode(out.strip().split('.')[1])
        self.assertEqual(claims['sub'], 'operator:dana')
        self.assertEqual(claims['video']['room'], 'c3d-robot-spot-3')
        code, out, _ = self.run_main(['robot', 'spot-3'], keys)
        self.assertEqual(decode(out.strip().split('.')[1])['sub'], 'robot:spot-3')

    def test_refuses_without_the_keys_and_never_prints_a_token(self):
        code, out, err = self.run_main(['robot', 'spot-3'], {'LIVEKIT_API_KEY': 'key'})
        self.assertEqual(code, 2)
        self.assertEqual(out, '')
        self.assertIn('LIVEKIT_API_SECRET', err)

    def test_refuses_a_name_that_could_not_be_a_room(self):
        keys = {'LIVEKIT_API_KEY': 'key', 'LIVEKIT_API_SECRET': 'secret'}
        for bad in ('', 'a b', 'robot:1', '../x', 'x' * 64):
            code, out, _ = self.run_main(['robot', bad], keys)
            self.assertEqual(code, 2, bad)
            self.assertEqual(out, '')


if __name__ == '__main__':
    unittest.main()
