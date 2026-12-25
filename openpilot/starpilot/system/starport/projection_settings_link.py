"""Settings pages between the car screen (reads only) and the native UI, which owns every setting and checks every change."""
import json
import os
import socket
import time

DEFAULT_SOCKET = '/tmp/starpilot-projection-settings.sock'
CLIENT_SOCKET = '/tmp/starpilot-projection-settings-client.sock'
MAX_REQUEST = 2048
MAX_REPLY = 160 * 1024
ANSWER_WAIT_S = 3.0


def _bound(path):
  sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  try:
    try:
      os.unlink(path)
    except FileNotFoundError:
      pass
    sock.bind(path)
    os.chmod(path, 0o600)
    sock.setblocking(False)
  except BaseException:
    sock.close()
    raise
  return sock


def _unlink(path):
  try:
    os.unlink(path)
  except FileNotFoundError:
    pass


class SettingsServer:
  """Native UI side: at most one request a frame."""
  def __init__(self, path=DEFAULT_SOCKET, client=CLIENT_SOCKET):
    self.path, self.client = str(path), str(client)
    self.sock = _bound(self.path)

  def poll(self, answer) -> bool:
    try:
      raw = self.sock.recv(MAX_REQUEST)
    except BlockingIOError:
      return False
    try:
      request = json.loads(raw)
      number = request['id']
      if type(number) is not int:
        return False
    except (ValueError, KeyError, TypeError):
      return False
    reply = json.dumps({**answer(request), 'id': number}).encode()
    if len(reply) <= MAX_REPLY:
      try:
        self.sock.sendto(reply, self.client)
      except OSError:
        pass  # the car screen left
    return True

  def close(self):
    self.sock.close()
    _unlink(self.path)


class SettingsClient:
  """Car screen side. One question at a time; an answer to an older question is dropped."""
  def __init__(self, path=DEFAULT_SOCKET, client=CLIENT_SOCKET, clock=time.monotonic):
    self.path, self.client, self.clock = str(path), str(client), clock
    self.sock = _bound(self.client)
    self.number = 0
    self.asked_at: float | None = None

  @property
  def waiting(self) -> bool:
    return self.asked_at is not None

  def ask(self, request: dict) -> bool:
    self.number += 1
    self.asked_at = None
    try:
      self.sock.sendto(json.dumps({**request, 'id': self.number}).encode(), self.path)
    except OSError:
      return False
    self.asked_at = self.clock()
    return True

  def answer(self) -> dict | None:
    """The answer, {'error': ...} once it is overdue, or None."""
    for _ in range(4):
      try:
        value = json.loads(self.sock.recv(MAX_REPLY))
      except BlockingIOError:
        break
      except ValueError:
        continue
      if self.asked_at is not None and isinstance(value, dict) and value.get('id') == self.number:
        self.asked_at = None
        return value
    if self.asked_at is not None and self.clock() - self.asked_at > ANSWER_WAIT_S:
      self.asked_at = None
      return {'error': 'The comma did not answer. Try again.'}
    return None

  def close(self):
    self.sock.close()
    _unlink(self.client)
