"""Destination entry for the car screen: searches and choices run on one worker thread, never in the render loop."""
import queue
import threading
import time
import uuid

from openpilot.starpilot.navigation.owner import ConflictError, NavigationOwner, ValidationError

CALLER = 'car-screen'
TYPING_PAUSE_S = 0.35  # a lookup starts once the typing rests this long
MIN_QUERY = 3
MAX_QUERY = 80
NOT_SET_UP = 'Set up navigation in The Galaxy first'


class ProjectionPlaces:
  def __init__(self, owner=None, clock=time.monotonic):
    self.owner = owner if owner is not None else NavigationOwner()
    self.clock = clock
    self.results: list[dict] = []
    self.message = ''
    self.busy = False
    self.saving = False  # the newest job changes the destination
    self.chosen = 0  # goes up when a destination was saved
    self._number = 0  # the newest job; an older one's outcome is dropped
    self._search_id = ''
    # The owner keeps one search for each of these: the Search key's own one leaves the shown suggestions valid.
    self._typing_client, self._search_client = str(uuid.uuid4()), str(uuid.uuid4())
    self._typed: tuple[str, float] | None = None
    self._jobs: queue.SimpleQueue = queue.SimpleQueue()
    self._lock = threading.Lock()
    self._thread: threading.Thread | None = None
    self.new_search()

  def new_search(self) -> None:
    """A fresh typing session: Google and Mapbox bill one session per chosen place."""
    self._search_id = str(uuid.uuid4())
    with self._lock:
      self._number += 1
      self._typed, self.results, self.message, self.busy = None, [], '', False

  def typed(self, text: str) -> None:
    with self._lock:
      self._number += 1  # an answer to the older text no longer counts
      self.busy, self.message = False, ''
      self._typed = (text.strip(), self.clock())
      if len(text.strip()) < MIN_QUERY:
        self._typed, self.results = None, []

  def update(self) -> None:
    """Each frame: start the lookup of a rested text."""
    if self._typed is not None and self.clock() - self._typed[1] >= TYPING_PAUSE_S:
      text, self._typed = self._typed[0], None
      self._start('suggest', text)

  def search(self, text: str) -> None:
    """The Search key: full address search. These results can be kept in the recent places."""
    self._typed = None
    if len(text.strip()) >= 2:
      self.results = [row for row in self.results if row.get('searchId') == self._search_id]  # an earlier Search ends here
      self._start('search', text.strip())

  def choose(self, row: dict, authorized) -> None:
    self._start('choose', (dict(row), authorized))

  def end(self, authorized) -> None:
    self._start('end', authorized)

  def _start(self, kind: str, value) -> None:
    with self._lock:
      self._number += 1
      self.busy, self.saving, self.message = True, kind in ('choose', 'end'), ''
      number = self._number
    if self._thread is None:
      self._thread = threading.Thread(target=self._run, name='car-screen-places', daemon=True)
      self._thread.start()
    self._jobs.put((number, kind, value))

  def _run(self) -> None:
    while (job := self._jobs.get()) is not None:
      number, kind, value = job
      if number != self._number:
        continue
      results, message, chosen = None, '', False
      try:
        results, chosen = self._do(kind, value, number)
        if results == []:
          message = 'Nothing found'
      except ConflictError:
        message = 'Navigation changed. Try again.'
      except (ValidationError, PermissionError) as error:
        message = str(error)
      except Exception:
        message = 'The lookup did not work. Check the connection.'
      with self._lock:
        if number == self._number:
          self.chosen += chosen
          self.busy, self.message = False, message
          if results is not None:
            self.results = results

  def _do(self, kind: str, value, number: int) -> tuple[list[dict] | None, bool]:
    if kind == 'suggest' or kind == 'search':
      settings = self.owner.read()
      if not settings['enabled'] or not settings['token']:
        raise ValidationError(NOT_SET_UP)
      for last in (False, True):
        try:
          # The button's own search needs its own identity: the owner refuses to turn a typing session into one.
          identity, client = (self._search_id, self._typing_client) if kind == 'suggest' else (str(uuid.uuid4()), self._search_client)
          return list(self.owner.search_places(value, CALLER, identity, client, autocomplete=kind == 'suggest')), False
        except ValidationError as error:
          if last or 'Start a new destination search' not in str(error):
            raise
          self._search_id = str(uuid.uuid4())  # the session ran out or another screen changed navigation
    revision = self.owner.read()['revision']
    row, allowed = value if kind == 'choose' else ({}, value)
    def authorized():  # asked right before the save: something newer, or a closed menu, calls it off
      return number == self._number and allowed()
    if kind == 'end':
      self.owner.clear(revision, authorized)
      return None, True
    if row.get('temporary') and row.get('searchId'):
      self.owner.select_place(row['id'], row['searchId'], CALLER, revision, authorized)
    else:
      self.owner.select({key: row[key] for key in ('name', 'latitude', 'longitude', 'address') if key in row}, revision, authorized)
    return None, True

  def close(self) -> None:
    self._number += 1
    self._jobs.put(None)
    if self._thread is not None:
      self._thread.join(timeout=1.0)
    if self._thread is None or not self._thread.is_alive():
      self.owner.close()
