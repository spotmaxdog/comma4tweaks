"""The car screen's own menu: enter a destination, and the comma's settings pages.

Moving, it is a narrow panel of saved and recent places, one tap each; what stands beside it keeps working. The keyboard works too,
below the speed and the speed limit (the owner's choice); the settings need the car to stand still.
An alert closes it, or hides the keyboard until it is over: nothing here may cover one. Standing still, a small one ("press resume") can stay for minutes: it is shown in the menu instead.
"""
from openpilot.starpilot.system.starport.projection_layout import CAR_EXIT, CAR_EXIT_SIZE, layout_metadata_for_viewport, placement_size
from openpilot.starpilot.system.starport.projection_places import MAX_QUERY, NOT_SET_UP

SLOP = 30
MARGIN, HEADER, ROW, GAP = 30, 120, 118, 12
MOVING_TOP, MOVING_WIDTH = 340, 660  # below the speed and the speed limit, beside the road
KEYS = ('1234567890', 'qwertyuiop', "asdfghjkl'", 'zxcvbnm,.-')
KEY_HEIGHT, MOVING_KEY_HEIGHT = 92, 70
TYPING_TOP = 330  # moving
KEYBOARD_ROWS = 5
BUTTON = CAR_EXIT_SIZE
UNSEEN_S = 0.4  # a finger down this soon after a change was aimed at the picture before it
LEFT_OPEN_S, LEFT_TYPING_S = 20.0, 60.0  # moving, it closes by itself this long after the last touch


def button_place(layout, screen_width: int, screen_height: int) -> tuple[float, float]:
  width, height = BUTTON
  widgets = (layout or {}).get('widgets', {})
  exit_placed = widgets.get(CAR_EXIT) or {'x': MARGIN, 'y': screen_height - MARGIN - height}
  x, y = exit_placed['x'], exit_placed['y']
  taken = []
  if widgets:
    known = layout_metadata_for_viewport((screen_width, screen_height))['widgets']
    for key, placed in widgets.items():
      if placed['enabled'] and key in known and key not in ('pip_left', 'pip_right'):  # the side cameras only show now and then
        taken.append((placed['x'], placed['y'], *placement_size(key, known[key], placed, layout)))
  steps = range(24, 640, 20)
  places = [(x + side * (width + step), y) for step in steps for side in (1, -1)] + [(x, y + side * (height + step)) for step in steps for side in (-1, 1)]
  inside = [(left, top) for left, top in places
            if MARGIN <= left <= screen_width - MARGIN - width and MARGIN <= top <= screen_height - MARGIN - height]
  return next((place for place in inside if not any(place[0] < a + w and a < place[0] + width and place[1] < b + h and b < place[1] + height
                                                    for a, b, w, h in taken)), inside[0])


class ProjectionMenu:
  def __init__(self, rl, fonts, role, viewport, places, link):
    self.rl, self.fonts, self.role = rl, fonts, role
    self.width, self.height = viewport
    self.places, self.link = places, link
    self.open = False
    self.tab = 'places'      # 'places', 'typing' or 'settings'
    self.text = ''
    self.scroll = 0
    self.document: dict | None = None
    self.page: dict | None = None
    self.trail: list[tuple[str, int]] = []  # settings pages above this one, with their scroll
    self.notice = ''
    self.question: tuple[str, dict] | None = None
    self.standing = False
    self._button: tuple[object, tuple[float, float]] | None = None
    self.blocked, self.alert_text = False, ''
    self._asked = ''         # the page the shown or awaited settings answer is for
    self._regions: list[tuple[float, float, float, float, tuple]] = []
    self._past: list[tuple[float, list]] = []  # earlier layouts of the touch areas, with the time each ended
    self._press: tuple[float, float, tuple | None, int] | None = None
    self._dragged = False
    self._rows = self._visible = 0
    self._chosen = places.chosen
    self._used = 0.0
    self.allowed = lambda: self.open

  # State

  def show(self) -> None:
    self.open, self.tab, self.text, self.scroll = True, 'places', '', 0
    self.notice, self.question, self.page, self.trail = '', None, None, []
    self._chosen, self._used = self.places.chosen, self.places.clock()
    self.places.new_search()

  def close_menu(self) -> None:
    self.open = False
    self.cancel()
    self.text, self.question = '', None

  def update(self, document, standing: bool, alert, warning: bool = False) -> None:
    """Before each frame. alert: the one openpilot shows, or None. warning: the blind-spot camera or a radar alert is on the road view."""
    self.document = document
    self.blocked = alert is not None and (not standing or alert.critical or alert.size == 'full')
    self.alert_text = '' if alert is None else ' '.join(part for part in (alert.text1, alert.text2) if part)
    closes, self.blocked = self.blocked, self.blocked or warning and not standing
    if not self.open:
      self.standing = standing
      return
    if closes and (standing or self.tab != 'typing'):
      self.close_menu()
      return
    if self.blocked:
      self.cancel()
    if standing or self.blocked or self._press is not None:
      self._used = self.places.clock()
    elif self.places.clock() - self._used > (LEFT_TYPING_S if self.tab == 'typing' else LEFT_OPEN_S):
      self.close_menu()
      return
    if standing != self.standing:
      self.cancel()
      self.standing = standing
      if not standing and self.tab == 'settings':
        self._go('places')
    self.places.update()
    if self.places.chosen != self._chosen:
      self.close_menu()
      return
    if self.link is not None and (reply := self.link.answer()) is not None and self.tab == 'settings':
      self._settings_reply(reply)

  def _go(self, tab: str) -> None:
    self.tab, self.scroll, self.notice, self.question = tab, 0, '', None
    if tab == 'typing':
      self.text = ''
      self.places.new_search()
    elif tab == 'settings':
      self.trail = []
      self._ask_page('root')

  def _ask_page(self, page: str) -> None:
    self.page, self._asked, self.notice = None, page, ''
    if self.link is None or not self.link.ask({'op': 'page', 'page': page, 'viewport': [self.width, self.height]}):
      self.notice = 'Settings are not available right now'

  def _settings_reply(self, reply: dict) -> None:
    self.cancel()  # rows can have moved under the finger
    if 'question' in reply and self.question is not None:
      self.question = (str(reply['question']), self.question[1])
      return
    self.question = None
    if 'rows' in reply:
      self.page = reply
    self.notice = str(reply.get('error') or reply.get('notice') or '')

  def _change(self, request: dict) -> None:
    if self.link is None or self.link.waiting or not self.standing or self.page is None:
      return
    request = {'op': 'change', 'viewport': [self.width, self.height], 'page': self.page['page'], **request}
    self.question = ('', request)  # shown only when the comma answers with a question
    if not self.link.ask(request):
      self.question, self.notice = None, 'Settings are not available right now'

  # Touch

  def cancel(self) -> None:
    self._press, self._dragged = None, False

  def _aimed_elsewhere(self, x: float, y: float) -> bool:
    now = self.places.clock()
    return any(now - ended < UNSEEN_S and self._hit(x, y, regions) != self._hit(x, y) for ended, regions in self._past)

  def _hit(self, x: float, y: float, regions=None) -> tuple | None:
    for left, top, width, height, action in reversed(self._regions if regions is None else regions):
      if left <= x < left + width and top <= y < top + height:
        return action
    return None

  def button_bounds(self, layout) -> tuple[float, float]:
    """The nearest free place beside the exit symbol, then above or below it. Found again only for a new layout."""
    if self._button is None or self._button[0] is not layout:
      self._button = (layout, button_place(layout, self.width, self.height))
    return self._button[1]

  def touch(self, kind: str, x: float, y: float) -> bool:
    """True: the menu or its button owns this touch."""
    if kind == 'cancel':
      claimed = self._press is not None
      self.cancel()
      return claimed
    self._used = self.places.clock()
    if kind == 'down':
      if self._aimed_elsewhere(x, y):
        self._press, self._dragged = (x, y, ('nothing',), self.scroll), False  # it can scroll, not choose
        return True
      action = self._hit(x, y)
      self._press, self._dragged = ((x, y, action, self.scroll), False) if action is not None else (None, False)
      return self._press is not None
    if self._press is None:
      return False
    px, py, action, scroll = self._press
    if max(abs(x - px), abs(y - py)) > SLOP:
      self._dragged = True
    if self._dragged and self.open and action is not None and action[0] in ('place', 'setting', 'nothing'):
      self._scroll_to(scroll + round((py - y) / (ROW + GAP)))
    if kind == 'up':
      dragged = self._dragged
      self.cancel()
      if not dragged and action is not None and self._hit(x, y) == action:
        self._activate(action)
    return True

  def _scroll_to(self, scroll: int) -> None:
    self.scroll = max(0, min(scroll, self._rows - self._visible))

  def _activate(self, action: tuple) -> None:
    name = action[0]
    if name == 'open':
      self.show()
    elif name == 'close':
      self.close_menu()
    elif name == 'tab':
      self._go(action[1])
    elif name == 'page':
      self._scroll_to(self.scroll + action[1] * max(1, self._visible - 1))
    elif name == 'key':
      self._key(action[1])
    elif name == 'end':
      self.places.end(self.allowed)
    elif name == 'place':
      self._choose_place(action[1])
    elif name == 'back':
      page, scroll = self.trail.pop() if self.trail else ('root', 0)
      self._ask_page(page)
      self.scroll = scroll
    elif name == 'setting':
      self._setting(action[1], action[2])
    elif name == 'answer':
      question, self.question = self.question, None
      if action[1] and question is not None:
        self._change({**question[1], 'confirmed': True})

  def _choose_place(self, identity: str) -> None:
    row = next((row for row in self._place_rows() if row['id'] == identity), None)
    if row is None or self.places.busy and self.places.saving:
      return
    self.places.choose(row, self.allowed)

  def _key(self, key: str) -> None:
    if key == 'search':
      self.places.search(self.text)
      return
    if key == 'delete':
      self.text = self.text[:-1]
    elif key == 'clear':
      self.text = ''
    elif len(self.text) < MAX_QUERY:
      self.text = (self.text + key).lstrip()
    self.scroll = 0
    self.places.typed(self.text)

  def _setting(self, key: str, direction: int) -> None:
    row = next((row for row in (self.page or {}).get('rows', []) if (row['key'], row.get('page', '')) == key), None)
    if row is None:
      return
    if not row.get('available'):
      self.notice = row['reason'] or 'Not available right now'
    elif row['kind'] == 'page':
      self.trail.append((self.page['page'], self.scroll))
      self.scroll = 0
      self._ask_page(row['page'])
    else:
      self._change({'key': row['key'], 'seen': row['value'], 'direction': direction})

  # Drawing

  def _color(self, *rgba):
    return self.rl.Color(*rgba)

  def _box(self, x, y, width, height, action=None, *, fill=(40, 30, 62, 255), border=None):
    rl = self.rl
    held = self._press is not None and not self._dragged and action is not None and self._press[2] == action
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), min(.3, 24 / min(width, height)), 8, self._color(*((92, 66, 140, 255) if held else fill)))
    if border is not None:
      rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x, y, width, height), min(.3, 24 / min(width, height)), 8, 3, self._color(*border))
    if action is not None:
      self._regions.append((x, y, width, height, action))

  def _fit(self, text, role, size, width) -> str:
    text = str(text)
    if self.fonts.measure(text, role, size).width <= width:
      return text
    low, high = 0, len(text)
    while low < high:
      middle = (low + high + 1) // 2
      if self.fonts.measure(text[:middle].rstrip() + '…', role, size).width <= width:
        low = middle
      else:
        high = middle - 1
    return text[:low].rstrip() + '…'

  def _text(self, text, size, x, y, width, *, bold=False, color=(240, 232, 255, 255), align='left'):
    """One line, its middle at y, cut to the width."""
    role = self.role.BOLD if bold else self.role.MEDIUM
    text = self._fit(text, role, size, width)
    measured = self.fonts.measure(text, role, size)
    left = x if align == 'left' else x + (width - measured.width) / 2 if align == 'center' else x + width - measured.width
    self.fonts.draw(text, role, size, left, y - measured.height / 2, self._color(*color))

  def _label(self, text, x, y, width, height, action, *, size=44, fill=(40, 30, 62, 255), color=(240, 232, 255, 255)):
    self._box(x, y, width, height, action, fill=fill)
    self._text(text, size, x + 12, y + height / 2, width - 24, bold=True, color=color, align='center')

  def draw(self, layout) -> None:
    before, self._regions = self._regions, []
    self._draw(layout)
    if self._regions != before:
      now = self.places.clock()
      self._past = [past for past in self._past if now - past[0] < UNSEEN_S] + [(now, before)]

  def _draw(self, layout) -> None:
    if not self.open:
      if not self.blocked:
        self._draw_button(*self.button_bounds(layout))
      return
    if self.blocked:
      return
    rl = self.rl
    typing = not self.standing and self.tab == 'typing'
    width = self.width - 2 * MARGIN if self.standing or typing else min(MOVING_WIDTH, self.width - 2 * MARGIN)
    x, y = MARGIN, MARGIN if self.standing else TYPING_TOP if typing else MOVING_TOP
    height = self.height - MARGIN - y
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), .03, 12, self._color(15, 13, 23, 255))
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x, y, width, height), .03, 12, 3, self._color(188, 132, 255, 255))
    self._regions.append((x, y, width, height, ('nothing',)))
    inner, inner_width = x + 24, width - 48
    if typing:
      self._draw_typing(inner, y + 16, inner_width, y + height - 20)
      return
    self._draw_header(inner, y + 16, inner_width)
    top = y + HEADER + 8
    if self.alert_text:
      height -= 70
      self._text(self.alert_text, 42, inner, y + height + 28, inner_width, bold=True, color=(255, 205, 120, 255), align='center')
    if self.tab == 'typing':
      self._draw_typing(inner, top, inner_width, y + height - 20)
    elif self.tab == 'settings':
      self._draw_settings(inner, top, inner_width, y + height - 20)
    else:
      self._draw_places(inner, top, inner_width, y + height - 20)

  def _draw_button(self, x, y) -> None:
    width, height = BUTTON
    self._box(x, y, width, height, ('open',), fill=(15, 13, 23, 166), border=(199, 174, 247, 200))
    rl, color = self.rl, self._color(199, 174, 247, 230)
    for line in (30, 48, 66):
      rl.draw_line_ex(rl.Vector2(x + 24, y + line), rl.Vector2(x + 72, y + line), 6, color)

  def _draw_header(self, x, y, width) -> None:
    height = HEADER - 24
    chosen, plain = (112, 72, 182, 255), (40, 30, 62, 255)
    if self.standing:
      self._label('Go to', x, y, 300, height, ('tab', 'places'), fill=chosen if self.tab != 'settings' else plain)
      self._label('Settings', x + 320, y, 300, height, ('tab', 'settings'), fill=chosen if self.tab == 'settings' else plain)
    else:
      self._text('Go to', 56, x + 8, y + height / 2, 300, bold=True)
    status = 'Working…' if self.places.busy or self.link is not None and self.link.waiting else self.places.message if self.tab != 'settings' else self.notice
    left = x + (660 if self.standing else 200)
    self._text(status, 38, left, y + height / 2, x + width - 170 - left, color=(255, 205, 120, 255), align='right')
    self._label('Close', x + width - 150, y, 150, height, ('close',), size=40)

  def _place_rows(self) -> list[dict]:
    if self.tab == 'typing':
      return self.places.results
    document = self.document
    if document is None:
      return []
    rows = sorted((dict(row, tag={'home': 'Home', 'work': 'Work'}.get(row.get('label'), 'Saved')) for row in document['favorites']),
                  key=lambda row: ('Home', 'Work', 'Saved').index(row['tag']))
    known = {row['id'] for row in rows}
    return rows + [dict(row, tag='Recent') for row in document['recents'] if row['id'] not in known]

  def _window(self, count: int, top: float, bottom: float, x: float, width: float, row_height: float = ROW):
    """The visible rows' indexes with their y; draws the page arrows when there are more."""
    self._visible = max(1, int((bottom - top + GAP) // (row_height + GAP)))
    self._rows = count
    self._scroll_to(self.scroll)
    if count > self._visible:
      half = (bottom - top - GAP) / 2
      for direction, offset, more in ((-1, 0, self.scroll > 0), (1, half + GAP, self.scroll + self._visible < count)):
        left, up = x + width - 100, top + offset
        self._box(left, up, 100, half, ('page', direction) if more else ('nothing',), fill=(40, 30, 62, 255) if more else (24, 20, 36, 255))
        middle, tip = up + half / 2, 18 * direction
        color = self._color(240, 232, 255, 255 if more else 60)
        for side in (-26, 26):
          self.rl.draw_line_ex(self.rl.Vector2(left + 50 + side, middle - tip / 2), self.rl.Vector2(left + 50, middle + tip / 2), 7, color)
      width -= 112
    return [(index, top + (index - self.scroll) * (row_height + GAP)) for index in range(self.scroll, min(count, self.scroll + self._visible))], width

  def _draw_place_list(self, rows, x, top, width, bottom, row_height=ROW) -> None:
    window, width = self._window(len(rows), top, bottom, x, width, row_height)
    for index, y in window:
      row = rows[index]
      self._box(x, y, width, row_height, ('place', row['id']))
      left = x + 24
      if tag := row.get('tag'):
        self._text(tag, 36, left, y + row_height / 2, 130, color=(199, 174, 247, 255))
        left += 150
      room = x + width - 20 - left
      detail = row.get('description') or row.get('address') or ''
      if detail and row_height < 100:  # one line: the name, then the address
        name = self._fit(row['name'], self.role.BOLD, 42, room * .6)
        used = self.fonts.measure(name, self.role.BOLD, 42).width + 24
        self._text(name, 42, left, y + row_height / 2, room * .6, bold=True)
        self._text(detail, 34, left + used, y + row_height / 2, room - used, color=(190, 178, 214, 255))
        continue
      self._text(row['name'], 46, left, y + row_height * (.32 if detail else .5), room, bold=True)
      if detail:
        self._text(detail, 34, left, y + row_height * .73, room, color=(190, 178, 214, 255))

  def _draw_places(self, x, top, width, bottom) -> None:
    document = self.document
    if document is None or not (document['enabled'] and document['token']):
      self._text('Navigation could not be read' if document is None else NOT_SET_UP, 46, x, top + 80, width, align='center')
      return
    self._label('Type an address or place' if self.standing else 'Type an address', x, top, width, ROW, ('tab', 'typing'), size=48, fill=(68, 48, 108, 255))
    top += ROW + GAP
    if document['destination'] is not None:
      self._label(f"End navigation to {document['destination']['name']}", x, top, width, ROW, ('end',), size=42, fill=(110, 40, 58, 255))
      top += ROW + GAP
    rows = self._place_rows()
    if not rows:
      self._text('Saved and recent places will show here', 42, x, top + 80, width, color=(190, 178, 214, 255), align='center')
      return
    self._draw_place_list(rows, x, top, width, bottom)

  def _draw_typing(self, x, top, width, bottom) -> None:
    field = 100
    self._box(x, top, width - 340, field, fill=(24, 20, 36, 255), border=(188, 132, 255, 255))
    room, status = width - 390, '' if self.standing else 'Working…' if self.places.busy else self.places.message
    if status:  # moving, there is no header to show it
      room -= 560
      self._text(status, 36, x + 24 + room, top + field / 2, 540, color=(255, 205, 120, 255), align='right')
    if self.text:
      size, role, shown = 52, self.role.MEDIUM, self.text  # a long text shows its end
      while shown and self.fonts.measure(shown + '|', role, size).width > room:
        shown = shown[1:]
      self._text(shown + '|', size, x + 24, top + field / 2, room + 10)
    else:
      self._text('Address or place', 48, x + 24, top + field / 2, room, color=(150, 138, 176, 255))
    self._label('Clear', x + width - 324, top, 150, field, ('key', 'clear'), size=40)
    self._label('Back', x + width - 150, top, 150, field, ('tab', 'places'), size=40)
    key_height = KEY_HEIGHT if self.standing else MOVING_KEY_HEIGHT
    keys = bottom - KEYBOARD_ROWS * (key_height + GAP) + GAP
    rows = self.places.results
    self._draw_place_list(rows, x, top + field + GAP, width, keys - GAP, 100 if self.standing else 75)
    key_width = (width - 9 * GAP) / 10
    for line, letters in enumerate(KEYS):
      y = keys + line * (key_height + GAP)
      for column, letter in enumerate(letters):
        self._label(letter.upper(), x + column * (key_width + GAP), y, key_width, key_height, ('key', letter), size=50)
    y = keys + 4 * (key_height + GAP)
    side = 2 * key_width + GAP
    self._label('Delete', x, y, side, key_height, ('key', 'delete'))
    self._label('Space', x + side + GAP, y, width - 2 * (side + GAP), key_height, ('key', ' '))
    self._label('Search', x + width - side, y, side, key_height, ('key', 'search'), fill=(112, 72, 182, 255))

  def _draw_settings(self, x, top, width, bottom) -> None:
    if self.question is not None and self.question[0]:
      self._draw_question(x, top, width, bottom)
      return
    page = self.page
    if page is None:
      return
    if page['page'] != 'root':
      self._label('Back', x, top, 200, 84, ('back',), size=40)
      self._text(page['title'], 50, x + 230, top + 42, width - 240, bold=True)
      top += 84 + GAP
    rows = page['rows']
    if not rows:
      self._text('Nothing here for this car', 42, x, top + 80, width, color=(190, 178, 214, 255), align='center')
    window, width = self._window(len(rows), top, bottom, x, width)
    for index, y in window:
      self._draw_setting(rows[index], x, y, width)

  def _draw_setting(self, row, x, y, width) -> None:
    if row['kind'] == 'heading':
      self._text(row['label'], 42, x + 8, y + ROW * .6, width, bold=True, color=(199, 174, 247, 255))
      return
    key, available = (row['key'], row.get('page', '')), bool(row.get('available'))
    ink = (240, 232, 255, 255) if available else (150, 138, 176, 255)
    kind = row['kind']
    self._box(x, y, width, ROW, ('nothing',) if kind == 'number' and available or kind == 'text' and not row['key'] else ('setting', key, 1),
              fill=(40, 30, 62, 255) if available else (24, 20, 36, 255))
    side = min(520, width * .36)
    value_x = x + width - side - 20
    reason = row['reason']
    if kind == 'page':  # what the page is about goes under its name
      reason, room = reason or row['text'], width - 110
    else:
      room = value_x - x - 44
    self._text(row['label'], 44, x + 24, y + ROW * (.32 if reason else .5), room, bold=True, color=ink)
    if reason:
      self._text(reason, 32, x + 24, y + ROW * .74, room, color=(170, 158, 196, 255))
    middle = y + ROW / 2
    if kind == 'number' and available:
      for direction, left, sign in ((-1, value_x, '−'), (1, value_x + side - 110, '+')):
        self._label(sign, left, y + 12, 110, ROW - 24, ('setting', key, direction), size=60, fill=(92, 66, 140, 255))
      self._text(row['text'], 44, value_x + 120, middle, side - 240, bold=True, align='center')
    elif kind == 'switch':
      on = row['on']
      rl, left = self.rl, value_x + side - 140
      rl.draw_rectangle_rounded(rl.Rectangle(left, middle - 34, 130, 68), 1, 12, self._color(*((112, 72, 182) if on else (70, 64, 84)), 255 if available else 110))
      rl.draw_circle(int(left + (96 if on else 34)), int(middle), 27, self._color(255, 255, 255, 255 if available else 110))
    else:
      self._text('›' if kind == 'page' else row['text'], 42, value_x, middle, side, color=ink, align='right')

  def _draw_question(self, x, top, width, bottom) -> None:
    line, y = '', top + 80
    lines = []
    for word in self.question[0].split():
      if line and self.fonts.measure(line + ' ' + word, self.role.MEDIUM, 46).width > width - 80:
        lines.append(line)
        line = ''
      line = (line + ' ' + word).strip()
    for text in (*lines, line)[:10]:
      self._text(text, 46, x + 40, y, width - 80)
      y += 62
    self._label('Cancel', x + 40, bottom - 140, 400, 120, ('answer', False))
    self._label('Save change', x + width - 440, bottom - 140, 400, 120, ('answer', True), fill=(112, 72, 182, 255))

  def close(self) -> None:
    self.places.close()
    if self.link is not None:
      self.link.close()
