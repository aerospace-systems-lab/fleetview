# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Optional details about vehicles, looked up by system ID, from a small JSON file (fleet_meta.json next to
fleetview.py, or wherever FLEETVIEW_META points). See fleet_meta.example.json. All of it is optional:

    {
      "groups":   {"Survey": {"colour": "#2e7dd7"}, "Relay": {"colour": "orange"}},
      "vehicles": {"1": {"name": "Hex A", "group": "Survey", "type": "copter"},
                   "10-19": {"group": "Relay"}},
      "hide":     [254, 255, "240-250"]
    }

A vehicle entry may give name, group, colour, notes (free text, shown when hovering over its SYSID on the
board) and type (what it should be: copter, plane, vtol, rover, boat,
sub, gcs or other; the board flags a vehicle heard as something else). An entry for one ID adds to, and wins
over, a range that covers it. Colour: the vehicle's own, else its group's, else one from a fixed pattern by ID
(as when there is no file). Hidden IDs are left off the board and map unless "Show hidden" is pressed.
Keys starting with "_" are ignored, for notes. The file is read again whenever it changes.
"""
import json
import os

from PIL import ImageColor

# A vehicle's colour when nothing says otherwise: by system ID, 1 is the first. Dark enough for a white number
# on its map pin; no red (the goto pins) or grey (dormant vehicles).
PALETTE = ['#1f5fbf', '#d9730d', '#2e8b3a', '#7b3fbf', '#138a8a', '#8c5a2b', '#c2338a', '#2f3e9e',
           '#6b7d1a', '#4a6070']
TYPES = ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub', 'gcs', 'other')
SAME_KIND = [{'plane', 'vtol'}, {'rover', 'boat'}]   # as ArduFleet: a quadplane can call itself a plane
ENTRY_KEYS = {'name', 'group', 'colour', 'color', 'type', 'notes'}


def same_kind(a, b):
    return a == b or any(a in s and b in s for s in SAME_KIND)


def palette_colour(sysid):
    return PALETTE[(sysid - 1) % len(PALETTE)]


def hex_colour(value):
    """Any CSS colour name or #rgb / #rrggbb, as #rrggbb. ValueError if it isn't one."""
    r, g, b = ImageColor.getrgb(str(value))[:3]
    return f'#{r:02x}{g:02x}{b:02x}'


def parse_ids(key):
    """'12' or 12 -> range(12, 13); '10-19' -> range(10, 20). ValueError if neither, or outside 1-255."""
    text = str(key).strip()
    lo, _, hi = text.partition('-')
    try:
        lo, hi = int(lo), int(hi or lo)
    except ValueError:
        lo = hi = 0
    if not 1 <= lo <= hi <= 255:
        raise ValueError(f'{text!r} is not a system ID (1-255) or range of them')
    return range(lo, hi + 1)


class FleetMeta:
    def __init__(self, path):
        self.path = path
        self._stamp = None              # (mtime, size) of the file last read, None if there was none
        self.loaded = False             # a file was read
        self.groups = {}                # name -> {'colour': '#rrggbb' or None}, in the file's order
        self.vehicles = {}              # sysid -> {'name', 'group', 'colour', 'type', 'notes'} (only those given)
        self.hidden = set()
        self.refresh(first=True)

    # --- reading -------------------------------------------------------------------------------
    def refresh(self, first=False):
        """Read the file again if it has changed (cheap when it hasn't). A bad file keeps the last good one."""
        try:
            st = os.stat(self.path)
            stamp = (st.st_mtime, st.st_size)
        except OSError:
            stamp = None
        if stamp == self._stamp and not first:
            return
        self._stamp = stamp
        if stamp is None:
            if self.loaded:
                print(f'Fleet details: {self.path} is gone; back to colours by ID', flush=True)
            self.loaded, self.groups, self.vehicles, self.hidden = False, {}, {}, set()
            return
        try:
            with open(self.path, encoding='utf-8') as f:
                data = json.load(f)
            groups, vehicles, hidden, problems = self._parse(data)
        except (OSError, ValueError) as e:
            print(f'Fleet details: could not read {self.path} ({e}); '
                  + ('keeping the last good version' if self.loaded else 'carrying on without it'), flush=True)
            return
        self.loaded, self.groups, self.vehicles, self.hidden = True, groups, vehicles, hidden
        for p in problems:
            print(f'Fleet details: {p}', flush=True)
        print(f"Fleet details {'from' if first else 'read again from'} {self.path}: {len(groups)} groups, "
              f"{len(vehicles)} vehicles, {len(hidden)} IDs hidden", flush=True)

    @staticmethod
    def _parse(data):
        if not isinstance(data, dict):
            raise ValueError('the file should hold one JSON object, {...}')
        problems = [f'"{k}" is not used (groups, vehicles and hide are)' for k in data
                    if not k.startswith('_') and k not in ('groups', 'vehicles', 'hide')]

        groups = {}
        for name, g in (data.get('groups') or {}).items():
            if name.startswith('_'):
                continue
            g = g if isinstance(g, dict) else {}
            colour = g.get('colour', g.get('color'))
            try:
                colour = hex_colour(colour) if colour is not None else None
            except ValueError:
                problems.append(f'group "{name}": "{colour}" is not a colour')
                colour = None
            groups[name] = {'colour': colour}

        # Ranges first, widest first, so a narrower range or a single ID adds to them and wins
        entries = []
        for key, e in (data.get('vehicles') or {}).items():
            if str(key).startswith('_'):
                continue
            try:
                ids = parse_ids(key)
            except ValueError as err:
                problems.append(f'vehicles: {err}')
                continue
            if not isinstance(e, dict):
                problems.append(f'vehicles "{key}": should be {{"name": ..., "group": ...}}')
                continue
            entries.append((ids, key, e))
        vehicles = {}
        for ids, key, e in sorted(entries, key=lambda t: -len(t[0])):
            fields = {}
            for k, v in e.items():
                if k.startswith('_'):
                    continue
                if k not in ENTRY_KEYS:
                    problems.append(f'vehicles "{key}": "{k}" is not used (name, group, colour, type, notes are)')
                elif k in ('colour', 'color'):
                    try:
                        fields['colour'] = hex_colour(v)
                    except ValueError:
                        problems.append(f'vehicles "{key}": "{v}" is not a colour')
                elif k == 'type':
                    if str(v).lower() in TYPES:
                        fields['type'] = str(v).lower()
                    else:
                        problems.append(f'vehicles "{key}": type "{v}" is not one of {", ".join(TYPES)}')
                else:
                    fields[k] = str(v)
            if 'group' in fields and fields['group'] not in groups:
                groups[fields['group']] = {'colour': None}      # a group only named here: after the listed ones
            for sysid in ids:
                vehicles.setdefault(sysid, {}).update(fields)

        hidden = set()
        hide = data.get('hide') or []
        for key in (hide if isinstance(hide, list) else [hide]):
            try:
                hidden.update(parse_ids(key))
            except ValueError as err:
                problems.append(f'hide: {err}')
        return groups, vehicles, hidden, problems

    # --- looking up ----------------------------------------------------------------------------
    @property
    def grouped(self):
        """Whether the file sorts vehicles into groups"""
        return bool(self.groups)

    def name(self, sysid):
        return self.vehicles.get(sysid, {}).get('name')

    def notes(self, sysid):
        return self.vehicles.get(sysid, {}).get('notes')

    def group(self, sysid):
        return self.vehicles.get(sysid, {}).get('group')

    def colour(self, sysid):
        v = self.vehicles.get(sysid, {})
        return v.get('colour') or self.groups.get(v.get('group'), {}).get('colour') or palette_colour(sysid)

    def is_hidden(self, sysid):
        return sysid in self.hidden

    def wrong_type(self, sysid, kind):
        """A line saying how it differs from the type the file expects, or None"""
        want = self.vehicles.get(sysid, {}).get('type')
        if want is None or kind is None or same_kind(want, kind):
            return None
        return f'fleet_meta.json says SYSID {sysid} is a {want}, but it says it is a {kind}'
