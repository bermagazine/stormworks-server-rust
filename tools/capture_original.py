#!/usr/bin/env python3
"""Record what the ORIGINAL Stormworks server sends to a joining client.

Starts the original dedicated server from the game folder with its own
settings directory, joins it the way the game does (Steam auth ticket, the
game's connection protocol, handshake, "loaded", "waiting to spawn"), and
writes every buffer the server sends to a JSON-lines file. No debugger, no
patching: the script simply plays the client and keeps what it receives.

Why: before a client may spawn, the server has to send it the whole world.
A recording of the original's stream is the ground truth for porting that,
and can be replayed by the Rust server in the meantime.

Requirements: Windows, the game installed (v1.15.33; another version is named
with --version), Steam running and
logged in with an account that owns the game.

What it does on your machine and account, so there are no surprises:
  * runs  <game>/server64_orig.exe  (or --server-exe) in a console window,
    with  +server_dir <settings dir>  so your own server config and saves
    under %APPDATA% are not touched. The server registers with Steam like
    any dedicated server; a whitelist keeps everybody but you out;
  * loads the game's steam_api64.dll and logs in through the running Steam
    client as you, exactly as launching the game would: Steam shows you as
    playing Stormworks while the script runs. No password is involved;
  * stops the server it started and cancels the auth ticket when done.

The recording contains your Steam name and auth ticket (in the handshake the
script sends). Tickets are cancelled at the end, but do not publish the file.

Record format, one JSON object per line:
  n, t (seconds since start), dir ("s2c"/"c2s"), ch (channel), len, hex

--scenario and --batch go by the event numbers of v1.15.26 and v1.15.27; a
plain recording of the world does not depend on them.

With --scenario (or --batch) the script makes the original spawn vehicle
files of the game one after another and drive them the way a player would
(sit down, turn the key, hold keys), and writes next to the recording a
sidecar <recording>.scenarios.json with what it did at which server tick.
tools/extract_trajectory.py turns recording + sidecar into trajectory files
for the comparison test (reference/notes/ground_truth.md).
"""

import argparse
import ctypes as C
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

APP_ID = "573090"
VERSION = b"v1.15.33"

CONTROL_CHANNEL = 15
DATA_CHANNELS = range(8)
CONNECT, ACCEPT, DISCONNECT, KEEPALIVE = 0, 1, 2, 3
SEND_RELIABLE, SEND_RELIABLE_NO_NAGLE = 8, 9
MAX_FRAGMENT = 523264
K_ERESULT_OK = 1

REQUEST_UPDATE_VOICE_STATE = 4
REQUEST_USE_VEHICLE_BUTTON = 10
REQUEST_ATTACH_TO_SEAT = 12
REQUEST_DETACH_FROM_SEAT = 13
REQUEST_GET_VEHICLE_DATA = 27
REQUEST_CLEAR_ALL_VEHICLES = 33
REQUEST_FAST_TRAVEL = 34
REQUEST_DEBUG_SPAWN_VEHICLE = 35
REQUEST_UPDATE_TILE_STATE = 40
REQUEST_GET_VEHICLE_STATE = 41
REQUEST_NOTIFY_WAITING_TO_SPAWN = 46
REQUEST_SET_AUTHORITATIVE_TRANSFORM = 47
REQUEST_SET_INPUT_BUTTONS = 100
REQUEST_SET_WEATHER_PARAMETERS = 42
REQUEST_SET_WEATHER_STEPPING = 44
REQUEST_SPAWN_PROJECTILE = 94
REQUEST_SPAWN_GRENADE = 95

EVENT_ADD_VEHICLE = 43
EVENT_REMOVE_VEHICLE = 44
EVENT_DELTA_VEHICLE_STATE = 46
EVENT_VEHICLE_CONTACT = 52
EVENT_VEHICLE_DAMAGE = 53
EVENT_OCEAN_WAVES = 139
EVENT_INIT_TILE = 68
EVENT_SET_VEHICLE_BODY_MOTION_STATE = 129


def vehicles_added(buffer):
    """Ids of the vehicles a single-update packet adds ({1, 8, tick, delta, n, events}).

    Reads as far as the events are add_object (77: u32 id, blob), add_vehicle
    (43: 40 bytes of transform, two strings, 24 bytes, three u32 of which the
    second is the vehicle's id, six flags) and set_currency (98: 8 bytes),
    which is how the original announces what stands on newly loaded tiles.
    """
    ids = []
    if len(buffer) < 20 or struct.unpack_from("<II", buffer, 0) != (1, 8):
        return ids
    count = struct.unpack_from("<I", buffer, 16)[0]
    pos = 20
    try:
        for _ in range(count):
            event_type = struct.unpack_from("<I", buffer, pos)[0]
            pos += 4
            if event_type == 77:
                pos += 8 + struct.unpack_from("<I", buffer, pos + 4)[0]
            elif event_type == 98:
                pos += 8
            elif event_type == 43:
                pos += 40
                for _ in range(2):
                    length = struct.unpack_from("<H", buffer, pos)[0]
                    pos += 2 + (length if 1 <= length <= 0x2000 else 0)
                pos += 24
                ids.append(struct.unpack_from("<I", buffer, pos + 4)[0])
                pos += 12 + 6
            else:
                break
    except struct.error:
        pass
    return ids


def spawn_position(world):
    """Where the server put our character: read from the first spawn_player of
    the packet that answers "loaded" ({3, 9, t, t, 8, tick, delta, n, events}).

    The character blob is a fixed run of fields up to the name (580 bytes when
    the mission path is empty, as it is for a new character); 18 more bytes
    after the name comes the 4x4 f64 transform, translation in its last row.
    """
    pos = 32
    for _ in range(4):  # set_currency comes first; the player follows it
        event_type = struct.unpack_from("<I", world, pos)[0]
        if event_type == 98:
            pos += 12
        elif event_type == 6:
            blob_len = struct.unpack_from("<I", world, pos + 10)[0]
            blob = world[pos + 14:pos + 14 + blob_len]
            if blob[43:45] != b"\0\0":
                return None
            name_len = struct.unpack_from("<H", blob, 580)[0]
            return struct.unpack_from("<3d", blob, 582 + name_len + 18 + 96)
        else:
            return None
    return None


def player_character(world, peer_id):
    """Object id of the character of `peer_id`, from the spawn_player events
    (6: u16 peer, u32 object id, blob) at the head of the "loaded" answer;
    None when it is not there."""
    pos = 32
    try:
        for _ in range(8):
            event_type = struct.unpack_from("<I", world, pos)[0]
            if event_type == 98:
                pos += 12
            elif event_type == 6:
                peer, object_id, blob_len = struct.unpack_from("<HII", world, pos + 4)
                if peer == peer_id:
                    return object_id
                pos += 14 + blob_len
            else:
                return None
    except struct.error:
        pass
    return None


def update_tick(buffer):
    """Server tick of a single-update packet ({1, 8, tick, ...}), else None."""
    if len(buffer) >= 12 and struct.unpack_from("<II", buffer, 0) == (1, 8):
        return struct.unpack_from("<I", buffer, 8)[0]
    return None


def _finite(values, limit):
    return all(math.isfinite(v) and abs(v) < limit for v in values)


def motion_events(buffer, tick=None):
    """Every set_vehicle_body_motion_state (event 129) in a server packet, as
    (vehicle id, due tick, [element, ...]); an element is (kind, (qx, qy, qz,
    qw), (x, y, z)) for kinds 1 (absolute) and 2 (relative), (0, None, None)
    for an unchanged one.

    The events of a pool carry no length, so a pool can be split only by one
    who knows every event type; this looks for the event's own shape
    instead: type 129, a vehicle id, a due tick a few ticks after the
    packet's own tick (`tick`, read from the packet when not given; up to
    720 ticks for a vehicle far from the player), a count,
    and elements of kinds 0 / 1 / 2 with finite positions and rotations of
    unit length. Nothing else in a recording has been seen to look like it.
    """
    if tick is None:
        tick = update_tick(buffer)
    out = []
    marker = struct.pack("<I", EVENT_SET_VEHICLE_BODY_MOTION_STATE)
    at = buffer.find(marker, 4)
    while at >= 0:
        found = _motion_at(buffer, at + 4, tick)
        if found is None:
            at = buffer.find(marker, at + 1)
            continue
        event, end = found
        out.append(event)
        at = buffer.find(marker, end)
    return out


def _motion_at(buffer, pos, tick):
    try:
        vehicle_id, due_tick, count = struct.unpack_from("<IIH", buffer, pos)
    except struct.error:
        return None
    if not 1 <= vehicle_id < 1000000 or not 1 <= count <= 256:
        return None
    # The original sends a body every `5 + (distance - 100) / 10` ticks
    # beyond 100 m from the player, at most 720 (s2c_stream_events.md 1.4).
    if tick is not None and not 0 <= due_tick - tick <= 720:
        return None
    pos += 10
    elements = []
    try:
        for _ in range(count):
            kind = buffer[pos]
            pos += 1
            if kind == 0:
                elements.append((0, None, None))
                continue
            if kind not in (1, 2):
                return None
            rotation = struct.unpack_from("<4f", buffer, pos)
            pos += 16
            if kind == 1:
                position = struct.unpack_from("<3d", buffer, pos)
                pos += 24
            else:
                position = struct.unpack_from("<3f", buffer, pos)
                pos += 12
            norm = math.sqrt(sum(v * v for v in rotation)) if _finite(rotation, 10.0) else 0.0
            if not _finite(position, 1.0e7) or not 0.95 < norm < 1.05:
                return None
            elements.append((kind, rotation, position))
    except (IndexError, struct.error):
        return None
    if all(kind == 0 for kind, _, _ in elements):
        return None  # the original always sends the reference body
    return (vehicle_id, due_tick, elements), pos


def added_vehicles(buffer):
    """Every add_vehicle (event 43) in a server packet, found by its shape as
    motion_events() finds event 129: (vehicle id, group id, (x, y, z)).

    Layout (sw-proto `AddVehicle`): 3 f64 place, 4 f32 rotation, str edit
    grid id, str tooltip, 3 f64 edit grid place, u32 group, u32 vehicle,
    u32 map code (0..2), six bools. Unlike vehicles_added() this does not
    need the events before it to be of known types.
    """
    out = []
    marker = struct.pack("<I", EVENT_ADD_VEHICLE)
    at = buffer.find(marker)
    while at >= 0:
        try:
            pos = at + 4
            place = struct.unpack_from("<3d", buffer, pos)
            rotation = struct.unpack_from("<4f", buffer, pos + 24)
            pos += 40
            for _ in range(2):
                length = struct.unpack_from("<H", buffer, pos)[0]
                if length > 0x2000:
                    raise struct.error
                pos += 2 + length
            grid = struct.unpack_from("<3d", buffer, pos)
            group, vehicle_id, map_code = struct.unpack_from("<III", buffer, pos + 24)
            flags = buffer[pos + 36:pos + 42]
            norm = math.sqrt(sum(v * v for v in rotation)) if _finite(rotation, 10.0) else 0.0
            if (_finite(place, 1.0e7) and _finite(grid, 1.0e7) and 0.95 < norm < 1.05 and map_code <= 2
                    and 1 <= vehicle_id < 1000000 and len(flags) == 6 and all(f in (0, 1) for f in flags)):
                out.append((vehicle_id, group, place))
                at = buffer.find(marker, pos + 42)
                continue
        except struct.error:
            pass
        at = buffer.find(marker, at + 1)
    return out


def removed_vehicles(buffer, known):
    """Ids among `known` that a server packet removes (event 44: u32 id). Eight
    bytes are a weak shape, hence only known ids; a false find costs no more
    than a shorter wait."""
    out = []
    for vehicle_id in known:
        if struct.pack("<II", EVENT_REMOVE_VEHICLE, vehicle_id) in buffer:
            out.append(vehicle_id)
    return out


def vehicle_events(buffer, known):
    """What a server packet says of the vehicles in `known` besides their
    motion, found by shape with the vehicle id as part of it:
    ("state", id, length) for event 46 delta_update_vehicle_state (u32 id,
    blob); ("damage", id, body, amount, radius) for event 53
    add_vehicle_damage (u32 id, u32 body, 3 f32 place, f32 amount, f32
    radius, 2 bools); ("contact", id, body, amount, radius) for event 52
    add_vehicle_physics_contact (u32 kind 1, u32 id, u32 body, 3 f32, 3 f32,
    f32 amount, bool, f32 radius); layouts from damage_weapons.md 1."""
    out = []
    for vehicle_id in known:
        key = struct.pack("<II", EVENT_DELTA_VEHICLE_STATE, vehicle_id)
        at = buffer.find(key)
        while at >= 0:
            try:
                length = struct.unpack_from("<I", buffer, at + 8)[0]
                if 0 < length <= len(buffer) - at - 12 and length < 1 << 20:
                    out.append(("state", vehicle_id, length))
            except struct.error:
                pass
            at = buffer.find(key, at + 1)
        key = struct.pack("<II", EVENT_VEHICLE_DAMAGE, vehicle_id)
        at = buffer.find(key)
        while at >= 0:
            try:
                body, _x, _y, _z, amount, radius, a, b = struct.unpack_from("<I3fff??", buffer, at + 8)
                if body < 256 and _finite((_x, _y, _z, amount, radius), 1.0e5) and amount >= 0 and radius >= 0:
                    out.append(("damage", vehicle_id, body, amount, radius))
            except struct.error:
                pass
            at = buffer.find(key, at + 1)
        key = struct.pack("<III", EVENT_VEHICLE_CONTACT, 1, vehicle_id)
        at = buffer.find(key)
        while at >= 0:
            try:
                body = struct.unpack_from("<I", buffer, at + 12)[0]
                values = struct.unpack_from("<6ff?f", buffer, at + 16)
                amount, radius = values[6], values[8]
                if body < 256 and _finite(values[:7] + (radius,), 1.0e6):
                    out.append(("contact", vehicle_id, body, amount, radius))
            except struct.error:
                pass
            at = buffer.find(key, at + 1)
    return out


def ocean_waves(buffer):
    """Event 139 set_ocean_wave_params (wind x, wind z, amplitude: 3 f32) in
    an update packet: [(x, z, amplitude)]. Twelve bytes after the type are
    a weak shape: kept only when the numbers are of the size waves have."""
    out = []
    if update_tick(buffer) is None:
        return out
    key = struct.pack("<I", EVENT_OCEAN_WAVES)
    at = buffer.find(key, 20)
    while at >= 0:
        try:
            x, z, amplitude = struct.unpack_from("<3f", buffer, at + 4)
            if _finite((x, z, amplitude), 1000.0) and 0.0 <= amplitude < 100.0 and (x or z or amplitude):
                out.append((x, z, amplitude))
        except struct.error:
            pass
        at = buffer.find(key, at + 1)
    return out


def init_tiles(buffer):
    """The tiles of the world (event 68 init_tile: i32 x, i32 y, str file,
    bool) found in a packet, as (x, y, file)."""
    out = []
    at = buffer.find(b"data/tiles/")
    while at >= 14:
        try:
            event_type, x, y, length = struct.unpack_from("<IiiH", buffer, at - 14)
            name = buffer[at:at + length]
            if event_type == EVENT_INIT_TILE and length == len(name) and name.endswith(b".xml"):
                out.append((x, y, name.decode("ascii", "replace")))
        except struct.error:
            pass
        at = buffer.find(b"data/tiles/", at + 1)
    return out


def log(text):
    print("[capture] " + text, flush=True)


# ---------------------------------------------------------------- wire format

def wstr(data):
    return struct.pack("<H", len(data)) + data


def packet(*messages):
    """u32 count, then per message u32 id + body."""
    return struct.pack("<I", len(messages)) + b"".join(struct.pack("<I", i) + body for i, body in messages)


def handshake(name, password, ticket, dlc_flags):
    body = wstr(name) + wstr(VERSION) + wstr(password) + wstr(ticket.hex().upper().encode()) + struct.pack("<I", dlc_flags)
    return 1, body


def request(peer_id, *items):
    """id 3: u16 sender peer id, u32 count, then per item u32 type + body."""
    body = struct.pack("<HI", peer_id, len(items)) + b"".join(struct.pack("<I", t) + b for t, b in items)
    return 3, body


SET_LOADED = (2, b"")
DISCONNECT_MESSAGE = (5, b"")


# Request items (type, body) for the scenarios; layouts as in
# reference/notes/c2s_requests.md and sw-proto's request table.

IDENTITY = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def spawn_matrix(position, yaw_degrees=0.0, pitch_degrees=0.0):
    """The game's 4x4 matrix (rows: x, y, z axes, then the position) of a
    place, turned about y by `yaw_degrees`; `pitch_degrees` then turns the
    vehicle's own z down about its x (90: its +z points straight down)."""
    c, s = math.cos(math.radians(yaw_degrees)), math.sin(math.radians(yaw_degrees))
    if not pitch_degrees:
        return (c, 0.0, -s, 0.0, 0.0, 1.0, 0.0, 0.0, s, 0.0, c, 0.0) + tuple(float(v) for v in position) + (1.0,)
    cp, sp = math.cos(math.radians(pitch_degrees)), math.sin(math.radians(pitch_degrees))
    y = (sp * s, cp, sp * c)
    z = (cp * s, -sp, cp * c)
    return (c, 0.0, -s, 0.0) + y + (0.0,) + z + (0.0,) + tuple(float(v) for v in position) + (1.0,)


def req_debug_spawn_vehicle(matrix, file_name):
    """35: mat4 (16 f64), str file name under rom/."""
    return REQUEST_DEBUG_SPAWN_VEHICLE, struct.pack("<16d", *matrix) + wstr(file_name.encode())


def req_fast_travel(position, flag=False):
    """34: raw24 position (3 f64), bool."""
    return REQUEST_FAST_TRAVEL, struct.pack("<3d?", *position, flag)


def req_attach_to_seat(character, vehicle, body, voxel):
    """12: u32 character object id, u32 vehicle id, u32 body index, 3 x i32 voxel."""
    return REQUEST_ATTACH_TO_SEAT, struct.pack("<IIIiii", character, vehicle, body, *voxel)


def req_detach_from_seat(character):
    """13: u32 character object id."""
    return REQUEST_DETACH_FROM_SEAT, struct.pack("<I", character)


def req_use_vehicle_button(vehicle, body, voxel, pressed, point=(0.0, 0.0, 0.0), release_all=False, name=b""):
    """10: u32 vehicle, u32 body, 3 x i32 voxel, bool pressed, 3 x f32 point
    on the part, bool let go of everything (0: Lua onButtonPress is called),
    str (the button's name, for that Lua call)."""
    return REQUEST_USE_VEHICLE_BUTTON, struct.pack("<IIiii?3f?", vehicle, body, *voxel, pressed, *point, release_all) + wstr(name)


def req_set_input_buttons(words):
    """100: the two u64 button words of the input block."""
    return REQUEST_SET_INPUT_BUTTONS, struct.pack("<QQ", *words)


def req_set_weather_parameters(rain, fog, wind):
    """42: f32 rain, f32 fog, f32 wind (targets, 0..1; weather_waves.md 1.3).
    Ignored for a non-admin when the settings menu is locked."""
    return REQUEST_SET_WEATHER_PARAMETERS, struct.pack("<3f", rain, fog, wind)


def req_set_weather_stepping(stepping):
    """44: bool; relayed as event 93, which sets `override_weather` to its
    negation: false holds the weather at what request 42 set."""
    return REQUEST_SET_WEATHER_STEPPING, struct.pack("<?", stepping)


def req_spawn_projectile(ammo, kind, position, velocity, direction=None, fuse=0.0, parent=0xFFFFFFFF):
    """94: u32 ammunition, u32 kind, raw24 position (3 f64; in the parent
    object's frame when `parent` is not -1), 3 f32 velocity, 3 f32
    direction, f32 fuse (s), u32 parent object. The original relays it to
    the other peers as event 157 and its own copy flies the round; the
    host's copy decides what it hits (damage_weapons.md 4.4, 5)."""
    if direction is None:
        n = math.sqrt(sum(v * v for v in velocity)) or 1.0
        direction = tuple(v / n for v in velocity)
    return REQUEST_SPAWN_PROJECTILE, struct.pack("<II3d3f3ffI", ammo, kind, *position, *velocity, *direction, fuse, parent)


def req_spawn_grenade(position, velocity):
    """95: raw24 position, 3 f32 velocity: a grenade object (type 67) that
    goes off 180 ticks later (event 156)."""
    return REQUEST_SPAWN_GRENADE, struct.pack("<3d3f", *position, *velocity)


def req_clear_all_vehicles():
    """33: no body. Ignored for a non-admin when the settings menu is locked."""
    return REQUEST_CLEAR_ALL_VEHICLES, b""


def req_authoritative_transform(position, world=None, vehicle=0, body=0):
    """47: raw24 position (relative to the vehicle body when one is named),
    raw24 world position, u32 vehicle id, u32 body index."""
    world = position if world is None else world
    return REQUEST_SET_AUTHORITATIVE_TRANSFORM, struct.pack("<3d3dII", *position, *world, vehicle, body)


# The bits of the input block a seat reads (sw_core::drive::seat::button,
# reference/notes/drive_chain.md 1). Letters as the scenarios name them.
KEY_BITS = {
    "A": 1 << 0,    # action_left: axis 1 down
    "D": 1 << 1,    # action_right: axis 1 up
    "W": 1 << 2,    # action_up: axis 2 up
    "S": 1 << 3,    # action_down: axis 2 down
    "T": 1 << 10,   # action_trigger
    "L": 1 << 11,   # pedal left: axis 3 down
    "R": 1 << 12,   # pedal right: axis 3 up
    "U": 1 << 13,   # throttle up (up arrow): axis 4 up
    "N": 1 << 14,   # throttle down (down arrow): axis 4 down
}


def key_words(keys):
    """The button words for a string of key letters ("-" or "" for none;
    "1".."9" for hotkeys 1 to 9)."""
    word = 0
    for letter in keys.upper():
        if letter == "-":
            continue
        if letter.isdigit() and letter != "0":
            word |= 1 << (15 + int(letter) - 1)
        elif letter in KEY_BITS:
            word |= KEY_BITS[letter]
        else:
            raise ValueError("unknown key %r in %r" % (letter, keys))
    return word, 0


# ------------------------------------------------------------- vehicle files

def _voxel(o):
    vp = o.find("vp") if o is not None else None
    if vp is None:
        return (0, 0, 0)
    return tuple(int(vp.get(axis, "0")) for axis in "xyz")


def _definition_kinds(rom):
    """A cache: definition name -> (type, button_type, has an "Axis 1" node).

    Definitions are not all well-formed XML (attributes named "00"), so the
    few things wanted are looked for in the text."""
    kinds = {}

    def kind(name):
        if name not in kinds:
            path = os.path.join(rom, "data", "definitions", name + ".xml")
            try:
                with open(path, encoding="utf-8", errors="replace") as f:
                    text = f.read()
            except OSError:
                text = ""
            head = re.search(r"<definition\b[^>]*>", text)
            head = head.group(0) if head else ""

            def attribute(key):
                found = re.search(r'\s%s="([^"]*)"' % key, head)
                return found.group(1) if found else None
            steers = re.search(r'<logic_node\b[^>]*\slabel="Axis 1', text) is not None
            kinds[name] = (attribute("type"), attribute("button_type"), steers)
        return kinds[name]
    return kind


def _components(rom, file_name):
    """(body index, component element, definition name) of every component
    of a vehicle file, in document order."""
    path = os.path.join(rom, *file_name.split("/"))
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError:
        # Some files of the game have attributes whose names start with a
        # digit, which XML does not allow: those are left out.
        with open(path, encoding="utf-8", errors="replace") as f:
            text = re.sub(r'\s\d[\w.-]*="[^"]*"', "", f.read())
        root = ET.fromstring(text.encode("utf-8"))
    bodies = root.find("bodies")
    for index, body in enumerate(bodies.findall("body") if bodies is not None else []):
        components = body.find("components")
        for c in components.findall("c") if components is not None else []:
            yield index, c, c.get("d", "01_block")


def vehicle_controls(rom, file_name):
    """What a player uses on a vehicle file of the game: (driver seat, key,
    push buttons), each (body index, voxel, definition name) or None / [].

    The driver's seat is the first component whose definition is a seat
    (type 1) with an "Axis 1" node; the key the first button (type 8) of
    button_type 2; push buttons are every button of button_type 0, with
    their custom name.
    """
    kind = _definition_kinds(rom)
    seat, key, pushes = None, None, []
    for index, c, name in _components(rom, file_name):
        o = c.find("o")
        type_id, button_type, steers = kind(name)
        if seat is None and type_id == "1" and steers:
            seat = (index, _voxel(o), name)
        elif type_id == "8" and button_type == "2" and key is None:
            key = (index, _voxel(o), name)
        elif type_id == "8" and button_type == "0":
            pushes.append((index, _voxel(o), (o.get("custom_name") if o is not None else None) or name))
    return seat, key, pushes


def vehicle_buttons(rom, file_name):
    """Every button of a vehicle file by its custom name (the first of a
    name): name -> (body index, voxel, button_type)."""
    kind = _definition_kinds(rom)
    out = {}
    for index, c, name in _components(rom, file_name):
        o = c.find("o")
        type_id, button_type, _ = kind(name)
        label = o.get("custom_name") if o is not None else None
        if type_id == "8" and label and label not in out:
            out[label] = (index, _voxel(o), int(button_type or 0))
    return out


def seat_hotkeys(rom, file_name):
    """The hotkey labels of a vehicle's driver seat: label -> hotkey key
    letter ("1".."9")."""
    seat = vehicle_controls(rom, file_name)[0]
    if seat is None:
        return {}
    for index, c, name in _components(rom, file_name):
        o = c.find("o")
        if index == seat[0] and name == seat[2] and _voxel(o) == seat[1]:
            out = {}
            for n in range(9):
                label = o.get("hotkey_%d_label" % n)
                if label:
                    out[label] = str(n + 1)
            return out
    return {}


# ------------------------------------------------------------------ scenarios

# Where the scenarios on the sea are put: tile (-2, 3), 3.6 km from the
# starting base, with no tile of land within two tiles of it in the
# recorded world. A player is moved there first: the original simulates a
# vehicle only within 1900 m of a player (radio_radar_io.md 7).
SEA = (-2000.0, 3000.0)

KINDS = ("float", "drop", "drive", "fly", "fire", "state", "air")

DEFAULTS = {
    # Spawned 2 m above the sea, left alone.
    "float": {"seconds": 40.0},
    # Spawned where the tractor of the first recording was: 6 m along x and
    # 3 m above where the character first stood.
    "drop": {"seconds": 30.0, "off": (6.0, 3.0, 0.0)},
    # Left to settle, then driven: sat in, started, keys held in turn.
    "drive": {"settle": 10.0, "steps": "W:20,WA:12,WD:12,-:20", "start_hold": 3.0, "start_wait": 3.0, "sit": True},
    # The same with the throttle key ("up arrow") held: a helicopter's
    # collective.
    "fly": {"settle": 8.0, "steps": "U:15,-:10", "start_hold": 4.0, "start_wait": 4.0, "off": (6.0, 3.0, 0.0),
            "sit": True},
    # Buttons pressed by their names, nobody sitting: launches, releases.
    "fire": {"settle": 6.0, "steps": "-:10", "start_hold": 3.0, "start_wait": 3.0, "off": (6.0, 3.0, 0.0),
             "sit": False},
    # Left alone, then started from outside, then the character goes away
    # and comes back: how often the original tells of it at each distance.
    # An aircraft that flies by itself (tools: sw-server aircraft_files):
    # spawned on the runway and left alone.
    "air": {"seconds": 30.0},
    "state": {"settle": 20.0, "steps": "-:20,@500:20,@1500:20,@2500:20,@0:15", "start_hold": 3.0,
              "start_wait": 3.0, "off": (6.0, 3.0, 0.0), "sit": False},
}


def _floats(text, n):
    values = tuple(float(v) for v in text.split(","))
    if len(values) != n:
        raise ValueError("%r: want %d numbers" % (text, n))
    return values


SHOT_FRAMES = {"!": "place", "^": "character", "&": "held"}


def parse_steps(text):
    """Steps, comma-separated: "KEYS:SECONDS" holds keys (W A S D U N L R T,
    1-9 hotkeys, - none); "[Name]:SECONDS" holds the button of that custom
    name; "@METRES:SECONDS" moves the character that far along x from the
    vehicle (0: back next to it). Returns [("keys" | "button" | "away",
    value, seconds)]."""
    steps = []
    for part in text.split(","):
        what, _, seconds = part.rpartition(":")
        seconds = float(seconds)
        if what[:1] in SHOT_FRAMES:
            # A round (request 94): AMMO/KIND/DX/DY/DZ/VX/VY/VZ from the
            # vehicle's spawn place (!), from where the character stands
            # (^), or in the character's own frame with it as the parent
            # (&: a hand weapon's round, which passes its shooter).
            n = what[1:].split("/")
            if len(n) != 8:
                raise ValueError("%r: a shot is %sAMMO/KIND/DX/DY/DZ/VX/VY/VZ" % (what, what[0]))
            steps.append(("shot", (SHOT_FRAMES[what[0]], int(n[0]), int(n[1]), tuple(float(v) for v in n[2:5]),
                                   tuple(float(v) for v in n[5:8])), seconds))
        elif what.startswith("%"):
            # A grenade (request 95): DX/DY/DZ/VX/VY/VZ from the spawn place.
            n = what[1:].split("/")
            if len(n) != 6:
                raise ValueError("%r: a grenade is %%DX/DY/DZ/VX/VY/VZ" % what)
            steps.append(("grenade", (tuple(float(v) for v in n[:3]), tuple(float(v) for v in n[3:])), seconds))
        elif what.startswith("[") and what.endswith("]") and len(what) > 2:
            steps.append(("button", what[1:-1], seconds))
        elif what.startswith("@"):
            steps.append(("away", float(what[1:]), seconds))
        else:
            key_words(what)
            steps.append(("keys", what or "-", seconds))
    return steps


def parse_scenario(words):
    """A scenario from the words of one --scenario: KIND FILE [key=value ...].

    Keys: name, at=x,y,z (absolute; the grid origin of the vehicle), off=
    dx,dy,dz (from where the character first stood), yaw (degrees), pitch
    (degrees the vehicle's +z is turned down, after the yaw), seconds
    (float / drop: how long to record after the spawn), settle (seconds
    before anything is done to it), seat=body,x,y,z, sit=yes|no,
    start=auto|none|key|push|body,x,y,z, start_hold, start_wait (seconds),
    steps (see parse_steps), other=FILE (spawned first, `other_off` from
    the vehicle's place, 6 s before it), other_off=dx,dy,dz, weather=rain,
    fog,wind (0..1, set before the spawn and back to calm after the clear).
    """
    if len(words) < 2 or words[0] not in KINDS:
        raise ValueError("a scenario is KIND FILE [key=value ...] with KIND one of %s" % ", ".join(KINDS))
    kind, file_name = words[0], words[1].replace("\\", "/")
    s = dict(DEFAULTS[kind])
    s.update({"kind": kind, "file": file_name, "yaw": 0.0,
              "start": "auto" if kind in ("drive", "fly", "state") else "none"})
    stem = os.path.splitext(os.path.basename(file_name))[0]
    s["name"] = "%s_%s" % (stem, kind)
    for word in words[2:]:
        key, sep, value = word.partition("=")
        if not sep:
            raise ValueError("%r is not key=value" % word)
        if key in ("at", "off"):
            s.pop("at", None), s.pop("off", None)
            s[key] = _floats(value, 3)
        elif key in ("yaw", "pitch", "seconds", "settle", "start_hold", "start_wait", "far"):
            s[key] = float(value)
        elif key == "seat":
            v = _floats(value, 4)
            s["seat"] = (int(v[0]), tuple(int(c) for c in v[1:]))
        elif key == "sit":
            if value not in ("yes", "no"):
                raise ValueError("sit is yes or no")
            s["sit"] = value == "yes"
        elif key == "start":
            if value in ("auto", "none", "key", "push"):
                s["start"] = value
            else:
                v = _floats(value, 4)
                s["start"] = (int(v[0]), tuple(int(c) for c in v[1:]))
        elif key == "steps":
            parse_steps(value)
            s["steps"] = value
        elif key == "name":
            s["name"] = value
        elif key == "other":
            s["other"] = value.replace("\\", "/")
            s.setdefault("other_off", (0.0, 0.0, 0.0))
        elif key == "other_off":
            s["other_off"] = _floats(value, 3)
        elif key == "weather":
            s["weather"] = _floats(value, 3)
        else:
            raise ValueError("unknown scenario key %r" % key)
    if "at" not in s and "off" not in s:
        s["at"] = (SEA[0], 2.0, SEA[1])  # float, and drive without a place: on the sea
    return s


def batch(name):
    """The scenarios of a named batch: lists of --scenario words."""
    boat = "data/preset_vehicles_advanced/starter_boat.xml"
    if name == "first":
        return [
            # On the starting base first, then once to the sea.
            ["drive", "data/preset_vehicles_advanced/preset_tractor.xml", "off=6,3,0", "settle=8",
             "steps=W:10,WA:6,WD:6,-:8", "name=preset_tractor_drive"],
            ["fly", "data/preset_vehicles_advanced/preset_helicopter.xml", "name=preset_helicopter_fly"],
            ["float", boat, "name=starter_boat_float"],
            ["drive", boat, "name=starter_boat_drive"],
            ["float", "data/preset_vehicles_advanced/preset_sailboat.xml", "name=preset_sailboat_float"],
            ["float", "data/preset_vehicles_advanced/container.xml", "name=container_float"],
            ["float", "data/preset_vehicles_advanced/space_rocket.xml", "name=space_rocket_float"],
        ]
    if name == "base":
        return batch("first")[:2]
    if name == "sea":
        return batch("first")[2:]
    if name == "missed":
        # The two of the first batch whose vehicle the script lost (it was
        # 240 m from the character, told of every ~19 ticks, and the events
        # were not recognised): recorded again with the fixed script.
        first = batch("first")
        return [first[3], first[5]]
    return _campaign().batch(name)


def _campaign():
    """The long batches, in a module of their own next to this one."""
    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)
    import campaign
    return campaign


def batch_names():
    campaign = _campaign()
    return ["first", "base", "sea", "missed"] + campaign.names()


def rom_relative(path, rom):
    """The name request 35 needs for a vehicle file: as it is for a name
    under rom/; for an absolute path outside the game folder, relative to
    rom/ (with ".."). The original puts "rom/" in front of the name and
    nothing more (`sub_1400D5A80`, file location type 1: no test for ".."),
    so a file beside the game folder on the same drive can be spawned.
    A file inside the game folder but outside rom/ is refused: nothing is
    ever to be put into the game folder."""
    if not os.path.isabs(path):
        return path.replace("\\", "/")
    game = os.path.dirname(os.path.normpath(rom))
    full = os.path.normpath(path)
    if os.path.splitdrive(full)[0].lower() != os.path.splitdrive(game)[0].lower():
        raise ValueError("%s: not on the drive of the game (%s)" % (path, game))
    inside = os.path.commonpath([full.lower(), game.lower()]) == game.lower()
    if inside and os.path.commonpath([full.lower(), os.path.normpath(rom).lower()]) != os.path.normpath(rom).lower():
        raise ValueError("%s: inside the game folder; put it beside the game folder instead" % path)
    return os.path.relpath(full, rom).replace("\\", "/")


def player_parts(folder, kind):
    """Scenarios for every .xml vehicle file in a folder (full paths; made
    into rom/../.. names by main()), in parts of about 8 minutes."""
    campaign = _campaign()
    files = sorted(f for f in os.listdir(folder) if f.lower().endswith(".xml"))
    words = []
    for f in files:
        stem = re.sub(r"[^A-Za-z0-9_]", "_", os.path.splitext(f)[0])
        place = []
        seconds = ["seconds=30"]
        if kind == "drop":
            x, y, z = campaign.DROP_SPOT
            place = ["at=%g,%.2f,%g" % (x, y + PLAYER_DROP_ABOVE, z)]
        elif kind == "air":
            # On the runway's long middle line, 3 m over it, heading +z; a
            # plane for 40 s or until it is 600 m off, the rest 30 s.
            x, z = campaign.STRIP_START
            place = ["at=%g,%.2f,%g" % (x, campaign.STRIP_Y + 3.0, z)]
            if "plane" in stem.lower():
                seconds = ["seconds=40", "far=600"]
        words.append([kind, os.path.join(os.path.abspath(folder), f)] + place
                     + seconds + ["name=player_%s_%s" % (stem, kind)])
    return list(campaign._chunks("players", words).values())


PLAYER_DROP_ABOVE = 5.0  # metres over the drop spot for a player's vehicle's grid origin


def scenario_place(s, home):
    """Where a scenario's vehicle is spawned: its grid origin."""
    if "at" in s:
        return tuple(s["at"])
    return tuple(h + d for h, d in zip(home, s["off"]))


def _start_button(s, controls):
    seat, key, pushes = controls or (None, None, [])
    start = s["start"]
    button = None
    if start == "auto":
        button = key[:2] if key else (pushes[0][:2] if pushes else None)
    elif start == "key":
        button = key[:2] if key else None
    elif start == "push":
        button = pushes[0][:2] if pushes else None
    elif start != "none":
        button = start
    if start not in ("none", "auto") and button is None:
        raise ValueError("%s: no key or push button to start it with; give start=body,x,y,z or start=none" % s["file"])
    if start == "auto" and button is None and s.get("sit"):
        raise ValueError("%s: no key or push button to start it with; give start=body,x,y,z or start=none" % s["file"])
    return button


def scenario_plan(s, controls=None, buttons=None):
    """What is done in a scenario, in order: [(seconds to wait before it,
    action, arguments)]. `controls` is what vehicle_controls() found,
    `buttons` what vehicle_buttons() found (for [Name] steps).

    Actions: weather (before the spawn), travel (move the character near the
    spawn when it is far), spawn_other / spawn, ask (data / state of the new
    vehicle, as a game client does), seat, press / release (a button), keys
    (button words), away (the character moved from the vehicle), unseat,
    clear, calm (the weather back, after the clear).
    """
    plan = []
    if s.get("weather"):
        plan.append((0.0, "weather", tuple(s["weather"])))
    plan.append((0.0, "travel", None))
    if s.get("other"):
        plan.append((0.0, "spawn_other", None))
        plan.append((6.0, "spawn", None))
    else:
        plan.append((0.0, "spawn", None))
    if s["kind"] in ("drive", "fly", "air") and "at" in s and s["at"][1] > GROUND_CHECK_ABOVE:
        # Spawned over land: a vehicle under the sea two seconds on has
        # fallen through to the sea floor; the scenario is given up.
        plan += [(2.0, "check_ground", None), (2.0, "ask", REQUEST_GET_VEHICLE_DATA)]
    else:
        plan += [(4.0, "ask", REQUEST_GET_VEHICLE_DATA)]
    plan += [(3.0, "ask", REQUEST_GET_VEHICLE_STATE)]
    if s["kind"] in ("float", "drop", "air"):
        plan.append((max(0.0, s["seconds"] - 7.0), "clear", None))
    else:
        seat, key, pushes = controls or (None, None, [])
        wait = max(0.0, s["settle"] - 7.0)
        if s.get("sit"):
            seat_place = s.get("seat") or (seat[:2] if seat else None)
            if seat_place is None:
                raise ValueError("%s: no driver's seat found; give seat=body,x,y,z or sit=no" % s["file"])
            plan.append((wait, "seat", seat_place))
            wait = 1.0
        button = _start_button(s, controls)
        if button is not None:
            plan.append((wait, "press", button))
            plan.append((s["start_hold"], "release", button))
            wait = s["start_wait"]
        for what, value, seconds in parse_steps(s["steps"]):
            if what == "keys":
                plan.append((wait, "keys", value))
                wait = seconds
            elif what == "button":
                found = (buttons or {}).get(value)
                if found is None:
                    raise ValueError("%s: no button named %r" % (s["file"], value))
                plan.append((wait, "press", found[:2]))
                plan.append((seconds, "release", found[:2]))
                wait = 0.0
            elif what in ("shot", "grenade"):
                plan.append((wait, what, value))
                wait = seconds
            else:
                plan.append((wait, "away", value))
                wait = seconds
        plan.append((wait, "keys", "-"))
        if s.get("sit"):
            plan.append((1.0, "unseat", None))
        plan.append((1.0, "clear", None))
    if s.get("weather"):
        plan.append((0.0, "calm", None))
    return plan


def plan_for(s, rom):
    """scenario_plan() with what the vehicle file has."""
    controls = buttons = None
    if s["kind"] not in ("float", "drop", "air"):
        controls = vehicle_controls(rom, s["file"])
        if any(what == "button" for what, _, _ in parse_steps(s["steps"])):
            buttons = vehicle_buttons(rom, s["file"])
    return scenario_plan(s, controls, buttons)


def plan_seconds(plan):
    return sum(wait for wait, _, _ in plan)


def scenarios_estimate(scenarios, rom):
    """Seconds the scenarios take once the character is in the world,
    with a move of the character between the base and the sea."""
    total, at_sea = 0.0, False
    for s in scenarios:
        # The plan, the wait for the clear, and a move of the character for
        # every scenario away from the base (they are 200 m apart).
        total += plan_seconds(plan_for(s, rom)) + 1.0 + CLEAR_SETTLE + 1.0 + (6.0 if s.get("other") else 0.0)
        sea = "at" in s
        if sea or sea != at_sea:
            total += TRAVEL_SETTLE
            at_sea = sea
    return total


# The original tells a player of a vehicle every 5 ticks only within 100 m
# of it, beyond that every 5 + (distance - 100) / 10 ticks: the character is
# moved 40 m short of a spawn further than this.
TRAVEL_FROM = 60.0
TRAVEL_SETTLE = 8.0  # seconds after moving the character before the spawn
SEA_SPACING = 200.0  # metres along x between the scenarios on the sea of one run
CLAIM_DISTANCE = 100.0  # metres: a new vehicle added or moving this near the spawn is the scenario's
CLEAR_WAIT = 15.0  # seconds at most to wait for the vehicles of a scenario to be removed
CLEAR_SETTLE = 2.0  # seconds after they are, before the next scenario
GROUND_CHECK_ABOVE = 4.0  # metres: a drive / fly spawned higher than this is over land


class ScenarioRunner:
    """Plays the scenarios one after another, once the character is in the
    world, and keeps the sidecar: for each scenario what was sent at which
    server tick (the tick of the last update received before sending).

    `send(items, what)` sends one request packet with these items and
    records it. The runner is fed every buffer from the server (`observe`)
    and called often (`step`)."""

    def __init__(self, scenarios, rom, sidecar, send, clock=time.time):
        self.scenarios = scenarios
        self.rom = rom
        self.sidecar = sidecar
        self.send = send
        self.clock = clock
        self.tick = None
        self.home = None          # where the character first stood
        self.position = None      # where the character is said to be
        self.character = None
        self.seated = None        # (vehicle, body, voxel) while sitting
        self.seen = set()         # every vehicle id the server named
        self.poses = {}           # vehicle id -> last world position of its reference body
        self.index = -1
        self.plan = []
        self.due = None
        self.current = None
        self.done = False
        self.records = []
        self.sea_count = 0
        self.settings = {}          # what the original was run with (sidecar)
        self.clearing = set()     # vehicles of the last scenario not yet removed
        self.cleared_at = None    # when the last clear was sent
        self.removed_at = None    # when the last of them was removed

    # -- what the server says
    def observe(self, buffer, added=()):
        t = update_tick(buffer)
        if t is not None:
            self.tick = t
        # A scenario's vehicle is one the original adds (event 43) or moves
        # (event 129) near where it was spawned, after its spawn request:
        # tiles loaded around a character that moved bring vehicles of
        # their own, and vehicles far away are told of seldom.
        self.seen.update(added)
        for vehicle_id, _group, place in added_vehicles(buffer):
            self.poses.setdefault(vehicle_id, place)
            self._saw(vehicle_id, place)
        if self.clearing:
            gone = removed_vehicles(buffer, self.clearing)
            self.clearing.difference_update(gone)
            if gone and not self.clearing:
                self.removed_at = self.clock()
                log("the vehicles of the last scenario are gone")
        for vehicle_id, _due, elements in motion_events(buffer, t):
            absolute = [p for kind, _, p in elements if kind == 1]
            if absolute:
                self.poses[vehicle_id] = absolute[0]
            elif elements and elements[0][0] == 2:
                self.poses[vehicle_id] = elements[0][2]
            self._saw(vehicle_id, self.poses.get(vehicle_id))

    def _saw(self, vehicle_id, where=None):
        c = self.current
        if c is not None and vehicle_id not in c["before"]:
            # The vehicle spawned first (other=) until the scenario's own is.
            if c.get("spawned"):
                ids, place = c["record"]["vehicle_ids"], c["place"]
            elif c.get("other_spawned"):
                ids, place = c["record"]["other"]["vehicle_ids"], c["other_place"]
            else:
                ids = place = None
            near = where is None or (place is not None and math.dist(where, place) < CLAIM_DISTANCE)
            if ids is not None and near and vehicle_id not in ids:
                ids.append(vehicle_id)
                log("scenario %s: the original named vehicle %d" % (c["record"]["name"], vehicle_id))
        self.seen.add(vehicle_id)

    # -- what the character reports
    def transform(self):
        """(position, world, vehicle, body) for request 47."""
        if self.seated:
            vehicle, body, voxel = self.seated
            local = tuple(v * 0.25 for v in voxel)
            world = self.poses.get(vehicle, self.position)
            return local, tuple(world), vehicle, body
        return tuple(self.position), tuple(self.position), 0, 0

    # -- the plan
    def start(self, home, character, now=None):
        self.home = tuple(home)
        self.position = tuple(home)
        self.character = character
        self._next_scenario(self.clock() if now is None else now)

    def _next_scenario(self, now):
        self.index += 1
        if self.index >= len(self.scenarios):
            self.current = None
            self.done = True
            self._write()
            log("scenarios done")
            return
        s = dict(self.scenarios[self.index])
        if "at" in s and s["at"][0] == SEA[0] and s["at"][2] == SEA[1]:
            s["at"] = (SEA[0] + SEA_SPACING * self.sea_count, s["at"][1], SEA[1])
            self.sea_count += 1
        place = scenario_place(s, self.home)
        matrix = spawn_matrix(place, s["yaw"], s.get("pitch", 0.0))
        record = {"name": s["name"], "kind": s["kind"], "file": s["file"], "place": list(place), "yaw": s["yaw"],
                  "pitch": s.get("pitch", 0.0),
                  "matrix": list(matrix), "spawn_tick": None, "end_tick": None, "vehicle_ids": [], "timeline": []}
        self.current = {"spec": s, "record": record, "place": place, "matrix": matrix, "started": now,
                        "before": set(self.seen), "spawned": False}
        if s.get("other"):
            other_place = tuple(p + d for p, d in zip(place, s["other_off"]))
            record["other"] = {"file": s["other"], "matrix": list(spawn_matrix(other_place, s["yaw"])),
                               "spawn_tick": None, "vehicle_ids": []}
            self.current["other_place"] = other_place
        self.records.append(record)
        self.plan = plan_for(s, self.rom)
        self.due = now
        log("scenario %d/%d %s: %s %s at (%.1f, %.1f, %.1f), about %.0f s"
            % (self.index + 1, len(self.scenarios), s["name"], s["kind"], s["file"], place[0], place[1], place[2],
               plan_seconds(self.plan)))

    def step(self, now=None):
        now = self.clock() if now is None else now
        c = self.current
        far = c["spec"].get("far") if c is not None else None
        if far and c.get("spawned") and not c.get("far_reached"):
            vehicle = self._vehicle()
            pose = self.poses.get(vehicle) if vehicle is not None else None
            if pose is not None and math.dist(pose, c["place"]) > far:
                c["far_reached"] = True
                log("scenario %s: vehicle %d is %.0f m from its spawn: ending" % (c["record"]["name"], vehicle, math.dist(pose, c["place"])))
                self._note("far", now)
                self.plan = [(0.0, "clear", None)] + [step for step in self.plan if step[1] == "calm"]
                self.due = now
        while not self.done and self.plan and now >= self.due + self.plan[0][0]:
            if self.plan[0][1] in ("travel", "spawn") and not self._cleared(now):
                # The rest of the plan counts from when this can go.
                self.due = now - self.plan[0][0]
                return
            wait, action, argument = self.plan.pop(0)
            self.due += wait
            extra = self._do(action, argument, now)
            self.due += extra
            if not self.plan:
                self.current["record"]["end_tick"] = self.tick
                self._write()
                self._next_scenario(now)
                self.due = now + extra
                return

    def _cleared(self, now):
        """Whether the vehicles of the last scenario are gone (or it has been
        waited for long enough), a little while ago."""
        if self.cleared_at is None:
            return True
        if self.clearing:
            if now < self.cleared_at + CLEAR_WAIT:
                return False
            log("the vehicles %s were not seen removed in %.0f s; going on" % (sorted(self.clearing), CLEAR_WAIT))
            self.clearing = set()
            self.removed_at = now - CLEAR_SETTLE
        return now >= (self.removed_at or self.cleared_at) + CLEAR_SETTLE

    def _note(self, what, now, **fields):
        entry = {"tick": self.tick, "t": round(now - self.current["started"], 3), "what": what}
        entry.update(fields)
        self.current["record"]["timeline"].append(entry)

    def _vehicle(self):
        ids = self.current["record"]["vehicle_ids"]
        return ids[0] if ids else None

    def _do(self, action, argument, now):
        c = self.current
        place = c["place"]
        if action == "travel":
            here = self.position
            far = math.hypot(place[0] - here[0], place[2] - here[2]) > TRAVEL_FROM
            if not far:
                return 0.0
            if math.hypot(place[0] - self.home[0], place[2] - self.home[2]) <= TRAVEL_FROM:
                target = self.home
            else:
                target = (place[0] - 40.0, max(place[1] - 2.0, 0.0), place[2])
            tile = (round(target[0] / 1000.0), round(target[2] / 1000.0))
            tiles = [(REQUEST_UPDATE_TILE_STATE, struct.pack("<ii", tile[0] + x, tile[1] + y))
                     for x in range(-2, 3) for y in range(-2, 3)]
            self.send([req_fast_travel(target)] + tiles, "fast_travel")
            self.position = tuple(target)
            self._note("travel", now, pos=list(target))
            return TRAVEL_SETTLE
        if action == "spawn_other":
            other = c["record"]["other"]
            other["spawn_tick"] = self.tick
            c["other_spawned"] = True
            self.send([req_debug_spawn_vehicle(other["matrix"], other["file"])], "debug_spawn_vehicle (other)")
            self._note("spawn_other", now)
            return 0.0
        if action == "weather":
            rain, fog, wind = argument
            self.send([req_set_weather_stepping(False), req_set_weather_parameters(rain, fog, wind)], "weather")
            self._note("weather", now, rain=rain, fog=fog, wind=wind)
            return 3.0
        if action == "calm":
            self.send([req_set_weather_parameters(0.0, 0.0, 0.0), req_set_weather_stepping(True)], "weather calm")
            self._note("calm", now)
            return 3.0
        if action == "spawn":
            c["record"]["spawn_tick"] = self.tick
            c["before"] = set(self.seen)  # with the other vehicle's ids
            c["spawned"] = True
            self.send([req_debug_spawn_vehicle(c["matrix"], c["spec"]["file"])], "debug_spawn_vehicle")
            self._note("spawn", now)
            return 0.0
        if action == "check_ground":
            vehicle = self._vehicle()
            pose = self.poses.get(vehicle) if vehicle is not None else None
            if pose is not None and pose[1] < 0.0:
                log("scenario %s: vehicle %d is at y %.1f two seconds after its spawn, under the sea: given up"
                    % (c["record"]["name"], vehicle, pose[1]))
                self._note("aborted", now, y=pose[1])
                c["record"]["aborted"] = True
                self.plan = [(0.0, "clear", None)] + [step for step in self.plan if step[1] == "calm"]
            return 0.0
        if action == "ask":
            ids = c["record"]["vehicle_ids"] or [max(self.seen, default=0) + i for i in range(1, 5)]
            self.send([(argument, struct.pack("<I", v)) for v in ids], "ask %d about %s" % (argument, ids))
            return 0.0
        if action == "shot":
            frame, ammo, kind, d, v = argument
            parent = 0xFFFFFFFF
            if frame == "place":
                at = tuple(p + x for p, x in zip(place, d))
            elif frame == "character":
                at = tuple(p + x for p, x in zip(self.position, d))
            else:
                at, parent = tuple(d), self.character
            self.send([req_spawn_projectile(ammo, kind, at, v, parent=parent)], "spawn_projectile %d/%d" % (ammo, kind))
            self._note("shot", now, ammo=ammo, kind=kind, frame=frame, pos=list(at), velocity=list(v), parent=parent)
            return 0.0
        if action == "grenade":
            d, v = argument
            at = tuple(p + x for p, x in zip(place, d))
            self.send([req_spawn_grenade(at, v)], "spawn_grenade")
            self._note("grenade", now, pos=list(at), velocity=list(v))
            return 0.0
        vehicle = self._vehicle()
        if action in ("seat", "press", "release") and vehicle is None:
            log("scenario %s: no vehicle id seen yet; %s skipped" % (c["record"]["name"], action))
            self._note("skipped", now, action=action)
            return 0.0
        if action == "seat":
            body, voxel = argument
            self.send([req_attach_to_seat(self.character, vehicle, body, voxel)], "attach_character_to_seat")
            self.seated = (vehicle, body, voxel)
            self._note("seat", now, vehicle=vehicle, body=body, voxel=list(voxel))
        elif action in ("press", "release"):
            body, voxel = argument
            pressed = action == "press"
            self.send([req_use_vehicle_button(vehicle, body, voxel, pressed)], "use_vehicle_button")
            self._note("press", now, vehicle=vehicle, body=body, voxel=list(voxel), pressed=pressed)
        elif action == "keys":
            words = key_words(argument)
            self.send([req_set_input_buttons(words)], "set_input_buttons " + argument)
            self._note("buttons", now, keys=argument, words=list(words))
        elif action == "unseat":
            if self.seated:
                self.send([req_set_input_buttons((0, 0)), req_detach_from_seat(self.character)], "detach_character_from_seat")
                pose = self.poses.get(self.seated[0])
                if pose is not None:
                    self.position = (pose[0], pose[1] + 2.0, pose[2])
                self.seated = None
                self._note("unseat", now)
        elif action == "away":
            # The character moved `argument` metres along x from the vehicle
            # (0: back beside it): how the original tells of it at a distance.
            pose = self.poses.get(vehicle) if vehicle is not None else None
            at = pose if pose is not None else place
            target = (at[0] + (argument or 6.0), self.position[1], at[2])
            tile = (round(target[0] / 1000.0), round(target[2] / 1000.0))
            tiles = [(REQUEST_UPDATE_TILE_STATE, struct.pack("<ii", tile[0] + x, tile[1] + y))
                     for x in range(-1, 2) for y in range(-1, 2)]
            self.send([req_fast_travel(target)] + tiles, "fast_travel %.0f m away" % argument)
            self.position = tuple(target)
            self._note("away", now, distance=argument, pos=list(target))
        elif action == "clear":
            c["record"]["end_tick"] = self.tick
            self.send([req_clear_all_vehicles()], "clear_all_vehicles")
            self._note("clear", now)
            self.clearing = set(c["record"]["vehicle_ids"]) | set(c["record"].get("other", {}).get("vehicle_ids", []))
            self.cleared_at, self.removed_at = now, None
            return 1.0
        return 0.0

    def _write(self):
        if not self.sidecar:
            return
        with open(self.sidecar, "w", encoding="utf-8", newline="\n") as f:
            json.dump({"version": 1, "settings": self.settings, "scenarios": self.records}, f, indent=1)
            f.write("\n")


REPLAY_TYPES = {5, 10, 11, 12, 13, 34, 100, 101}
REPLAY_LINE = re.compile(r"^(request (\d+)|message 14) at t ([0-9.]+) : ([0-9a-f]+)\s*$")


def read_replay(path, start, stop):
    """What a player did, from the lines sw-proto's client-capture test
    prints with SW_PRINT_REQUESTS=5,10,11,12,13,14,34,100,101: a list of
    (t, kind, body) with kind a request type or "spawn" (message 14, the
    whole packet), t in seconds of that recording, within [start, stop]."""
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = REPLAY_LINE.match(line)
            if not m:
                continue
            t = float(m.group(3))
            if not start <= t <= stop:
                continue
            body = bytes.fromhex(m.group(4))
            if m.group(2) is None:
                out.append((t, "spawn", body))
            elif int(m.group(2)) in REPLAY_TYPES:
                out.append((t, int(m.group(2)), body))
    out.sort(key=lambda e: e[0])
    return out


class Replayer:
    """Sends again what a player sent to a server (`read_replay`), at the
    same intervals: the workbench spawn (message 14) as it came, the
    tiles' interactables (request 5: hangar doors) as they came, seats,
    presses, keypad numbers and keys with the vehicle and character ids of
    this server. `recorded_ids` are the ids the player's server gave the
    vehicles of the spawn (one per cut group, in order); this server's are
    the vehicles it adds near the spawn after the spawn is sent, in order."""

    def __init__(self, events, recorded_ids, send_items, send_packet, clock=time.time):
        self.events = events
        self.recorded_ids = list(recorded_ids)
        self.send_items = send_items
        self.send_packet = send_packet
        self.clock = clock
        self.t0 = None
        self.at = 0
        self.character = 0
        self.position = None
        self.seated = None
        self.spawn_place = None
        self.spawned = False
        self.ids = []
        self.poses = {}
        self.tick = None
        self.log = []
        self.done = not events

    def start(self, position, character, now=None):
        now = self.clock() if now is None else now
        self.t0 = now - self.events[0][0] + 1.0 if self.events else now
        self.position = tuple(position)
        self.character = character

    def observe(self, buffer):
        t = update_tick(buffer)
        if t is not None:
            self.tick = t
        for vehicle_id, _group, place in added_vehicles(buffer):
            self.poses.setdefault(vehicle_id, place)
            if self.spawned and vehicle_id not in self.ids and (
                    self.spawn_place is None or math.dist(place, self.spawn_place) < CLAIM_DISTANCE):
                self.ids.append(vehicle_id)
                log("replay: the server added vehicle %d (%d of the spawn)" % (vehicle_id, len(self.ids)))
        for vehicle_id, _due, elements in motion_events(buffer, t):
            absolute = [p for kind, _, p in elements if kind == 1]
            if absolute:
                self.poses[vehicle_id] = absolute[0]
            elif elements and elements[0][0] == 2:
                self.poses[vehicle_id] = elements[0][2]

    def mapped(self, recorded):
        ids = sorted(self.ids)
        if recorded in self.recorded_ids and self.recorded_ids.index(recorded) < len(ids):
            return ids[self.recorded_ids.index(recorded)]
        return None

    def transform(self):
        if self.seated:
            vehicle, body, voxel = self.seated
            local = tuple(v * 0.25 for v in voxel)
            world = self.poses.get(vehicle, self.position)
            return local, tuple(world), vehicle, body
        return tuple(self.position), tuple(self.position), 0, 0

    def step(self, now=None):
        now = self.clock() if now is None else now
        if self.t0 is None:
            return
        while self.at < len(self.events) and self.t0 + self.events[self.at][0] <= now:
            t, kind, body = self.events[self.at]
            # A vehicle this server has not added yet: everything waits for
            # it (up to 30 s after the spawn), keeping the intervals.
            wants = {10: 0, 11: 0, 12: 4}.get(kind)
            if (wants is not None and self.spawned and self.mapped(struct.unpack_from("<I", body, wants)[0]) is None
                    and now - self.spawned_at < 30.0):
                self.t0 = now - t
                return
            self.at += 1
            self._send(t, kind, body)
            self.log.append({"t": t, "kind": kind, "tick": self.tick, "at": now - self.t0})
        if self.at >= len(self.events):
            self.done = True

    def _send(self, t, kind, body):
        if kind == "spawn":
            # u32 count, u32 id 14, then the spawn: its transform (3 f64
            # first) is where the vehicle goes.
            self.spawn_place = struct.unpack_from("<3d", body, 8)
            self.spawned = True
            self.spawned_at = self.clock()
            self.send_packet(body, "replay t %.3f: request_spawn_vehicle (message 14, %d bytes)" % (t, len(body)))
            return
        body = bytearray(body)
        if kind in (10, 11):
            mine = self.mapped(struct.unpack_from("<I", body, 0)[0])
            if mine is None:
                log("replay t %.3f: request %d for a vehicle not seen here; skipped" % (t, kind))
                return
            struct.pack_into("<I", body, 0, mine)
        elif kind == 12:
            mine = self.mapped(struct.unpack_from("<I", body, 4)[0])
            if mine is None:
                log("replay t %.3f: seat in a vehicle not seen here; skipped" % t)
                return
            struct.pack_into("<II", body, 0, self.character, mine)
            _c, _v, seat_body, x, y, z = struct.unpack_from("<IIIiii", body, 0)
            self.seated = (mine, seat_body, (x, y, z))
        elif kind == 13:
            struct.pack_into("<I", body, 0, self.character)
            if self.seated:
                pose = self.poses.get(self.seated[0])
                if pose is not None:
                    self.position = (pose[0], pose[1] + 2.0, pose[2])
            self.seated = None
        items = [(kind, bytes(body))]
        if kind == 34:
            target = struct.unpack_from("<3d", body, 0)
            tile = (round(target[0] / 1000.0), round(target[2] / 1000.0))
            items += [(REQUEST_UPDATE_TILE_STATE, struct.pack("<ii", tile[0] + x, tile[1] + y))
                      for x in range(-2, 3) for y in range(-2, 3)]
            self.position = tuple(target)
        self.send_items(items, "replay t %.3f: request %d" % (t, kind))


def scenario_packets(scenarios, rom, peer_id=1, character=3136, vehicle=9):
    """Every request packet the scenarios send, built as in a run with the
    given ids: [(what, packet bytes)]. For checking them against the
    decoder without a server."""
    out = []
    clock = [0.0]
    runner = ScenarioRunner(scenarios, rom, None,
                            lambda items, what: out.append((what, packet(request(peer_id, *items)))),
                            clock=lambda: clock[0])
    runner.start((-56.57, 24.95, -0.52), character)
    seated = False
    while not runner.done:
        c = runner.current
        for flag, at, vid in (("other_spawned", "other_place", vehicle + 2 * runner.index + 1),
                              ("spawned", "place", vehicle + 2 * runner.index)):
            if c and c.get(flag) and (flag == "spawned" or not c.get("spawned")):
                # The new vehicle moving where it was put: event 129 of one body.
                body = struct.pack("<IIIH", EVENT_SET_VEHICLE_BODY_MOTION_STATE, vid, 105, 1)
                body += b"\x01" + struct.pack("<4f3d", 0, 0, 0, 1, *c[at])
                runner.observe(struct.pack("<5I", 1, 8, 100, 1, 1) + body)
        for gone in sorted(runner.clearing):
            runner.observe(struct.pack("<5III", 1, 8, 100, 1, 1, EVENT_REMOVE_VEHICLE, gone))
        if runner.seated and not seated:
            seated = True  # what the character reports while it sits
            out.append(("set_authoritative_transform", packet(request(peer_id, req_authoritative_transform(*runner.transform())))))
        clock[0] += 0.25
        runner.step()
        if clock[0] > 100000:
            raise RuntimeError("the scenarios do not end")
    out.append(("set_authoritative_transform", packet(request(peer_id, req_authoritative_transform(*runner.transform())))))
    return out


def fragments(buffer):
    """The game's framing on the data channels: u32 index, u32 total, chunk."""
    out, offset = [], 0
    while True:
        chunk = buffer[offset:offset + MAX_FRAGMENT]
        out.append(struct.pack("<II", len(out), len(buffer)) + chunk)
        offset += len(chunk)
        if offset >= len(buffer):
            return out


class Reassembler:
    def __init__(self):
        self.buf, self.total, self.expected = b"", 0, 0

    def push(self, message):
        if len(message) < 8:
            self.__init__()
            return None
        index, total = struct.unpack_from("<II", message)
        if index != self.expected:
            self.__init__()
            if index != 0:
                return None
        if not self.buf:
            self.total = total
        elif total != self.total:
            self.__init__()
            return None
        self.buf += message[8:]
        self.expected += 1
        if len(self.buf) >= self.total:
            done = self.buf
            self.__init__()
            return done
        return None


def message_ids(buffer):
    """Ids of the leading top-level messages that can be told apart cheaply."""
    if len(buffer) < 8:
        return []
    count, first = struct.unpack_from("<II", buffer)
    return [count, first]


# ------------------------------------------------------------------ A2S query

def a2s_info(host, port, timeout=1.5):
    """Returns (name, steamid) from the server's query port, or None."""
    query = b"\xff\xff\xff\xffTSource Engine Query\x00"
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(timeout)
    try:
        s.sendto(query, (host, port))
        data, _ = s.recvfrom(4096)
        if data[4:5] == b"A":
            s.sendto(query + data[5:9], (host, port))
            data, _ = s.recvfrom(4096)
        if data[4:5] != b"I":
            return None
        pos = 6
        strings = []
        for _ in range(4):
            end = data.index(b"\x00", pos)
            strings.append(data[pos:end].decode("utf-8", "replace"))
            pos = end + 1
        pos += 9  # appid, players, max, bots, type, os, password, vac
        pos = data.index(b"\x00", pos) + 1  # version
        steamid = 0
        if pos < len(data):
            flags = data[pos]
            pos += 1
            if flags & 0x80:
                pos += 2
            if flags & 0x10:
                steamid = struct.unpack_from("<Q", data, pos)[0]
        return strings[0], steamid
    except (OSError, ValueError, struct.error):
        return None
    finally:
        s.close()


# ---------------------------------------------------------------------- Steam

class Steam:
    """The handful of Steamworks flat-API calls the game's client side makes."""

    def __init__(self, game_dir):
        os.environ.setdefault("SteamAppId", APP_ID)
        os.environ.setdefault("SteamGameId", APP_ID)
        os.add_dll_directory(game_dir)
        api = C.CDLL(os.path.join(game_dir, "steam_api64.dll"))
        api.SteamAPI_Init.restype = C.c_bool
        api.SteamAPI_SteamUser_v023.restype = C.c_void_p
        api.SteamAPI_ISteamUser_GetSteamID.restype = C.c_uint64
        api.SteamAPI_ISteamUser_GetSteamID.argtypes = [C.c_void_p]
        api.SteamAPI_ISteamUser_GetAuthSessionTicket.restype = C.c_uint32
        api.SteamAPI_ISteamUser_GetAuthSessionTicket.argtypes = [
            C.c_void_p, C.c_void_p, C.c_int, C.POINTER(C.c_uint32), C.c_void_p]
        api.SteamAPI_ISteamUser_CancelAuthTicket.restype = None
        api.SteamAPI_ISteamUser_CancelAuthTicket.argtypes = [C.c_void_p, C.c_uint32]
        api.SteamAPI_SteamNetworkingMessages_SteamAPI_v002.restype = C.c_void_p
        api.SteamAPI_ISteamNetworkingMessages_SendMessageToUser.restype = C.c_int
        api.SteamAPI_ISteamNetworkingMessages_SendMessageToUser.argtypes = [
            C.c_void_p, C.c_void_p, C.c_char_p, C.c_uint32, C.c_int, C.c_int]
        api.SteamAPI_ISteamNetworkingMessages_ReceiveMessagesOnChannel.restype = C.c_int
        api.SteamAPI_ISteamNetworkingMessages_ReceiveMessagesOnChannel.argtypes = [
            C.c_void_p, C.c_int, C.POINTER(C.c_void_p), C.c_int]
        api.SteamAPI_ISteamNetworkingMessages_CloseSessionWithUser.restype = C.c_bool
        api.SteamAPI_ISteamNetworkingMessages_CloseSessionWithUser.argtypes = [C.c_void_p, C.c_void_p]
        api.SteamAPI_SteamNetworkingMessage_t_Release.restype = None
        api.SteamAPI_SteamNetworkingMessage_t_Release.argtypes = [C.c_void_p]
        api.SteamAPI_RunCallbacks.restype = None
        api.SteamAPI_Shutdown.restype = None
        self.api = api
        if not api.SteamAPI_Init():
            raise RuntimeError("SteamAPI_Init failed: is Steam running and does this account own the game?")
        self.user = api.SteamAPI_SteamUser_v023()
        self.messages = api.SteamAPI_SteamNetworkingMessages_SteamAPI_v002()
        if not self.user or not self.messages:
            raise RuntimeError("could not get the Steam user / networking interfaces")
        self.steam_id = api.SteamAPI_ISteamUser_GetSteamID(self.user)
        self.ticket_handle = 0
        self.closed = False

    def persona_name(self):
        try:
            self.api.SteamAPI_SteamFriends_v017.restype = C.c_void_p
            self.api.SteamAPI_ISteamFriends_GetPersonaName.restype = C.c_char_p
            self.api.SteamAPI_ISteamFriends_GetPersonaName.argtypes = [C.c_void_p]
            friends = self.api.SteamAPI_SteamFriends_v017()
            return self.api.SteamAPI_ISteamFriends_GetPersonaName(friends) or b"capture"
        except AttributeError:
            return b"capture"

    @staticmethod
    def identity(steam_id):
        """SteamNetworkingIdentity: type 16 (SteamID), size 8, the id; 136 bytes."""
        buf = C.create_string_buffer(136)
        struct.pack_into("<iiQ", buf, 0, 16, 8, steam_id)
        return buf

    def auth_ticket(self, for_steam_id=None):
        buf = C.create_string_buffer(1024)
        size = C.c_uint32(0)
        ident = self.identity(for_steam_id) if for_steam_id else None
        self.ticket_handle = self.api.SteamAPI_ISteamUser_GetAuthSessionTicket(self.user, buf, 1024, C.byref(size), ident)
        if not self.ticket_handle or not size.value:
            raise RuntimeError("GetAuthSessionTicket returned nothing")
        return buf.raw[:size.value]

    def send(self, to, channel, data, flags):
        return self.api.SteamAPI_ISteamNetworkingMessages_SendMessageToUser(
            self.messages, self.identity(to), data, len(data), flags, channel)

    def receive(self, channel):
        out = []
        batch = (C.c_void_p * 64)()
        while True:
            n = self.api.SteamAPI_ISteamNetworkingMessages_ReceiveMessagesOnChannel(self.messages, channel, batch, 64)
            for i in range(n):
                msg = batch[i]
                data = C.c_void_p.from_address(msg).value
                size = C.c_int.from_address(msg + 8).value
                sender = C.c_uint64.from_address(msg + 24).value if C.c_int.from_address(msg + 16).value == 16 else 0
                out.append((sender, C.string_at(data, size) if data and size > 0 else b""))
                self.api.SteamAPI_SteamNetworkingMessage_t_Release(msg)
            if n < 64:
                return out

    def close(self, server_id=None):
        if self.closed:
            return
        self.closed = True
        if self.ticket_handle:
            self.api.SteamAPI_ISteamUser_CancelAuthTicket(self.user, self.ticket_handle)
        if server_id:
            self.api.SteamAPI_ISteamNetworkingMessages_CloseSessionWithUser(self.messages, self.identity(server_id))
        self.api.SteamAPI_RunCallbacks()
        self.api.SteamAPI_Shutdown()


# ------------------------------------------------------------------ recording

class Recorder:
    def __init__(self, out_dir):
        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, time.strftime("client-%Y%m%d-%H%M%S.jsonl"))
        self.file = open(self.path, "w")
        self.start = time.time()
        self.count = {"s2c": 0, "c2s": 0}
        self.bytes = {"s2c": 0, "c2s": 0}
        self.empty_updates = 0

    def add(self, direction, channel, data):
        # The per-tick update without events: {1, 8, tick, delta, 0}. Counted,
        # not stored, except the first few so the tick numbering is visible.
        if direction == "s2c" and len(data) == 20 and data[:8] == struct.pack("<II", 1, 8):
            self.empty_updates += 1
            if self.empty_updates > 5:
                return
        n = self.count["s2c"] + self.count["c2s"]
        self.file.write(json.dumps({"n": n, "t": round(time.time() - self.start, 3), "dir": direction,
                                    "ch": channel, "len": len(data), "hex": data.hex()}) + "\n")
        self.file.flush()
        self.count[direction] += 1
        self.bytes[direction] += len(data)

    def close(self):
        self.file.close()


class Client:
    def __init__(self, steam, server_id, recorder):
        self.steam, self.server, self.rec = steam, server_id, recorder
        self.channels = {ch: Reassembler() for ch in DATA_CHANNELS}
        self.control = []
        self.inbox = []
        self.failed_sends = 0

    def send_control(self, byte):
        self.steam.send(self.server, CONTROL_CHANNEL, bytes([byte]), SEND_RELIABLE_NO_NAGLE)

    def send_buffer(self, buffer, channel=0):
        self.rec.add("c2s", channel, buffer)
        for frag in fragments(buffer):
            result = self.steam.send(self.server, channel, frag, SEND_RELIABLE_NO_NAGLE if channel == 0 else SEND_RELIABLE)
            if result != K_ERESULT_OK:
                self.failed_sends += 1
                if self.failed_sends <= 5:
                    log("send returned EResult %d" % result)

    def poll(self):
        """Pumps Steam and moves everything received into inbox / control."""
        self.steam.api.SteamAPI_RunCallbacks()
        for sender, data in self.steam.receive(CONTROL_CHANNEL):
            if sender == self.server and len(data) == 1:
                self.control.append(data[0])
        for ch in DATA_CHANNELS:
            for sender, data in self.steam.receive(ch):
                if sender != self.server:
                    continue
                whole = self.channels[ch].push(data)
                if whole is not None:
                    self.rec.add("s2c", ch, whole)
                    self.inbox.append(whole)

    def wait(self, seconds, until=None, tick=None):
        """Polls for up to `seconds`; stops early when until() is true."""
        end = time.time() + seconds
        while time.time() < end:
            self.poll()
            if until and until():
                return True
            if tick:
                tick()
            time.sleep(0.008)
        return False


def run_client(args, steam, server_id):
    recorder = Recorder(args.out)
    client = Client(steam, server_id, recorder)
    name = args.name.encode() if args.name else steam.persona_name()
    log("Steam account %d, joining server %d as %r" % (steam.steam_id, server_id, name.decode("utf-8", "replace")))
    try:
        ticket = steam.auth_ticket(server_id if args.bind_ticket else None)
        client.wait(1.0)  # let Steam register the ticket before the server checks it
        log("auth ticket: %d bytes" % len(ticket))

        last = [0.0]

        def knock():
            if time.time() - last[0] > 0.25:
                last[0] = time.time()
                client.send_control(CONNECT)

        if not client.wait(30, until=lambda: ACCEPT in client.control, tick=knock):
            raise RuntimeError("the server did not accept the connection within 30 s")
        log("connection accepted")

        client.send_buffer(packet(handshake(name, args.password.encode(), ticket, args.dlc)))
        if not client.wait(20, until=lambda: bool(client.inbox)):
            raise RuntimeError("no reply to the handshake within 20 s")
        reply = client.inbox.pop(0)
        if len(reply) < 16:
            raise RuntimeError("reply to the handshake is too short: %s" % reply.hex())
        _count, first = message_ids(reply)
        if first == 6:
            reason = struct.unpack_from("<I", reply, 8)[0]
            raise RuntimeError("handshake refused, reason code %d" % reason)
        if first != 7:
            raise RuntimeError("unexpected reply to the handshake: message id %d" % first)
        peer_id = struct.unpack_from("<I", reply, 12)[0]
        log("handshake accepted: peer id %d, reply %d bytes" % (peer_id, len(reply)))

        keepalive = [time.time()]

        def idle():
            if time.time() - keepalive[0] > 1.0:
                keepalive[0] = time.time()
                client.send_control(KEEPALIVE)

        # A real client spends about ten seconds loading here and sends nothing.
        client.wait(args.load_seconds, tick=idle)

        client.send_buffer(packet(SET_LOADED, request(peer_id)))
        client.wait(0.6, tick=idle)
        client.send_buffer(packet(request(peer_id, (REQUEST_NOTIFY_WAITING_TO_SPAWN, b""))))
        log("sent set_loaded and notify_waiting_to_spawn; recording for %d s" % args.seconds)

        frame = [0, time.time()]
        # What a real game client does once it has the world and leave to
        # spawn: asks for the state of every tile around it, then reports
        # where its character is on every frame.
        state = {"world": None, "ready": False, "position": None, "seen": 0, "vehicles": [], "ask_state_at": None,
                 "reported": None}
        ready_packet = struct.pack("<II", 1, 8), struct.pack("<II", 1, 9)

        def send_items(items, what):
            log("sent " + what)
            client.send_buffer(packet(request(peer_id, *items)))

        runner = None
        if args.scenarios:
            runner = ScenarioRunner(args.scenarios, args.rom, sidecar_path(recorder.path), send_items)
            runner.settings = {"infinite_batteries": bool(args.infinite), "infinite_fuel": bool(args.infinite)}
            log("scenarios: %s; sidecar %s" % (", ".join(s["name"] for s in args.scenarios), runner.sidecar))

        def send_packet(buffer, what):
            log("sent " + what)
            client.send_buffer(buffer)

        replayer = None
        if args.replay:
            events = read_replay(args.replay, args.replay_from, args.replay_to)
            replayer = Replayer(events, args.replay_ids, send_items, send_packet)
            log("replay: %d thing(s) of %s from t %.1f to %.1f (%.0f s)"
                % (len(events), args.replay, args.replay_from, args.replay_to,
                   (events[-1][0] - events[0][0]) if events else 0.0))

        def play():
            idle()
            for buffer in client.inbox[state["seen"]:]:
                if replayer is not None:
                    replayer.observe(buffer)
                if len(buffer) >= 24 and struct.unpack_from("<I", buffer, 4)[0] == 9 and state["world"] is None:
                    state["world"] = buffer
                if len(buffer) == 24 and buffer[:8] == ready_packet[0] and buffer[16:] == ready_packet[1]:
                    state["ready"] = True
                # A game client asks for the data of every vehicle it is told
                # about; a little later this script also asks for its state.
                added = [] if args.idle else vehicles_added(buffer)
                if runner is not None:
                    runner.observe(buffer, added)
                if added:
                    log("told about %d vehicle(s) %s: asking for their data" % (len(added), added))
                    state["vehicles"] += added
                    state["ask_state_at"] = time.time() + 3.0
                    client.send_buffer(packet(request(
                        peer_id, *[(REQUEST_GET_VEHICLE_DATA, struct.pack("<I", v)) for v in added])))
            state["seen"] = len(client.inbox)
            if state["ask_state_at"] and time.time() >= state["ask_state_at"]:
                state["ask_state_at"] = None
                log("asking for the state of the vehicles")
                client.send_buffer(packet(request(
                    peer_id, *[(REQUEST_GET_VEHICLE_STATE, struct.pack("<I", v)) for v in state["vehicles"]])))
            if not args.idle and state["position"] is None and state["world"] is not None and state["ready"]:
                state["position"] = spawn_position(state["world"])
                if state["position"] is None:
                    log("could not read the spawn position from the world; staying idle")
                    args.idle = True
                else:
                    log("in the world at (%.2f, %.2f, %.2f): asking for 25 tiles, then reporting the position"
                        % state["position"])
                    tiles = [(REQUEST_UPDATE_TILE_STATE, struct.pack("<ii", x, y))
                             for x in range(-2, 3) for y in range(-2, 3)]
                    client.send_buffer(packet(request(peer_id, *tiles)))
                    state["entered_at"] = time.time()
            # --debug-spawn: have the server spawn a vehicle from one of the
            # game's files (request 35, which the original acts on for
            # anybody). The server loads the vehicle, simulates it and tells
            # us about it like any other; since the update that announces it
            # may begin with events this script cannot step over, the ids it
            # will get are asked about outright, a few times.
            now = time.time()
            if runner is not None and state.get("entered_at"):
                if runner.home is None and now >= state["entered_at"] + args.debug_spawn_after:
                    character = player_character(state["world"], peer_id)
                    if character is None:
                        log("could not find our character's object id in the world: scenarios that sit down will fail")
                    runner.start(state["position"], character or 0, now)
                if runner.home is not None:
                    runner.step(now)
                    state["position"] = runner.position
            if replayer is not None and state.get("entered_at"):
                if replayer.t0 is None and now >= state["entered_at"] + args.debug_spawn_after:
                    character = player_character(state["world"], peer_id)
                    if character is None:
                        log("could not find our character's object id in the world: the replay's seats will fail")
                    replayer.start(state["position"], character or 0, now)
                if replayer.t0 is not None:
                    replayer.step(now)
                    state["position"] = replayer.position
                    # The whole state of the spawn's first vehicle again and
                    # again (event 45 each time): the original sends its
                    # changes seldom by itself.
                    if (args.replay_state_every and replayer.ids
                            and now >= state.get("replay_state_at", 0.0)):
                        state["replay_state_at"] = now + args.replay_state_every
                        client.send_buffer(packet(request(
                            peer_id, (REQUEST_GET_VEHICLE_STATE, struct.pack("<I", min(replayer.ids))))))
            if (args.debug_spawn and state.get("entered_at") and "spawned_at" not in state
                    and now >= state["entered_at"] + args.debug_spawn_after):
                state["spawned_at"] = now
                x, y, z = (a + b for a, b in zip(state["position"], args.debug_spawn_offset))
                matrix = struct.pack("<16d", 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1)
                client.send_buffer(packet(request(
                    peer_id, (REQUEST_DEBUG_SPAWN_VEHICLE, matrix + wstr(args.debug_spawn.encode())))))
                first = max(state["vehicles"], default=0) + 1
                state["new_ids"] = list(range(first, first + 4))
                state["ask_new"] = [(now + 4, REQUEST_GET_VEHICLE_DATA), (now + 7, REQUEST_GET_VEHICLE_STATE),
                                    (now + 10, REQUEST_GET_VEHICLE_DATA), (now + 13, REQUEST_GET_VEHICLE_STATE)]
                log("asked the server to spawn rom/%s at (%.2f, %.2f, %.2f); will ask about vehicles %s"
                    % (args.debug_spawn, x, y, z, state["new_ids"]))
            if state.get("ask_new") and now >= state["ask_new"][0][0]:
                _, what = state["ask_new"].pop(0)
                client.send_buffer(packet(request(peer_id, *[(what, struct.pack("<I", v)) for v in state["new_ids"]])))
            if time.time() - frame[1] >= 0.016:
                frame[1] = time.time()
                frame[0] += 1
                if frame[0] % 15 == 0:
                    client.send_buffer(packet(request(peer_id, (REQUEST_UPDATE_VOICE_STATE, b"\x00"))))
                    return
                if state["position"] is not None:
                    if replayer is not None and replayer.t0 is not None:
                        item = req_authoritative_transform(*replayer.transform())
                    elif runner is not None and runner.home is not None:
                        item = req_authoritative_transform(*runner.transform())
                    else:
                        item = req_authoritative_transform(state["position"])
                    buffer = packet(request(peer_id, item))
                    if buffer != state["reported"]:
                        state["reported"] = buffer
                        client.send_buffer(buffer)  # recorded when it changes; the rest are the same
                        return
                else:
                    buffer = packet(request(peer_id))
                # Not recorded one by one: identical every frame.
                for frag in fragments(buffer):
                    steam.send(server_id, 0, frag, SEND_RELIABLE_NO_NAGLE)

        if replayer is not None:
            client.wait(args.seconds, until=lambda: replayer.done, tick=play)
            client.wait(args.replay_tail, tick=play)
            with open(sidecar_path(recorder.path)[:-len(".scenarios.json")] + ".replay.json", "w",
                      encoding="utf-8", newline="\n") as f:
                json.dump({"version": 1, "replay": os.path.basename(args.replay), "from": args.replay_from,
                           "to": args.replay_to, "recorded_ids": replayer.recorded_ids, "ids": sorted(replayer.ids),
                           "spawn_place": replayer.spawn_place, "sent": replayer.log}, f, indent=1)
                f.write("\n")
        elif runner is None:
            client.wait(args.seconds, tick=play)
        else:
            # Until the last scenario is done, with a limit.
            client.wait(args.seconds, until=lambda: runner.done, tick=play)
            client.wait(2.0, tick=play)
            if not runner.done:
                log("time is up before the scenarios were done (--seconds %d)" % args.seconds)
                if runner.current is not None:
                    runner.current["record"]["end_tick"] = runner.tick
                runner._write()

        client.send_buffer(packet(DISCONNECT_MESSAGE))
        client.send_control(DISCONNECT)
        client.wait(1.0)
    finally:
        steam.close(server_id)
        recorder.close()
    log("recorded %d buffers from the server (%d bytes), %d sent; %d empty updates skipped"
        % (recorder.count["s2c"], recorder.bytes["s2c"], recorder.count["c2s"], max(0, recorder.empty_updates - 5)))
    log("file: " + recorder.path)
    return recorder.path


# --------------------------------------------------------------------- server

CONFIG = """<?xml version="1.0" encoding="UTF-8"?>
<server_data port="{port}" name="{name}" max_players="4" password="{password}">
\t<admins/>
\t<authorized/>
\t<blacklist/>
\t<whitelist>
{whitelist}\t</whitelist>
\t<playlists/>
\t<mods/>
</server_data>
"""


def sidecar_path(recording):
    """client-....jsonl -> client-....scenarios.json"""
    base = recording[:-len(".jsonl")] if recording.endswith(".jsonl") else recording
    return base + ".scenarios.json"


def infinite_settings(infinite):
    value = "true" if infinite else "false"
    return {"infinite_batteries": value, "infinite_fuel": value}


def with_settings(text, settings):
    """The text of a server_config.xml with these attributes of its
    <server_data> set."""
    head = re.search(r"<server_data\b[^>]*>", text)
    if head is None:
        return text
    tag = head.group(0)
    for key, value in settings.items():
        if re.search(r'\s%s="[^"]*"' % key, tag):
            tag = re.sub(r'(\s%s=")[^"]*(")' % key, lambda m: m.group(1) + value + m.group(2), tag)
        else:
            tag = tag[:-1] + ' %s="%s">' % (key, value)
    return text[:head.start()] + tag + text[head.end():]


def with_admin(text, steam_id):
    """The text of a server_config.xml with `steam_id` among its admins
    (request 33 clear_all_vehicles is refused to others when the settings
    menu is locked). Unchanged when it is there already."""
    entry = '<id value="%d"/>' % steam_id
    if "<admins/>" in text:
        return text.replace("<admins/>", "<admins>\n\t\t%s\n\t</admins>" % entry, 1)
    start, end = text.find("<admins>"), text.find("</admins>")
    if start < 0 or end < 0:
        return text
    if entry in text[start:end]:
        return text
    return text[:end] + "\t" + entry + "\n\t" + text[end:]


def start_server(args, whitelist):
    exe = args.server_exe or os.path.join(args.game_dir, "server64_orig.exe")
    if not os.path.isfile(exe):
        exe = os.path.join(args.game_dir, "server64.exe")
    os.makedirs(args.server_dir, exist_ok=True)
    config = os.path.join(args.server_dir, "server_config.xml")
    if not os.path.exists(config):
        ids = "".join('\t\t<id value="%d"/>\n' % i for i in whitelist)
        with open(config, "w", encoding="utf-8") as f:
            f.write(CONFIG.format(port=args.port, name=args.server_name, password=args.password, whitelist=ids))
        log("wrote " + config)
    if args.scenarios:
        # Electricity and fuel as the run wants them, written explicitly
        # either way so that one run's setting does not stay for the next.
        with open(config, encoding="utf-8") as f:
            text = f.read()
        changed = with_settings(text, infinite_settings(args.infinite))
        if changed != text:
            with open(config, "w", encoding="utf-8") as f:
                f.write(changed)
            log("set %s in %s" % (infinite_settings(args.infinite), config))
        # The scenarios clear the vehicles between them; only an admin may
        # when the menu is locked. This is the script's own settings
        # directory, not the game's or the user's.
        with open(config, encoding="utf-8") as f:
            text = f.read()
        changed = text
        for i in whitelist:
            changed = with_admin(changed, i)
        if changed != text:
            with open(config, "w", encoding="utf-8") as f:
                f.write(changed)
            log("made the scripted player an admin in " + config)
    if args.set:
        # This run's own settings; main() puts the file back afterwards.
        with open(config, encoding="utf-8") as f:
            text = f.read()
        args.config_before = (config, text)
        settings = dict(item.split("=", 1) for item in args.set)
        with open(config, "w", encoding="utf-8") as f:
            f.write(with_settings(text, settings))
        log("set %s in %s for this run" % (settings, config))
    server_dir = args.server_dir.replace("\\", "/").rstrip("/") + "/"
    log("starting %s +server_dir %s" % (exe, server_dir))
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 7  # SW_SHOWMINNOACTIVE: its own console, minimized
    return subprocess.Popen([exe, "+server_dir", server_dir], cwd=args.game_dir,
                            creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=startup)


def wait_for_server(args, proc=None):
    log("waiting for the server to answer on %s:%d (query port)" % (args.host, args.port + 1))
    end = time.time() + args.startup_seconds
    while time.time() < end:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError("the server process exited with code %s" % proc.returncode)
        info = a2s_info(args.host, args.port + 1)
        # A SteamID without an account number (low 32 bits) is one the
        # server has before it is logged on: not one to connect to.
        if info and info[1] and info[1] & 0xFFFFFFFF:
            log("server %r is up, SteamID %d" % info)
            return info[1]
        time.sleep(1.0)
    raise RuntimeError("the server did not come up within %d s" % args.startup_seconds)


def main():
    global VERSION
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--game-dir", required=True, help="folder with stormworks64.exe and steam_api64.dll")
    p.add_argument("--out", default=os.path.join(root, "reference", "captures"))
    p.add_argument("--server-dir", default=os.path.join(root, "reference", "captures", "original-server"),
                   help="settings directory for the original server (kept apart from your own)")
    p.add_argument("--server-exe", help="server binary (default: server64_orig.exe in the game folder)")
    p.add_argument("--version", default=VERSION.decode(), help="the game version to name in the handshake (default: %(default)s)")
    p.add_argument("--server-name", default="sw-capture")
    p.add_argument("--port", type=int, default=25564)
    p.add_argument("--password", default="")
    p.add_argument("--no-server", action="store_true",
                   help="start no server: join one that is already running (see --host), "
                        "for example to record what another server implementation sends")
    p.add_argument("--host", default="127.0.0.1",
                   help="address of the server whose query port is asked for its SteamID")
    p.add_argument("--server-id", type=int, help="the server's SteamID, instead of asking its query port")
    p.add_argument("--keep-server", action="store_true", help="leave the server running afterwards")
    p.add_argument("--startup-seconds", type=int, default=240)
    p.add_argument("--load-seconds", type=float, default=5.0)
    p.add_argument("--seconds", type=int, default=None,
                   help="how long to stay after asking to spawn (default 30; with scenarios, the longest they "
                        "may take: their estimate plus two minutes)")
    p.add_argument("--idle", action="store_true",
                   help="send nothing once in the world; by default the script does what a game client "
                        "standing still does (asks for the tiles around it, reports its position)")
    p.add_argument("--debug-spawn", metavar="FILE",
                   help="once in the world, ask the server to spawn this vehicle file of the game (a path under "
                        "rom/, e.g. data/preset_vehicles_advanced/preset_tractor.xml, or the full path of a vehicle "
                        "file in the XML document form in a folder beside the game folder on its drive), then ask "
                        "for its data and state like a game client: records what the original says about a "
                        "vehicle that moves")
    p.add_argument("--debug-spawn-offset", default=(6.0, 3.0, 0.0), metavar="DX,DY,DZ",
                   type=lambda v: tuple(float(part) for part in v.split(",")),
                   help="where to spawn it, from where our character stands (default 6,3,0: it will fall)")
    p.add_argument("--debug-spawn-after", type=float, default=8.0,
                   help="seconds in the world before asking for the spawn")
    p.add_argument("--name", help="player name to send (default: your Steam name)")
    p.add_argument("--dlc", type=lambda v: int(v, 0), default=0, help="DLC flags to report in the handshake")
    p.add_argument("--bind-ticket", action="store_true", help="request the auth ticket for the server's identity")
    p.add_argument("--scenario", action="append", nargs="+", default=[], metavar="WORD",
                   help="KIND FILE [key=value ...]: a scenario for the original to play once the character is in "
                        "the world (KIND float, drop, drive or fly; FILE a vehicle file under rom/); may be given "
                        "several times, they run in order. Keys: name, at=x,y,z, off=dx,dy,dz, yaw, seconds, settle, "
                        "seat=body,x,y,z, start=auto|none|key|push|body,x,y,z, start_hold, start_wait, "
                        "steps=KEYS:SECONDS,... (keys W A S D, U N throttle up/down, L R pedals, T trigger, 1-9 "
                        "hotkeys, - none). See reference/notes/ground_truth.md")
    p.add_argument("--batch", choices=batch_names(),
                   help="a named list of scenarios, run before those given with --scenario")
    p.add_argument("--players", metavar="FOLDER",
                   help="every .xml vehicle file in FOLDER (beside the game folder, on its drive, e.g. "
                        "D:\\SteamLibrary\\steamapps\\common\\sw-groundtruth) as a scenario of --kind; in parts "
                        "of about 8 minutes, chosen with --part")
    p.add_argument("--kind", choices=("float", "drop", "air"), default="float",
                   help="with --players: afloat at sea (default), dropped on the base's drop spot, or (air) "
                        "aircraft that fly by themselves on the multiplayer base's runway")
    p.add_argument("--infinite", action="store_true",
                   help="run the original with infinite batteries and fuel (its own server_config.xml; set "
                        "back to finite on a run without it); on by itself with --kind air")
    p.add_argument("--part", type=int, help="with --players: which part to record (1, 2, ...)")
    p.add_argument("--rom", help="the game's rom folder, to find seats and buttons in vehicle files "
                                 "(default: rom in --game-dir)")
    p.add_argument("--replay", metavar="FILE",
                   help="once in the world, send again what a player sent to another server: FILE holds the lines "
                        "sw-proto's client-capture test prints with SW_PRINT_REQUESTS=5,10,11,12,13,14,34,100,101 "
                        "(the workbench spawn, the tiles' interactables such as hangar door switches, seats, presses, "
                        "keypads, keys, fast travel), sent at the same "
                        "intervals with this server's vehicle and character ids")
    p.add_argument("--replay-from", type=float, default=0.0, help="first t of FILE to send (seconds)")
    p.add_argument("--replay-to", type=float, default=1e9, help="last t of FILE to send (seconds)")
    p.add_argument("--replay-ids", default="",
                   type=lambda v: [int(x) for part in v.split(",") if part
                                   for x in (range(int(part.split("-")[0]), int(part.split("-")[1]) + 1)
                                             if "-" in part else [int(part)])],
                   help="the ids the player's server gave the spawn's vehicles, in order (e.g. 9-16)")
    p.add_argument("--replay-tail", type=float, default=20.0, help="seconds to stay after the last thing sent")
    p.add_argument("--replay-state-every", type=float, default=0.0, metavar="SECONDS",
                   help="with --replay: ask for the whole state of the spawn's first vehicle this often once the "
                        "server has added it (0: only once, as by default)")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                   help="a <server_data> setting of the original's own server_config.xml for this run "
                        "(e.g. infinite_money=true); the file is put back afterwards")
    p.add_argument("--dry-run", action="store_true",
                   help="start nothing and join nothing: print the scenarios' plans and how long they take")
    p.add_argument("--write-packets", metavar="FILE",
                   help="start nothing and join nothing: write every request packet the scenarios send (with "
                        "made-up ids) to FILE in the recording's format, for the decoder's test")
    args = p.parse_args()
    VERSION = args.version.encode()

    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")  # player names may not fit the console code page

    args.rom = args.rom or os.path.join(args.game_dir, "rom")
    if (args.players and args.kind == "air") or (args.batch and args.batch in _campaign().INFINITE):
        args.infinite = True
    try:
        words = (batch(args.batch) if args.batch else []) + args.scenario
        if args.players:
            parts = player_parts(args.players, args.kind)
            if not parts:
                raise ValueError("no .xml files in %s" % args.players)
            if args.part is None and len(parts) > 1:
                raise ValueError("%d vehicle files make %d parts of about 8 minutes: give --part 1 .. --part %d"
                                 % (sum(len(x) for x in parts), len(parts), len(parts)))
            if args.part is not None and not 1 <= args.part <= len(parts):
                raise ValueError("--part is 1 .. %d" % len(parts))
            words += parts[(args.part or 1) - 1]
        # A vehicle file given by its full path (beside the game folder):
        # spawned through "rom/../..".
        words = [w[:1] + [rom_relative(w[1], args.rom)] + [("other=" + rom_relative(x[6:], args.rom))
                                                            if x.startswith("other=") else x for x in w[2:]]
                 if len(w) > 1 else w for w in words]
        if args.debug_spawn:
            args.debug_spawn = rom_relative(args.debug_spawn, args.rom)
        args.scenarios = [parse_scenario(w) for w in words]
        estimate = scenarios_estimate(args.scenarios, args.rom)
    except (ValueError, OSError, ET.ParseError) as e:
        p.error(str(e))
    if args.seconds is None and args.replay:
        events = read_replay(args.replay, args.replay_from, args.replay_to)
        args.seconds = int((events[-1][0] - events[0][0] if events else 0) + args.replay_tail + args.debug_spawn_after + 120)
    if args.seconds is None:
        args.seconds = int(estimate + 120) if args.scenarios else 30
    if args.dry_run or args.write_packets:
        for s in args.scenarios:
            controls = vehicle_controls(args.rom, s["file"]) if s["kind"] not in ("float", "drop") else None
            plan = plan_for(s, args.rom)
            print("%s: %s %s, %.0f s%s" % (s["name"], s["kind"], s["file"], plan_seconds(plan),
                                            "" if controls is None else "; seat %s, key %s, push %s" % controls))
            for wait, action, argument in plan:
                print("    after %5.1f s  %s %s" % (wait, action, "" if argument is None else argument))
        print("about %.0f s of scenarios (%.1f min), plus joining; --seconds %d" % (estimate, estimate / 60, args.seconds))
        if args.write_packets:
            with open(args.write_packets, "w", encoding="utf-8", newline="\n") as f:
                for n, (what, data) in enumerate(scenario_packets(args.scenarios, args.rom)):
                    f.write(json.dumps({"n": n, "dir": "c2s", "what": what.split(" ")[0], "ch": 0, "len": len(data),
                                        "hex": data.hex()}) + "\n")
            print("wrote " + args.write_packets)
        return 0

    proc = None
    steam = None
    try:
        # Log in first: the server's whitelist needs our own SteamID.
        steam = Steam(args.game_dir)
        if not args.no_server:
            proc = start_server(args, [steam.steam_id])
        server_id = args.server_id or wait_for_server(args, proc)
        run_client(args, steam, server_id)
    except RuntimeError as e:
        log("FAILED: %s" % e)
        return 1
    finally:
        if steam is not None:
            steam.close()
        if proc is not None and not args.keep_server and proc.poll() is None:
            log("stopping the server")
            proc.terminate()
        if getattr(args, "config_before", None):
            if proc is not None:
                try:
                    proc.wait(30)
                except subprocess.TimeoutExpired:
                    pass
            config, text = args.config_before
            with open(config, "w", encoding="utf-8") as f:
                f.write(text)
            log("put %s back as it was" % config)
    return 0


if __name__ == "__main__":
    sys.exit(main())
