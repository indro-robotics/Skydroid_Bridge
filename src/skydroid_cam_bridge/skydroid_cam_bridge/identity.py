"""The camera identity record is its model reply, as the cameras expose no serial, unit id or MAC read."""

from __future__ import annotations

import dataclasses
import datetime
import ipaddress
import re
import threading
import time
import uuid
from dataclasses import dataclass
from typing import Callable, Iterable, NamedTuple, Optional

from . import discovery
from . import top_protocol as tp

DEFAULT_SUBNETS = ('192.168.144.0/24',)
FIELDS = ('model', 'last_ip', 'last_seen', 'pinned_ip')
FACTS = ('model', 'last_ip')
READ_TIMEOUT_S = 1.0
COLLISION_TEXT = '{name} address {ip} in use by {model}'
FOLLOW_TEXT = '{name} found at {ip}'
MODEL_UNREAD = 'model unread'


def normalize_address(value) -> str:
    """A dotted IPv4 address; '' for anything else."""
    if not isinstance(value, str):
        return ''
    try:
        return str(ipaddress.IPv4Address(value.strip()))
    except ValueError:
        return ''


def _text(value) -> str:
    if isinstance(value, datetime.datetime):
        return utc_stamp(value.replace(tzinfo=value.tzinfo or datetime.timezone.utc).timestamp())
    return value.strip() if isinstance(value, str) else ''


def model_key(model) -> str:
    """The model string reduced to upper-case letters and digits, the form two models compare in."""
    return re.sub(r'[^0-9A-Z]', '', _text(model).upper())


def utc_stamp(now: Optional[float] = None) -> str:
    """UTC time as ISO 8601 to the second, `2026-10-26T14:03:11Z`."""
    return time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(time.time() if now is None else now))


@dataclass(frozen=True)
class Identity:
    """The identity mapping of one camera file; an empty string is an unknown value."""

    model: str = ''
    last_ip: str = ''
    last_seen: str = ''
    pinned_ip: str = ''

    @classmethod
    def from_dict(cls, raw) -> 'Identity':
        """The record of an identity mapping, normalized; a missing or malformed mapping is empty."""
        raw = raw if isinstance(raw, dict) else {}
        return cls(model=_text(raw.get('model')), last_ip=normalize_address(raw.get('last_ip')),
                   last_seen=_text(raw.get('last_seen')), pinned_ip=normalize_address(raw.get('pinned_ip')))

    @classmethod
    def from_block(cls, block) -> 'Identity':
        """The record of a camera file's `identity` mapping."""
        return cls.from_dict(block.get('identity') if isinstance(block, dict) else None)

    def to_dict(self) -> dict:
        """The identity mapping as stored in the camera file; pinned_ip only when set."""
        out = {k: getattr(self, k) for k in FIELDS if k != 'pinned_ip'}
        if self.pinned_ip:
            out['pinned_ip'] = self.pinned_ip
        return out

    @property
    def known(self) -> bool:
        """True when the record contains a model to match against."""
        return bool(model_key(self.model))


class Candidate(NamedTuple):
    """One device that answered the sweep, with what was read from it."""

    ip: str
    model: str = ''
    version: str = ''


class Match(NamedTuple):
    ip: str
    by: str


class Observation(NamedTuple):
    """The record after a camera answered: changed means a fact differs and the camera file needs the record."""

    identity: Identity
    changed: bool
    filled: tuple
    updated: tuple
    conflict: tuple


class Rediscovery(NamedTuple):
    """Result of a sweep: the address found and the key that matched, or '' and the reason."""

    ip: str
    by: str
    candidates: tuple
    message: str


def _other_model(identity: Identity, model: str) -> bool:
    """True when both the record and the reply name a model and the two differ."""
    a, b = model_key(identity.model), model_key(model)
    return bool(a and b and a != b)


def observe(identity: Identity, ip: str, *, model: str = '', now: Optional[float] = None) -> Observation:
    """The record after the camera answered at ip; a reply of another model leaves it unchanged and sets conflict."""
    seen = _text(model)
    if _other_model(identity, seen):
        return Observation(identity, False, (), (), ('model', identity.model, seen))
    filled, updated, new = [], [], {}
    if seen and seen != identity.model:
        (updated if identity.model else filled).append('model')
        new['model'] = seen
    address = normalize_address(ip)
    if address:
        new['last_ip'] = address
    new['last_seen'] = utc_stamp(now)
    out = dataclasses.replace(identity, **new)
    changed = any(getattr(out, k) != getattr(identity, k) for k in FACTS)
    return Observation(out, changed, tuple(filled), tuple(updated), ())


def match(identity: Identity, candidates: Iterable[Candidate], *, exclude: Iterable[str] = ()) -> Optional[Match]:
    """The recorded model at the pinned or last address, else its sole reply with all models read; skips exclude."""
    want = model_key(identity.model)
    blocked = {normalize_address(a) for a in exclude} - {''}
    pool = [c for c in candidates if c.ip not in blocked]
    if not want or not pool:
        return None
    for ip in dict.fromkeys(a for a in (identity.pinned_ip, identity.last_ip) if a):
        hit = next((c for c in pool if c.ip == ip and model_key(c.model) == want), None)
        if hit is not None:
            return Match(hit.ip, 'address')
    if any(not model_key(c.model) for c in pool):
        return None
    hits = [c for c in pool if model_key(c.model) == want]
    return Match(hits[0].ip, 'model') if len(hits) == 1 else None


def _model_text(frame) -> str:
    """The model text of a MOD reply; '' without a reply or for one that does not parse."""
    if frame is None:
        return ''
    try:
        return tp.parse_model(frame).strip()
    except ValueError:
        return ''


def _models(port: int, ips: list, timeout_s: float) -> dict:
    """Address to the model text read from each host that answered."""
    return {ip: _model_text(got.get('MOD')) for ip, got in discovery.query(ips, port, ('MOD',), timeout_s).items()}


def _no_match_text(candidates: tuple) -> str:
    shown = ', '.join(f'{c.ip} {c.model or MODEL_UNREAD}' for c in candidates[:5])
    more = f', {len(candidates) - 5} more' if len(candidates) > 5 else ''
    return f'no match among {len(candidates)} replies: {shown}{more}'


def configured_subnets(value) -> list:
    """discovery.subnets as a list: one string is one subnet, an empty or missing value is DEFAULT_SUBNETS."""
    if isinstance(value, str):
        value = [value]
    subnets = [str(s).strip() for s in (value or []) if str(s).strip()]
    return subnets or list(DEFAULT_SUBNETS)


def rediscover(identity: Identity, subnets=DEFAULT_SUBNETS, *, port: int = 5000, timeout_s: float = 0.3,
               read_timeout_s: float = READ_TIMEOUT_S, factory_ip: str = '',
               exclude: Iterable[str] = ()) -> Rediscovery:
    """Finds the recorded camera by VER sweep and MOD read; blocks up to timeout_s plus read_timeout_s."""
    if not identity.known:
        return Rediscovery('', '', (), 'identity empty, nothing to match')
    subnets = configured_subnets(subnets)
    extra = list(dict.fromkeys(a for a in (identity.last_ip, identity.pinned_ip,
                                           normalize_address(factory_ip)) if a))
    replies = discovery.sweep(subnets, port=port, timeout_s=timeout_s, extra_hosts=extra)
    if not replies:
        nets = [ipaddress.IPv4Network(s, strict=False) for s in subnets]
        outside = [a for a in extra if not any(ipaddress.IPv4Address(a) in n for n in nets)]
        return Rediscovery('', '', (), f'no reply on {", ".join(subnets + outside)} port {port}')
    exclude = list(exclude)
    blocked = {normalize_address(a) for a in exclude}
    candidates = [Candidate(ip, version=v) for ip, v in replies.items()]
    asked = [c.ip for c in candidates if c.ip not in blocked]
    if asked:
        models = _models(port, asked, read_timeout_s)
        candidates = [c._replace(model=models.get(c.ip, '')) for c in candidates]
    found = match(identity, candidates, exclude=exclude)
    if found is not None:
        return Rediscovery(found.ip, found.by, tuple(candidates), f'{found.ip}, matched by {found.by}')
    return Rediscovery('', '', tuple(candidates), _no_match_text(tuple(candidates)))


def adopt(identity: Identity, ip: str, now: Optional[float] = None) -> Identity:
    """The record with ip as last_ip and now as last_seen."""
    return dataclasses.replace(identity, last_ip=normalize_address(ip), last_seen=utc_stamp(now))


def pin_offer(identity: Identity, ip: str) -> str:
    """The pinned address the configuration page offers to write back to the camera at ip; '' when none differs."""
    pinned = identity.pinned_ip
    return pinned if pinned and pinned != normalize_address(ip) else ''


def identity_values(identity: Identity) -> dict:
    """The record as dotted camera file keys, the form a camera file write takes."""
    return {f'identity.{k}': v for k, v in identity.to_dict().items()}


# Model read on the control link, or on the separate link a profile names.


def model_link(profile, port: Optional[int] = None, kind: Optional[str] = None) -> tuple:
    """(kind, port) of the model read: the profile's model_read link, else the control link; () without a model read."""
    link = getattr(profile, 'model_read', None)
    if link:
        return str(link[0]), int(link[1])
    if 'MOD' in (getattr(profile, 'supports', None) or ()):
        return kind or profile.transport_kind, int(port or profile.port)
    return ()


def read_model(ip: str, link: tuple, timeout_s: float = READ_TIMEOUT_S) -> str:
    """The model reply at ip on link (kind, port), as given; '' without one."""
    if not link:
        return ''
    return _model_text(discovery.read(ip, link[1], tp.model_get(), timeout_s, kind=link[0]))


class Collision(NamedTuple):
    """Another camera answering at the address a camera file names."""

    name: str
    ip: str
    recorded: str
    model: str

    @property
    def text(self) -> str:
        return COLLISION_TEXT.format(model=self.model or 'another camera', ip=self.ip, name=self.name)

    def to_dict(self) -> dict:
        return {**self._asdict(), 'text': self.text}


def collision(name: str, identity: Identity, ip: str, *, model: str = '') -> Optional[Collision]:
    """The collision when the reply at ip names another model than the record of camera name."""
    seen = _text(model)
    if not _other_model(identity, seen):
        return None
    return Collision(name, normalize_address(ip) or str(ip), identity.model, seen)


class FollowOffer(NamedTuple):
    """A known camera found at another address than its camera file names."""

    name: str
    ip: str
    was: str
    by: str
    model: str

    @property
    def text(self) -> str:
        return FOLLOW_TEXT.format(name=self.name, ip=self.ip)

    def to_dict(self) -> dict:
        return {**self._asdict(), 'text': self.text}


def follow_offer(name: str, configured_ip: str, found: Rediscovery) -> Optional[FollowOffer]:
    """The offer to follow camera name to the address a sweep matched; None when it matched none or the same one."""
    ip = normalize_address(found.ip)
    if not ip or ip == normalize_address(configured_ip):
        return None
    hit = next((c for c in found.candidates if c.ip == ip), Candidate(ip))
    return FollowOffer(name, ip, normalize_address(configured_ip), found.by, hit.model)


def next_free_address(ip: str, taken) -> Optional[str]:
    """The first address after ip in its /24, wrapping, that is neither ip, nor taken, nor a vendor-reserved host."""
    try:
        net = ipaddress.IPv4Network(f'{ip}/24', strict=False)
        start = int(ipaddress.IPv4Address(ip))
    except (ValueError, TypeError):
        return None
    taken = set(taken) | discovery.RESERVED_HOSTS
    hosts = [str(a) for a in net.hosts()]
    at = next((i for i, a in enumerate(hosts) if int(ipaddress.IPv4Address(a)) > start), 0)
    return next((a for a in hosts[at:] + hosts[:at] if a not in taken and a != ip), None)


# Camera onboarding: one camera at a time leaves a shared address.


class OnboardingRefused(ValueError):
    """A refused onboarding request; the text is the line shown to the operator."""


class Reading(NamedTuple):
    """The distinct models that answered one address."""

    models: tuple = ()

    @property
    def units(self) -> int:
        return len(self.models)


def read_address(ip: str, port: int, timeout_s: float) -> Reading:
    """Every distinct model that answers a model read at ip over UDP within timeout_s."""
    got = discovery.query_all([ip], port, ('MOD',), timeout_s).get(ip, {})
    models: list = []
    for f in got.get('MOD', ()):
        text = _model_text(f)
        if text and model_key(text) not in {model_key(m) for m in models}:
            models.append(text)
    return Reading(tuple(models))


def sweep_address(ip: str, port: int, timeout_s: float) -> set:
    """Every address of the /24 of ip that answers a sweep."""
    net = ipaddress.IPv4Network(f'{ip}/24', strict=False)
    return set(discovery.sweep([str(net)], port=port, timeout_s=timeout_s))


def change_address(ip: str, new_ip: str, profile, **options):
    from . import address_change
    return address_change.change_address(ip, new_ip, profile, **options)


@dataclass
class OnboardingPorts:
    """Bridge callbacks for onboarding; change raises address_change.AddressChangeError on failure."""

    pause: Callable[[list], None]
    resume: Callable[[list], None]
    change: Callable[..., object] = change_address
    read: Callable[[str, int, float], Reading] = read_address
    sweep: Callable[[str, int, float], set] = sweep_address
    factory: tuple = ()


def _profile_ports(profile: str) -> tuple:
    """(file port, read port) of a model; the read port is its UDP model read link where it has one."""
    from . import profiles
    p = profiles.load_profile(profile)
    link = model_link(p)
    read = link[1] if link and link[0] == 'udp' else p.port
    return int(p.port), int(read)


class Onboarding:
    """Moves one camera off a shared address; mode 'new' creates its camera file, mode 'move' readdresses file name."""

    def __init__(self, store, ports: OnboardingPorts, ip: str, *, mode: str = 'new', name: str = '',
                 profile: str = '', new_ip: str = '', port: Optional[int] = None, read_port: Optional[int] = None,
                 timeout_s: float = 0.3, verify_s: Optional[float] = None, prefix: str = 'cam'):
        self.store = store
        self.ports = ports
        self.id = uuid.uuid4().hex[:12]
        self.mode = mode
        self.ip = normalize_address(ip)
        if not self.ip:
            raise OnboardingRefused(f'Address {ip!r} is not an IPv4 address. Enter an address such as 192.168.144.25.')
        if mode not in ('new', 'move'):
            raise OnboardingRefused(f'Onboarding mode {mode!r} unknown. Choose new or move.')
        self.timeout_s = float(timeout_s)
        self.verify_s = None if verify_s is None else float(verify_s)
        entries = list(store.list_cameras())
        self.held = [e.name for e in entries if e.ip == self.ip]
        self.record = Identity()
        if mode == 'move':
            entry = next((e for e in entries if e.name == name), None)
            if entry is None or entry.ip != self.ip:
                raise OnboardingRefused(f'No camera {name} configured at {self.ip}. Choose a camera on that address.')
            self.name = entry.name
            self.profile = profile or entry.profile
            self.port = int(entry.port if port is None else port)
            self.record = Identity.from_block(store.load_camera(entry.name))
        else:
            self.profile = profile or 'generic'
            self.port = port
        self._port_given = port is not None
        if self.port is None or read_port is None:
            try:
                file_port, own_read = _profile_ports(self.profile)
            except Exception:
                file_port, own_read = 5000, 5000
            self.port = file_port if self.port is None else int(self.port)
            read_port = own_read if read_port is None else read_port
        self.read_port = int(read_port)
        if new_ip:
            self.new_ip = normalize_address(new_ip)
            if not self.new_ip:
                raise OnboardingRefused(f'New address {new_ip!r} is not an IPv4 address. Enter an address such as '
                                        '192.168.144.25.')
        else:
            taken = {e.ip for e in entries} | {normalize_address(a) for a in ports.factory} | {self.ip}
            taken |= set(ports.sweep(self.ip, self.read_port, self.timeout_s))
            self.new_ip = next_free_address(self.ip, taken) or ''
            if not self.new_ip:
                raise OnboardingRefused(f'No free address in the subnet of {self.ip}. Remove a camera first.')
        if self.new_ip == self.ip and (mode == 'move' or self.held):
            raise OnboardingRefused(f'{self.ip} is held by {", ".join(self.held) or self.name}. '
                                    'Choose a free address.')
        holder = next((e.name for e in entries if e.ip == self.new_ip), None)
        if self.new_ip != self.ip and holder is not None:
            raise OnboardingRefused(f'{self.new_ip} is held by {holder}. Choose a free address.')
        if mode == 'new':
            self.name = name or f'{prefix}_{self.new_ip.rsplit(".", 1)[-1]}'
            from .config_store import name_error
            why = name_error(self.name)
            if why:
                raise OnboardingRefused(why)
            if self.name.casefold() in {e.name.casefold() for e in entries}:
                raise OnboardingRefused(f'Name {self.name} is held by another camera.')
        self.step = 'power_off'
        self.model = ''
        self.text = ''
        ports.pause(list(self.held))
        self.paused = list(self.held)

    def _power_off_text(self) -> str:
        if self.mode == 'move':
            return f'Power off every camera at {self.ip} except {self.name}.'
        return f'Power off every other camera at {self.ip}.'

    def as_dict(self) -> dict:
        return {'id': self.id, 'mode': self.mode, 'step': self.step, 'ip': self.ip, 'new_ip': self.new_ip,
                'name': self.name, 'profile': self.profile, 'paused': list(self.paused), 'model': self.model,
                'text': self.text}

    @property
    def finished(self) -> bool:
        return self.step in ('done', 'failed', 'cancelled')

    def _check_open(self) -> None:
        if self.finished:
            raise OnboardingRefused(f'Onboarding of {self.ip} ended. Start Add camera again.')

    def proceed(self) -> dict:
        """Reads the camera at ip once the operator powered the others off; confirm follows on one model."""
        self._check_open()
        got = self.ports.read(self.ip, self.read_port, self.timeout_s)
        self.step, self.model = 'power_off', ''
        if got.units == 0:
            self.text = f'No camera answers at {self.ip}. Power on the camera.'
            return self.as_dict()
        if got.units > 1:
            self.text = f'{got.units} cameras answer at {self.ip}. {self._power_off_text()}'
            return self.as_dict()
        model = got.models[0]
        if self.mode == 'move':
            if _other_model(self.record, model):
                self.text = f'The camera at {self.ip} is not {self.name}. {self._power_off_text()}'
                return self.as_dict()
        else:
            from . import profiles
            found = profiles.profile_for_model(model)
            if found != 'generic' and found != self.profile:
                self.profile = found
                if not self._port_given:
                    try:
                        self.port = _profile_ports(found)[0]
                    except Exception:
                        pass
        self.step, self.model = 'confirm', model
        self.text = ''
        return self.as_dict()

    def confirm(self, model: str = '') -> dict:
        """Moves the camera through the address change routine and writes its camera file; resumes the links."""
        from .address_change import AddressChangeError
        self._check_open()
        if self.step != 'confirm':
            raise OnboardingRefused(f'Camera at {self.ip} not read yet. Continue first.')
        if model_key(model) != model_key(self.model):
            self.step = 'power_off'
            self.text = f'Camera at {self.ip} changed. Read the camera again.'
            return self.as_dict()
        if self.new_ip != self.ip:
            window = {} if self.verify_s is None else {'verify_s': self.verify_s}
            try:
                self.ports.change(self.ip, self.new_ip, self.profile, model=self.model, port=self.port, **window)
            except AddressChangeError as e:
                return self._end('failed', str(e))
            except Exception as e:
                return self._end('failed', f'Address change to {self.new_ip} failed: {e}. '
                                           f'Check the camera at {self.ip}, then start Add camera again.')
        record = adopt(dataclasses.replace(self.record, model=self.model or self.record.model), self.new_ip)
        try:
            if self.mode == 'move':
                self.store.readdress(self.name, self.new_ip, self.port, extra=identity_values(record))
            else:
                self.store.create_camera(self.name, self.profile, self.new_ip, self.port,
                                         values=identity_values(record))
        except Exception as e:
            why = getattr(e, 'text', '') or str(e)
            return self._end('failed', f'Camera file of {self.name} not written: {why}. '
                                       f'Add the camera at {self.new_ip}.')
        if self.mode == 'move':
            return self._end('done', f'Power on the new camera and add it at {self.ip}.')
        return self._end('done', '')

    def cancel(self) -> dict:
        if self.finished:
            return self.as_dict()
        return self._end('cancelled', '')

    def _end(self, step: str, text: str) -> dict:
        self.step, self.text = step, text
        paused, self.paused = self.paused, []
        if paused:
            self.ports.resume(paused)
        return self.as_dict()


class OnboardingDesk:
    """The one onboarding of a running bridge; a second start while one is open is refused."""

    def __init__(self, store, ports: OnboardingPorts):
        self.store = store
        self.ports = ports
        self.lock = threading.Lock()
        self.current: Optional[Onboarding] = None

    def start(self, ip: str, **options) -> dict:
        """Opens an onboarding with the Onboarding options and returns its state."""
        with self.lock:
            if self.current is not None and not self.current.finished:
                raise OnboardingRefused(f'Add camera at {self.current.ip} still open. Finish or cancel it first.')
            self.current = Onboarding(self.store, self.ports, ip, **options)
            return self.current.as_dict()

    def _get(self, ident: str) -> Onboarding:
        cur = self.current
        if cur is None or cur.id != ident:
            raise OnboardingRefused('Add camera not open. Start Add camera again.')
        return cur

    def state(self) -> Optional[dict]:
        cur = self.current
        return cur.as_dict() if cur is not None else None

    def proceed(self, ident: str) -> dict:
        with self.lock:
            return self._get(ident).proceed()

    def confirm(self, ident: str, model: str = '') -> dict:
        with self.lock:
            return self._get(ident).confirm(model)

    def cancel(self, ident: str) -> dict:
        with self.lock:
            return self._get(ident).cancel()

    def close(self) -> None:
        """Cancels the open onboarding and resumes every paused link."""
        with self.lock:
            if self.current is not None:
                self.current.cancel()
