"""Velocity PIDF (feed-forward) coefficients for a REV hub's motor loop.

Hub firmware 1.8 added a feed-forward term to the firmware's closed-loop
modes, and two commands to set and read it (DEKA functions 51 and 53; REV's
librhsp motor.c, FTC SDK LynxSetMotorPIDFControlLoopCoefficientsCommand).
The rhsp library on the Pis only knows the legacy PID commands (23, 24), so
the two are added to its command table here.

Coefficients are in the hub's units: output is +-32767 for full power, speed
is encoder counts/s. REV's recipe: F = 32767 / (counts/s at full power),
P = 0.1 F, I = 0.1 P, D = 0.
"""
import rhsp
from rhsp import catalogue

LEGACY_PID, PIDF = 0, 1
_Q16 = [{'name': n, 'bytes': 4, 'offset': 2 + 4 * k, 'signed': True, 'fixed_point': 'Q16'}
        for k, n in enumerate('pidf')]
_SET = {'name': 'SetMotorPIDFCoefficients', 'id': 0x1000 + 51, 'group': 'deka',
        'payload': [{'name': 'motorChannel', 'bytes': 1, 'offset': 0},
                    {'name': 'mode', 'bytes': 1, 'offset': 1}] + _Q16 +
                   [{'name': 'algorithm', 'bytes': 1, 'offset': 18}],
        'reply': {'kind': 'ack', 'command': 'ACK', 'id': 0x7F01}}
_GET = {'name': 'GetMotorPIDFCoefficients', 'id': 0x1000 + 53, 'group': 'deka',
        'payload': [{'name': 'motorChannel', 'bytes': 1, 'offset': 0},
                    {'name': 'mode', 'bytes': 1, 'offset': 1}],
        'reply': {'kind': 'response', 'command': 'GetMotorPIDFCoefficients_RSP', 'id': 0x8000 | (0x1000 + 53)}}
_RSP = {'name': 'GetMotorPIDFCoefficients_RSP', 'id': 0x8000 | (0x1000 + 53),
        'payload': [dict(f, offset=4 * k) for k, f in enumerate(_Q16)] +
                   [{'name': 'algorithm', 'bytes': 1, 'offset': 16}]}


def register():
    """Add the two commands to rhsp's table (once)."""
    for e in (_SET, _GET):
        if e['name'] not in catalogue.COMMANDS:
            catalogue.COMMANDS[e['name']] = catalogue.Command(
                name=e['name'], id=e['id'], group='deka', index=e['id'] - 0x1000,
                fields=catalogue._fields_from_payload(e['payload']), reply_kind=e['reply']['kind'],
                reply_id=e['reply']['id'], reply_name=e['reply']['command'], legacy=False, notes='')
    catalogue.RESPONSES_BY_ID.setdefault(_RSP['id'], catalogue.Response(
        name=_RSP['name'], id=_RSP['id'], fields=catalogue._fields_from_payload(_RSP['payload'])))


def _num(v, nbytes=4):
    if isinstance(v, (bytes, bytearray)):
        return int.from_bytes(v[:nbytes], 'little', signed=True)
    return v


def get_velocity_pidf(hub, channel):
    """(p, i, d, f, algorithm) of the velocity loop; algorithm 0 = legacy PID, 1 = PIDF."""
    register()
    r = hub.session.transaction('GetMotorPIDFCoefficients', dest=hub.address, motorChannel=channel,
                                mode=int(rhsp.ClosedLoopMode.VELOCITY))
    vals = []
    for k in 'pidf':
        v = r[k]
        vals.append(_num(v) / 65536.0 if isinstance(v, (bytes, bytearray)) else float(v))
    alg = r['algorithm']
    return (*vals, alg[0] if isinstance(alg, (bytes, bytearray)) else int(alg))


def set_velocity_pidf(hub, channel, p, i, d, f):
    register()
    hub.session.transaction('SetMotorPIDFCoefficients', dest=hub.address, motorChannel=channel,
                            mode=int(rhsp.ClosedLoopMode.VELOCITY), p=p, i=i, d=d, f=f, algorithm=PIDF)
