"""PX4 custom mode encoding (MAVLink HEARTBEAT.custom_mode)."""

MAIN = {1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 4: 'AUTO', 5: 'ACRO',
        6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'}
AUTO_SUB = {1: 'READY', 2: 'TAKEOFF', 3: 'LOITER', 4: 'MISSION', 5: 'RTL',
            6: 'LAND', 8: 'FOLLOW_TARGET', 9: 'PRECLAND'}
# Names used by sim_pilot / fault_inject -> (main, sub)
MODES = {'MANUAL': (1, 0), 'ALTCTL': (2, 0), 'POSCTL': (3, 0), 'OFFBOARD': (6, 0),
         'STABILIZED': (7, 0), 'TAKEOFF': (4, 2), 'HOLD': (4, 3), 'MISSION': (4, 4),
         'RTL': (4, 5), 'LAND': (4, 6)}
OFFBOARD = 'OFFBOARD'


def decode_mode(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    if main == 4:
        return 'AUTO.' + AUTO_SUB.get(sub, str(sub))
    return MAIN.get(main, f'UNKNOWN({main})')


def encode_mode(name):
    main, sub = MODES[name]
    return (sub << 24) | (main << 16)
