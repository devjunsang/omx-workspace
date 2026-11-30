# Ping only: no register writes, no torque, no motion.
import glob
from dynamixel_sdk import PortHandler, PacketHandler
pk = PacketHandler(2.0)
for path in sorted(glob.glob('/dev/serial/by-id/*OpenRB-150*')):
    print('==', path)
    port = PortHandler(path)
    try:
        if not (port.openPort() and port.setBaudRate(1000000)):
            print('  open failed'); continue
        found = {}
        for i in list(range(1, 7)) + list(range(11, 17)):
            for _ in range(3):
                model, res, err = pk.ping(port, i)
                if res == 0:
                    found[i] = (model, err); break
        for i, (m, e) in found.items(): print(f'  ID {i} model {m} error {e}')
        ids = set(found)
        print('  =>', 'LEADER' if ids == set(range(1,7)) else 'FOLLOWER' if ids == set(range(11,17)) else f'UNCLEAR {sorted(ids)}')
    except Exception as ex:
        print('  error:', ex)
    finally:
        try: port.closePort()
        except Exception: pass
