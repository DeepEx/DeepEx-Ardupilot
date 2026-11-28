"""Default-target selection: configured id absent, controller re-flashed with a new CAN id, manual pin."""
import os, socket, threading, time, random, sys, types
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import vesc_can_tcp_bridge as vb
from test_bridge import FakeVesc  # noqa: E402  (importing test_bridge does not run its main)

ch = vb.Bridge.choose_target
assert ch(1, [1, 2, 3]) == 1
assert ch(1, []) == 1
assert ch(1, [2, 3, 121]) == 2
assert ch(1, [2, 3, 121], {1, 2, 3}) == 121
assert ch(1, [2, 3], {1, 2, 3}) == 2
print('choose_target rules: OK')

a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
fv = FakeVesc(b, ids=[2, 3, 4]); threading.Thread(target=fv.run, daemon=True).start()
port = random.randint(40000, 50000)
args = types.SimpleNamespace(iface='fake', port=port, target=1, bridge_id=120, quiet_s=0.3)
br = vb.Bridge(a, 'fake', args); threading.Thread(target=br.run, daemon=True).start()
time.sleep(0.6)


def conn():
    c = socket.create_connection(('127.0.0.1', port)); c.settimeout(3); return c


def req(c, p):
    c.sendall(vb.frame_packet(p)); d = vb.PacketDecoder(); t = time.time()
    while time.time() - t < 3:
        out = d.feed(c.recv(65536))
        if out:
            return out[0]


c = conn()
assert req(c, bytes([0])) == bytes([0, 6, 5, 2]); print('configured id 1 absent -> connects to lowest id 2: OK')
assert req(c, bytes([62])) == bytes([62, 2, 3, 4])
# id 3 is re-flashed and restarts as 121 while VESC Tool stays connected and reconnects
fv.set_ids([2, 4, 121]); time.sleep(vb.TARGET_SILENT_S + 0.2)
br.current_target = 3                     # VESC Tool was talking to the controller being flashed
br.last_target_reply = 0.0
assert req(c, bytes([0])) == bytes([0, 6, 5, 121]); print('re-flashed controller 3 -> 121 picked as new id: OK')
br.set_target(4)
assert req(c, bytes([0])) == bytes([0, 6, 5, 4]) and br.status()['target_mode'] == 'manual'; print('manual pin to 4: OK')
br.set_target(None)
assert br.status()['target_mode'] == 'auto'
try:
    br.set_target(120); raise SystemExit('bridge id accepted')
except ValueError:
    print('bridge id refused as target: OK')
assert req(c, bytes([34, 2, 0])) == bytes([0, 6, 5, 2]); print('FORWARD_CAN unchanged: OK')
c.close()
