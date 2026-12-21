"""Loopback bridge + actual staging process; no ROS node or motion endpoint."""
import asyncio
import json
import os
from pathlib import Path
import pty
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"scripts"))
sys.path.insert(0,str(root/"ros2_robot/src/robot_bridge"))
from robot_bridge.ws_server import WsServer
from robot_bridge import protocol, trace_event as bridge_trace
from episode_trace import LAYOUT, TraceHub, RAWFILE, packet_ok
from collections import Counter

async def slow_send():
    emitted=[]
    server=WsServer("127.0.0.1",0,None)
    class Peer:
        remote_address=("127.0.0.1",1234)
        async def send(self,data):
            await asyncio.sleep(.035)
    peer=Peer(); server._clients.add(peer); server._recording_clients.add(peer)
    server._send_events[peer]=asyncio.Event()
    with patch("robot_bridge.ws_server.emit",side_effect=lambda *v:emitted.append(v)):
        worker=asyncio.create_task(server._send_loop(peer))
        for i in range(8):
            server._broadcast_soon("{}",True,i)
            await asyncio.sleep(.005)
        await asyncio.sleep(.10)
        worker.cancel()
        try: await worker
        except asyncio.CancelledError: pass
    sent={e[1] for e in emitted if e[0]=="sent"}
    overwritten={e[1] for e in emitted if e[0]=="overwrite"}
    assert sent|overwritten==set(range(8)) and not sent&overwritten and overwritten
    print("真实 WS 发送循环",sorted(sent),sorted(overwritten))

def recorder():
    hub=TraceHub(port=0)
    # The standalone test intercepts only this process and its child sender port.
    port=hub.sock.getsockname()[1]
    server=WsServer("127.0.0.1",0,None)
    import websockets
    # serve() with ephemeral port; save listener from the same WS implementation.
    async def start():
        server.listener=await websockets.serve(server._handler,"127.0.0.1",0,process_request=server._process_request)
    server._serve=start
    server.start()
    endpoint="ws://127.0.0.1:"+str(server.listener.sockets[0].getsockname()[1])
    with tempfile.TemporaryDirectory() as tmp:
        parent=Path(tmp);hub.begin(parent)
        master,slave=pty.openpty()
        code="import sys,trace_event;trace_event.PORT="+str(port)+";import record_openarm_fast_staging as r;sys.exit(r.main())"
        env=dict(os.environ,PYTHONPATH=str(root/"scripts"))
        proc=subprocess.Popen([sys.executable,"-c",code,"--ws-url",endpoint,"--root",str(parent/"out"),
                               "--task","RIGHT_PUSH_LOG"],env=env,stdin=slave,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        os.close(slave)
        try:
            with patch.object(bridge_trace,"PORT",port):
                deadline=time.monotonic()+12
                while not server._recording_clients and time.monotonic()<deadline: time.sleep(.02)
                assert server._recording_clients
                for seq in range(80):
                    ts=time.time_ns()
                    arm=dict(position=[0.]*8,joint_stamp_ns=[ts]*8)
                    action=dict(valid=True,left=[0.]*8,right=[0.]*8,recv_time=ts/1e9,
                                side_recv_time={"left":ts/1e9,"right":ts/1e9},side_stamp_ns={"left":ts,"right":ts})
                    server.broadcast(protocol.make_state(dict(left_arm=arm,right_arm=arm,teleop_action=action),seq))
                    time.sleep(.02)
                os.write(master,b"q")
                log=proc.communicate(timeout=10)[0]
                assert proc.returncode==0,log
            time.sleep(.05);hub.finish()
            events=[json.loads(line) for line in (parent/RAWFILE).read_text().splitlines()]
            assert all(packet_ok(e) for e in events)
            sets={name:{e[4] for e in events if e[0]==name} for name in ("sent","received","consumed","sample")}
            assert sets["sent"]==sets["received"]==sets["consumed"]==set(range(80)),sets
            assert sets["sample"]<sets["received"] and len(sets["sample"])>30
            print("模拟桥与实际录制子进程", {k:len(v) for k,v in sets.items()})
        finally:
            if proc.poll() is None:proc.kill();proc.wait()
            os.close(master);hub.close()
            server.stop()
if __name__=="__main__":
    asyncio.run(slow_send());recorder()
