#!/usr/bin/env python3
"""Cross-process execution v3 check. Starts only the synthetic loopback backend."""
import argparse
import os, pathlib, subprocess, tempfile, json, socket
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--binary", default=str(pathlib.Path(__file__).resolve().parents[2] / "target/debug/q1-execution-v3"))
binary = parser.parse_args().binary
with tempfile.TemporaryDirectory(prefix='q1-v3-cli-') as td:
    key=pathlib.Path(td)/'key'; key.write_bytes(os.urandom(32));key.chmod(0o600)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    addr=f'127.0.0.1:{port}'
    server=subprocess.Popen([binary,'mock-server','--bind',addr,'--key-file',str(key),'--ownership-lock',td+'/owner.lock','--run-for-ms','4000','--audit-file',td+'/runtime.jsonl'],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    try:
        ready=server.stderr.readline().strip()
        result=subprocess.run([binary,'mock-cycle','--server',addr,'--key-file',str(key)],capture_output=True,text=True,timeout=5)
        assert result.returncode==0,(result.returncode,result.stdout,result.stderr)
        rows=[json.loads(line) for line in result.stdout.splitlines()]
        assert rows[0]['receipt']['stage']=='sdk_published'
        assert rows[0]['observation']['source']=='synthetic'
        assert rows[1]['stopped'] is True and rows[1]['state']=='disarmed'
        server.terminate();assert server.wait(timeout=3)==0
        audit=[json.loads(line) for line in pathlib.Path(td+'/runtime.jsonl').read_text().splitlines()]
        assert any(row['event']=='sdk_return' and row.get('target',{}).get('policy_action') is not None for row in audit)
        assert any(row['event']=='stop_confirmation' and row['detail']['measured_stopped'] for row in audit)
        print(json.dumps({'scope':'synthetic_mock_only','authenticated_tcp':True,'sdk_published':rows[0]['receipt']['sequence'],'measured_mock_stop':rows[1]['stopped'],'graceful_sigterm_exit':server.returncode,'hardware_actions':False,'runtime_audit_records':len(audit)},sort_keys=True))
    finally:
        if server.poll() is None:server.kill();server.wait()
