"""One SSH session per connected observer. Requests are serialized, with bounded waits."""
import json
from pathlib import Path
from queue import Empty, Queue
import re
import shlex
import subprocess
import threading

# Only the SSH reader needs a larger DDS socket for simultaneous RGB and depth.
_BOOT = """source /opt/ros/humble/setup.bash &&
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=34 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp &&
export LD_LIBRARY_PATH=/opt/lumos/lib:/opt/slam/apps/install/lib:$LD_LIBRARY_PATH &&
export PYTHONPATH=/opt/lumos/local/lib/python3.10/dist-packages:/opt/slam/apps/install/local/lib/python3.10/dist-packages:$PYTHONPATH &&
if [ -z "$CYCLONEDDS_URI" ]; then export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>40</MaxAutoParticipantIndex></Discovery><Internal><SocketReceiveBufferSize min="16MB"/></Internal></Domain></CycloneDDS>'; fi &&
exec python3 -Bu -c 'exec(input())'"""


class MosClient:
    def __init__(self, options):
        self.left_steps = options.get("left_joint_steps") is True
        self.right_steps = options.get("right_cartesian_steps") is True
        if self.left_steps and self.right_steps:
            raise ValueError("Arm only one side at a time")
        self.host = options.get("ssh_host", "mos")
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", self.host):
            raise ValueError("Invalid SSH alias")
        self.ssh = options.get("ssh_binary", "ssh")
        if self.ssh not in ("ssh", "ssh.exe"):
            raise ValueError("Expected ssh or ssh.exe")
        self.lock = threading.RLock()
        self.proc = None

    @property
    def connected(self):
        return self.proc is not None and self.proc.poll() is None

    def connect(self):
        with self.lock:
            if self.connected:
                return
            self.close()
            code = self._source()
            self.responses = Queue()
            self.proc = subprocess.Popen(
                [self.ssh, "-T", "-oBatchMode=yes", "-oStrictHostKeyChecking=yes",
                 "-oConnectTimeout=5", self.host, "docker exec -i lumos_dev bash -c " +
                 shlex.quote(_BOOT.replace("\n", " "))],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            threading.Thread(target=self._read, args=(self.proc.stdout, self.responses),
                             daemon=True).start()
            if self._exchange("exec(" + repr(code) + ")") != {"ready": True}:
                self.close()
                raise ConnectionError("MOS reader handshake failed")

    def _source(self):
        code = Path(__file__).with_name("mos_reader.py").read_text(encoding="utf-8")
        if self.left_steps:
            code = Path(__file__).with_name("mos_joint_action.py").read_text(encoding="utf-8") + "\n" + code
        if self.right_steps:
            joint = Path(__file__).with_name("mos_joint_action.py").read_text(encoding="utf-8")
            right = Path(__file__).with_name("mos_right_action.py").read_text(encoding="utf-8")
            code = "\n".join((joint, "del run_left_step", right, code))
        return Path(__file__).with_name("mos_observe.py").read_text(encoding="utf-8") + "\n" + code

    @staticmethod
    def _read(stream, responses):
        with stream:
            for line in stream:
                responses.put(line)
        responses.put(None)

    def _exchange(self, line):
        try:
            self.proc.stdin.write((line + "\n").encode())
            self.proc.stdin.flush()
            response = self.responses.get(timeout=15)
            if not response:
                raise ConnectionError("MOS SSH reader closed; check SSH, lumos_dev and ROS")
            return json.loads(response)
        except Empty as exc:
            self.close()
            raise TimeoutError("MOS SSH reader timed out") from exc
        except Exception:
            self.close()
            raise

    def request(self, op, **args):
        with self.lock:
            if not self.connected:
                raise ConnectionError("MOS observer is disconnected")
            result = self._exchange(json.dumps(dict(op=op, **args)))
            if "error" in result:
                raise RuntimeError(result["error"])
            return result["data"]

    def close(self):
        with self.lock:
            p, self.proc = self.proc, None
            if p:
                try:
                    p.stdin.close()
                except BrokenPipeError:
                    pass
                try:
                    p.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
