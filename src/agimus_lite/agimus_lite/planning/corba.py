"""Lifecycle of the local HPP manipulation and bin-picking plugins."""
import subprocess
import time

from hpp.corbaserver.manipulation import Client, loadServerPlugin
from omniORB.CORBA import SystemException


class CorbaServer:
    def __init__(self):
        self.process = None
        self.start()

    def start(self):
        self.process = subprocess.Popen(["hppcorbaserver"])
        ready_deadline = time.monotonic() + 8
        try:
            while time.monotonic() < ready_deadline:
                if self.process.poll() is not None:
                    raise RuntimeError("HPP CORBA server exited during startup")
                try:
                    loadServerPlugin("corbaserver", "manipulation-corba.so")
                    loadServerPlugin("corbaserver", "bin_picking.so")
                    Client().problem.resetProblem()
                    return
                except SystemException:
                    time.sleep(0.1)
            raise RuntimeError("HPP CORBA server startup timed out")
        except BaseException:
            self.kill()
            raise

    def kill(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def restart(self):
        self.kill()
        self.start()
