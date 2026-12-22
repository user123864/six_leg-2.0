import copy
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

import configure_watchdogs as config


def fixture():
    motors, baseline = [], {}
    for i in range(18):
        motor = {"joint":"joint_"+str(i),"bus":"left" if i<9 else "right","command_id":i%9+1,"feedback_id":i%9+22}
        parameters={k:{"value":v} for k,v in {"ESC_ID":motor["command_id"],"MST_ID":motor["feedback_id"],
            "CTRL_MODE":1,"SW_VER":1,"SUB_VER":1,"CAN_BR":9,"PMAX":12.5,"VMAX":30.,"TMAX":10.,"TIMEOUT":0}.items()}
        motors.append(motor);baseline[motor["joint"]]={"parameters":parameters}
    return motors,baseline


class IO:
    def __init__(self, baseline):
        self.params={name:copy.deepcopy(row["parameters"]) for name,row in baseline.items()}
        self.saved=[];self.allowed=False;self.fail=None
    def parameters(self,motor):return copy.deepcopy(self.params[motor["joint"]])
    def state(self,*_args):return {"firmware_interpretation":{"auto":"disabled"}}
    def set(self,motor,value):
        if motor["joint"]==self.fail and value==2000:raise RuntimeError("write failed")
        self.params[motor["joint"]]["TIMEOUT"]["value"]=value
    def allow_save(self):
        assert all(p["TIMEOUT"]["value"]==2000 for p in self.params.values())
        self.allowed=True
    def save(self,motor):
        assert self.allowed
        self.saved.append(motor["joint"]);return True


class ConfigureTests(unittest.TestCase):
    def test_stages_every_motor_before_first_save(self):
        motors,baseline=fixture();io=IO(baseline)
        report={"before":{},"staged":{},"saved":[],"after":{}}
        config.apply(io,motors,baseline,report,lambda:None,True)
        self.assertTrue(report["passed"]);self.assertEqual(len(io.saved),18)
        self.assertTrue(all(row["parameters"]["TIMEOUT"]["value"]==2000 for row in report["after"].values()))
    def test_staging_failure_restores_original_without_flash(self):
        motors,baseline=fixture();io=IO(baseline);io.fail="joint_3"
        report={"before":{},"staged":{},"saved":[],"after":{}}
        with self.assertRaises(RuntimeError):config.apply(io,motors,baseline,report,lambda:None,True)
        self.assertFalse(io.saved)
        self.assertTrue(all(p["TIMEOUT"]["value"]==0 for p in io.params.values()))
    def test_whitelist_cannot_enable_zero_change_ids_or_save_early(self):
        motors,baseline=fixture();rows=[{**m,**baseline[m["joint"]]} for m in motors]
        raw=mock.Mock()
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory)/"journal").open("w") as journal:
                bus=config.ConfigBus(raw,rows,journal)
                frames=[config.FRAME.pack(1,8,b"\xff"*7+bytes((op,))) for op in (0xFC,0xFD,0xFE)]
                for opcode,rid,value in ((0x55,8,2),(0xAA,1,0),(0x55,9,12345)):
                    frames.append(config.FRAME.pack(0x7FF,8,struct.pack("<HBBI",1,opcode,rid,value)))
                for frame in frames:
                    with self.assertRaises(ValueError):bus.sendall(frame)
        raw.sendall.assert_not_called()


if __name__=="__main__":unittest.main()
