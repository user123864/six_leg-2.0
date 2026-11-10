import argparse
from contextlib import ExitStack
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import canfd_setup as setup
from protocol import State

class MigrationTest(unittest.TestCase):
    def run_case(self,fd_count=1,new_code=9,new_status=0,postsave_code=9):
        bus=Mock();bus.received_fd_count=fd_count;bus.received_classic_count=12
        motor=Mock();motor.bus=bus;motor.motor_id=1;motor.feedback_id=6
        codes=iter([4,new_code,postsave_code])
        params=dict(ESC_ID=1,MST_ID=6,CTRL_MODE=1,TIMEOUT=2000,PMAX=12.5,VMAX=30.,TMAX=10.,SW_VER=int.from_bytes(b'5017','little'),SUB_VER=ord('4'))
        motor.read_register.side_effect=lambda name:next(codes) if name=='CAN_BR' else params[name]
        motor.get_state.side_effect=[State(0,1,0,0,25,24,1),State(new_status,1,0,0,25,24,2),State(0,1,0,0,25,24,3)]
        motor.disable.return_value=State(0,1,0,0,25,24,1)
        args=argparse.Namespace(action='prepare-5m',sdk=Path('unused.so'),canfd=False,save=True)
        error=None
        with tempfile.TemporaryDirectory() as temp,ExitStack() as stack:
            stack.enter_context(patch.object(setup,'HERE',Path(temp)))
            stack.enter_context(patch.object(setup,'assert_idle'))
            stack.enter_context(patch.object(setup,'USB2CANFD',return_value=bus))
            stack.enter_context(patch.object(setup,'DM4310',return_value=motor))
            stack.enter_context(patch.object(setup,'read_baud',return_value=dict(canfd=False,can_baudrate=1000000,canfd_baudrate=0,can_sp=.75,canfd_sp=0)))
            stack.enter_context(patch.object(setup,'set_baud',return_value=dict(canfd=True,can_baudrate=1000000,canfd_baudrate=5000000)))
            stack.enter_context(patch.object(setup,'write_rate_acknowledged',return_value='ack'))
            stack.enter_context(patch('argparse.ArgumentParser.parse_args',return_value=args))
            stack.enter_context(patch.object(setup.time,'sleep'))
            stack.enter_context(patch('sys.stdout',io.StringIO()))
            try:setup.main()
            except Exception as e:error=e
        saves=[c.args for c in bus.send.call_args_list if len(c.args)>1 and c.args[0]==0x7FF and c.args[1][2]==0xAA]
        self.assertFalse(any(c.args[0]==1 and c.args[1]==bytes([255]*7+[0xFC]) for c in bus.send.call_args_list))
        return error,saves
    def test_verified_new_rate_saves_once(self):
        error,saves=self.run_case();self.assertIsNone(error);self.assertEqual(len(saves),1)
        self.assertEqual(saves[0][1],bytes.fromhex('0100aa0100000000'))
    def test_no_fd_reply_cannot_save(self):
        error,saves=self.run_case(fd_count=0);self.assertIsInstance(error,OSError);self.assertEqual(saves,[])
    def test_wrong_new_rate_cannot_save(self):
        error,saves=self.run_case(new_code=4);self.assertIsInstance(error,OSError);self.assertEqual(saves,[])
    def test_enabled_at_new_rate_cannot_save(self):
        error,saves=self.run_case(new_status=1);self.assertIsInstance(error,OSError);self.assertEqual(saves,[])
    def test_bad_readback_after_save_never_retries_flash(self):
        error,saves=self.run_case(postsave_code=4);self.assertIsInstance(error,OSError);self.assertEqual(len(saves),1)

if __name__=='__main__':unittest.main()
