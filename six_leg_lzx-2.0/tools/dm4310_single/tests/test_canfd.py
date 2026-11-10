import ctypes as C
from pathlib import Path
import queue
import sys
import unittest
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from transport import USB2CANFD,_Rx
from protocol import register_request,register_reply
from canfd_setup import BRIDGE,write_rate_acknowledged

class CANFDTest(unittest.TestCase):
    def bus(self,fd):
        b=USB2CANFD.__new__(USB2CANFD);b.canfd=fd;b._closing=False
        b.frames=queue.Queue();b.feedback_id=6;b.overflow=False
        b.lib=Mock();b.device=C.c_void_p(200)
        return b
    def test_fd_transmit_sets_fd_and_brs_with_eight_byte_mit_payload(self):
        b=self.bus(True);b.send(1,bytes(range(8)))
        args=b.lib.dmcan_device_send_can.call_args.args
        self.assertEqual(args[1:8],(0,1,True,False,False,True,8))
        self.assertEqual(bytes(args[8]),bytes(range(8)))
    def test_fd_configuration_query_uses_classic_request(self):
        b=self.bus(True);b.send(0x7FF,bytes.fromhex('0100332300000000'))
        self.assertEqual(b.lib.dmcan_device_send_can.call_args.args[1:8],(0,0x7FF,False,False,False,False,8))
    def test_classic_transmit_stays_classic(self):
        b=self.bus(False);b.send(1,bytes(8))
        self.assertEqual(b.lib.dmcan_device_send_can.call_args.args[1:8],(0,1,False,False,False,False,8))
    def test_fd_receive_and_metadata_but_no_tx_echo(self):
        b=self.bus(True);rx=_Rx();rx.id_flags=6;rx.flags=0x85;rx.timestamp=123
        rx.payload[:8]=bytes.fromhex('117fff7ff7ff1a18')
        b._receive_callback(None,C.pointer(rx));f=b.receive()
        self.assertTrue(f.is_fd);self.assertTrue(f.brs)
        self.assertEqual(f.data.hex(),'117fff7ff7ff1a18')
        rx.flags=0x87;b._receive_callback(None,C.pointer(rx))
        self.assertIsNone(b.receive())
    def test_classic_transport_rejects_fd(self):
        b=self.bus(False);rx=_Rx();rx.id_flags=6;rx.flags=0x85
        b._receive_callback(None,C.pointer(rx));self.assertIsNone(b.receive())
    def test_can_br_is_readable_but_not_writable_via_general_codec(self):
        self.assertEqual(register_request(1,35).hex(),'0100332300000000')
        self.assertEqual(register_reply(bytes.fromhex('0100332304000000'),1,35),4)
        with self.assertRaises(ValueError):register_request(1,35,9)
    def test_explicit_migration_payload_has_no_enable_or_save(self):
        from transport import Frame
        import time
        m=Mock();m.motor_id=1;m.feedback_id=6
        m.bus.receive.side_effect=lambda timeout:Frame(6,bytes.fromhex('0100552309000000'),time.monotonic())
        self.assertEqual(write_rate_acknowledged(m,9),'0100552309000000')
        m.bus.send.assert_called_once_with(0x7FF,bytes.fromhex('0100552309000000'))
        m.read_register.assert_not_called()
    def test_wrong_rate_ack_aborts_before_adapter_or_flash(self):
        from transport import Frame
        import time
        m=Mock();m.motor_id=1;m.feedback_id=6
        m.bus.receive.side_effect=lambda timeout:Frame(6,bytes.fromhex('0100552304000000'),time.monotonic())
        with self.assertRaises(OSError):write_rate_acknowledged(m,9)
        self.assertEqual(m.bus.send.call_count,1)
    @unittest.skipUnless(BRIDGE.exists(),'build native/baud_bridge.cpp first')
    def test_compiled_packed_struct_abi_selftest(self):
        self.assertEqual(C.CDLL(str(BRIDGE)).dm_baud_bridge_selftest(),1)

if __name__=='__main__':unittest.main()
