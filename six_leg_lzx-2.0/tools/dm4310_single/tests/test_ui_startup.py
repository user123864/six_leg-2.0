import errno
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ui_server


class UIStartupTest(unittest.TestCase):
    def launch_occupied(self, state, args=None, error=None):
        out, err = io.StringIO(), io.StringIO()
        with patch('ui_server.ThreadingHTTPServer', side_effect=error or OSError(errno.EADDRINUSE, 'in use')), \
             patch('ui_server.existing_ui', return_value=state), \
             patch('ui_server.MotorController') as controller, \
             patch('ui_server.sys.stdout', out), patch('ui_server.sys.stderr', err):
            code = ui_server.main(args or [])
        controller.assert_not_called()
        return code, out.getvalue(), err.getvalue()

    def test_repeated_launch_reuses_real_service_without_starting_controller(self):
        code, out, err = self.launch_occupied({'demo': False})
        self.assertEqual(code, 0)
        self.assertIn('已在运行', out)
        self.assertIn('http://127.0.0.1:8765', out)
        self.assertEqual(err, '')

    def test_mode_mismatch_is_not_reported_as_requested_mode(self):
        code, out, err = self.launch_occupied({'demo': True})
        self.assertEqual(code, 1)
        self.assertIn('模拟', out)
        self.assertIn('模式不一致', err)

    def test_other_service_gets_friendly_port_error(self):
        code, out, err = self.launch_occupied(None)
        self.assertEqual(code, 1)
        self.assertIn('被其他程序占用', err)
        self.assertNotIn('Traceback', out + err)

    def test_fd_request_cannot_reuse_a_classic_service(self):
        code, out, err = self.launch_occupied({'demo':False,'bus_mode':'classic_1m'}, ['--canfd'])
        self.assertEqual(code,1)
        self.assertIn('CAN FD',err)

    def test_classic_request_cannot_reuse_an_fd_service(self):
        code, out, err = self.launch_occupied({'demo':False,'bus_mode':'canfd_1m_5m'})
        self.assertEqual(code,1)
        self.assertIn('CAN FD',err)

    def test_other_bind_failure_gets_friendly_error(self):
        code, out, err = self.launch_occupied(None, error=OSError(errno.EACCES, 'denied'))
        self.assertEqual(code, 1)
        self.assertIn('无法启动', err)
        self.assertNotIn('Traceback', out + err)


if __name__ == '__main__':
    unittest.main()
