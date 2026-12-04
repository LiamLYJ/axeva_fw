"""Captured-frame regression for the independent READ-only fault auditor."""
import importlib.util
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('audit',ROOT/'scripts/servo-status-audit.py')
audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
class StatusAuditTests(unittest.TestCase):
 def test_real_right_knee_fault_and_torque_off_fault_remain_visible(self):
  for frame,sid,address,count,index in [
   ('ffff17210201001d06f4010000e8032828000000011b0600001604511b0002001d060300a1',23,40,31,25),
   ('ffff0e030202ea',14,65,1,0)]:
   row=audit.decode(bytes.fromhex(frame),sid,count,audit.request(sid,address,count))
   self.assertEqual(row['status'],2);self.assertEqual(row['data'][index],2)
 def test_corruption_wrong_id_wrong_length_and_partial_frame_are_rejected(self):
  frame=bytes.fromhex('ffff0e030202ea');request=audit.request(14,65,1)
  for candidate in (frame[:-1],frame[:-1]+b'\x00'):
   self.assertIsNone(audit.decode(candidate,14,1,request))
  self.assertIsNone(audit.decode(frame,13,1,request));self.assertIsNone(audit.decode(frame,14,2,request))
 def test_echo_is_not_a_reply_and_noise_does_not_hide_a_real_fault(self):
  request=audit.request(14,56,2);self.assertIsNone(audit.decode(request,14,2,request))
  request=audit.request(14,65,1);row=audit.decode(b'noise'+request+bytes.fromhex('ffff0e030202ea'),14,1,request)
  self.assertEqual(row['status'],2)
 def test_only_fixed_read_requests_and_known_ids_are_available(self):
  for sid in audit.s.IDS:
   for a,n in ((40,31),(65,1),(56,2),(40,1)):
    packet=audit.request(sid,a,n);self.assertEqual(packet[4],2);self.assertEqual(sum(packet[2:])%256,255)
  for sid,a,n in ((254,40,31),(1,40,31),(23,31,2),(23,40,0),(23,40,255)):
   with self.assertRaises(AssertionError):audit.request(sid,a,n)
if __name__=='__main__':unittest.main()
