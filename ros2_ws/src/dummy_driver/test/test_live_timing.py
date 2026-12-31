"""Offline regression checks for live latency adjustments. No ROS or USB."""
import unittest
from dummy_driver.relay_age import RelayAgeFilter
from dummy_driver.send_pair import SendTimeCameraPairer
from dummy_driver.fusion import CameraJointFuser

MS = 1_000_000


def frame(seq, t, name="cam_top", latency=1):
    return dict(name=name, seq=seq, sent_ns=t * MS, received_ns=(t+latency) * MS,
                jpeg_bytes=b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\xff\xd9")


def joint(seq, t):
    return dict(name="joints", seq=seq, received_ns=t * MS, q_deg=[float(seq)]*6,
                enabled=False, state=0, fault=0, age_ms=4, rtt_ms=2.1)


def prime(pairer):
    for i in range(1, 5):
        pairer.push_dict(frame(i, i*33))


class LiveTimingTest(unittest.TestCase):
    def test_exact_by_default_and_explicit_low_delay(self):
        exact = SendTimeCameraPairer()
        fast = SendTimeCameraPairer(early_skew_ms=14)
        for stream in (exact, fast):
            prime(stream)
        self.assertEqual(exact.push_dict(frame(1, 146, "cam_wrist")), [])
        (early,) = fast.push_dict(frame(1, 146, "cam_wrist"))
        (reference,) = exact.push_dict(frame(5, 165))
        self.assertEqual(early.cam_top.seq, reference.cam_top.seq)
        self.assertTrue(early.committed_early)
        self.assertFalse(reference.committed_early)
        self.assertEqual(early.send_skew_ms, 14)
        self.assertEqual(early.mid_ns, 139*MS)
        self.assertEqual(fast.push_dict(frame(5, 165)), [])
        self.assertEqual(fast.flush(), [])

    def test_unstable_or_insufficient_history_disables_early_commit(self):
        for records in ([(1,33),(2,66),(3,99)], [(1,33),(2,66),(3,99),(5,132)],
                        [(1,33),(2,66),(3,99),(4,127)],[(1,33),(2,66),(3,99),(4,141)]):
            stream = SendTimeCameraPairer(early_skew_ms=14)
            for seq,t in records:
                stream.push_dict(frame(seq,t))
            self.assertEqual(stream.push_dict(frame(1, t+5, "cam_wrist")), [])
            (tail,) = stream.flush()
            self.assertFalse(tail.committed_early)

    def test_large_skew_or_stale_frame_cannot_take_fast_path(self):
        stream = SendTimeCameraPairer(early_skew_ms=14)
        prime(stream)
        self.assertFalse(stream.push_dict(frame(1,147,"cam_wrist")))
        self.assertFalse(stream.push_dict(frame(5,165))[0].committed_early)
        self.assertFalse(stream.push_dict(frame(2,170,"cam_wrist",latency=201)))
        self.assertFalse(stream.flush())
        for value in (-1, 15.1, float("nan"), True):
            with self.assertRaises(ValueError):
                SendTimeCameraPairer(early_skew_ms=value)

    def test_fuser_still_waits_for_right_joint_and_discloses_early_match(self):
        stream = CameraJointFuser(pair_basis="sent", early_skew_ms=14)
        prime(stream)
        stream.push_dict(joint(1,125))
        self.assertFalse(stream.push_dict(frame(1,138,"cam_wrist")).fused_pairs)
        (result,) = stream.push_dict(joint(2,145)).fused_pairs
        meta = result.to_metadata_dict()
        self.assertEqual(meta["q_deg"], [1.5]*6)
        self.assertTrue(meta["committed_early"])
        self.assertFalse(meta["execution_allowed"] or meta["enabled"] or meta["hardware_synced"])
        self.assertEqual(meta["pairing_mode"],"software_sent_time_nearest_available")
        self.assertNotIn("jpeg", str(meta))

    def test_staleness_at_publish_does_not_rebase_or_charge_input(self):
        guard = RelayAgeFilter(max_relay_delay_ms=200)
        self.assertFalse(guard.expired_at_publish(10*MS,now_ns=4000*MS))
        self.assertTrue(guard.check_record(joint(1,3000),now_ns=100*MS).keep)
        self.assertFalse(guard.expired_at_publish(3010*MS,now_ns=310*MS))
        self.assertTrue(guard.expired_at_publish(3010*MS,now_ns=310*MS+1))
        self.assertEqual(guard.dropped_count,0)
        self.assertEqual(guard.min_delta_ns,-2900*MS)
        bypass = RelayAgeFilter(max_relay_delay_ms=0)
        bypass.check_record(joint(1,20),now_ns=0)
        self.assertFalse(bypass.expired_at_publish(20*MS,now_ns=9000*MS))
