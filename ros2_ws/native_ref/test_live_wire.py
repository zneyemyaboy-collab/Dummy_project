"""Offline USB binary framing, compatibility and teardown checks."""
import base64
import io
import json
import struct
import unittest
from unittest import mock
from dummy_driver import live_wire as wire
from dummy_driver.camera_pair import BadFrameError, parse_frame_dict
import live_feed
import test_live_usb as fixtures

JPEG = b'\xff\xd8\xff\xe0\x00\x10JFIF\x00\r\n\x1aDOB1\xff\xd9'
IMG = dict(name='cam_top', seq=71, received_ns=1337, sent_ns=1200)
JOINT = dict(name='joints',seq=4,received_ns=1330,enabled=False)


class Fragmented(io.BytesIO):
    def read(self, n=-1):
        return super().read(min(n, 3))

    def write(self, data):
        return super().write(data[:5])


class LiveWireTests(unittest.TestCase):
    def test_roundtrip_short_writes_partial_reads_end(self):
        out = Fragmented()
        writer = live_feed.BoundedJsonlWriter(out, binary=True)
        self.assertTrue(writer.enqueue(dict(IMG,jpeg_bytes=JPEG)))
        self.assertTrue(writer.enqueue(JOINT))
        writer.close()
        writer.close()
        self.assertFalse(writer.broken)
        self.assertFalse(writer.enqueue(JOINT))
        self.assertEqual((writer.written,writer.dropped),(2,0))
        out.seek(0)
        a,b,end = list(wire.blocks(out))
        self.assertEqual(a,dict(IMG,jpeg_bytes=JPEG))
        self.assertEqual(b,JOINT)
        self.assertIsNone(end)
        raw = parse_frame_dict(a)
        legacy = parse_frame_dict(dict(IMG,jpeg_b64=base64.b64encode(JPEG).decode()))
        self.assertEqual(raw,legacy)
        with self.assertRaises(BadFrameError):
            parse_frame_dict(dict(IMG,jpeg_bytes=b'not an image'))

    def test_abort_and_short_writes_must_not_report_success(self):
        out = io.BytesIO()
        writer = live_feed.BoundedJsonlWriter(out, binary=True)
        writer.close(drain=False)
        self.assertEqual(out.getvalue(),b'')
        stalled = mock.Mock()
        stalled.write.return_value = 0
        writer = live_feed.BoundedJsonlWriter(stalled, binary=True)
        writer.enqueue(JOINT)
        writer.close()
        self.assertTrue(writer.broken)
        self.assertEqual(writer.written,0)

    def test_empty_truncated_oversized_or_trailing_data_fails_closed(self):
        packet = wire.encode_block(IMG,JPEG)
        for n in range(len(packet)+1):
            with self.assertRaises(wire.WireError):
                list(wire.blocks(Fragmented(packet[:n])))
        for chunk in [wire.END+b'X', b'X'+packet[1:],wire.END+wire.END,
                      struct.pack("!4sII",b"DOB1",wire.MAX_META+1,0),
                      struct.pack("!4sII",b"DOB1",1,wire.MAX_BODY+1),
                      struct.pack("!4sII",b"DOB1",0,5)]:
            with self.assertRaises(wire.WireError):
                list(wire.blocks(io.BytesIO(chunk)))
        for meta in (b'{',b'\xff',b'[]',b'{}',b'{"name":"cam_top"}',
                     b'{"name":"joints","jpeg_b64":"invalid"}'):
            with self.assertRaises(wire.WireError):
                list(wire.blocks(io.BytesIO(struct.pack('!4sII',b'DOB1',len(meta),0)+meta+wire.END)))

    def test_forbidden_payloads(self):
        for meta,body in [(dict(IMG,jpeg_bytes=b'A'),JPEG),(dict(IMG,jpeg_b64='B'),JPEG),
                          (dict(name='command'),b''),(IMG,b''),(JOINT,JPEG),
                          (IMG,b'X'*(wire.MAX_BODY+1)),(dict(JOINT,pad=' '*wire.MAX_META),b'')]:
            with self.assertRaises(wire.WireError):
                wire.encode_block(meta,body)

    def test_usb_binary_accepts_fake_hub_and_preserves_read_only(self):
        clock = fixtures.FakeClock()
        hub = fixtures.FakeDualUsbHubWithKwargStop(
            fixtures._make_seq_frames('top',4,9_000_000_000),
            fixtures._make_seq_frames('wrist',3,9_010_000_000))
        arm = fixtures.FakeArmDevice([fixtures.FakeSnapshot()])
        out,err = io.BytesIO(),io.StringIO()
        rc = live_feed.main(['--live','--seconds','0.2','--wrist-transport','usb','--wire-format','binary'],
                deps=live_feed.HardwareDeps(fixtures._make_dual_ports,lambda **kw:hub,lambda:arm),
                stdout=out,stderr=err,clock_ns=clock.clock_ns,sleep_fn=clock.sleep)
        self.assertEqual(rc,0,err.getvalue())
        rows = list(wire.blocks(Fragmented(out.getvalue())))
        self.assertIsNone(rows.pop())
        self.assertEqual([r['seq'] for r in rows if r['name']=='cam_top'],[1,2,3,4])
        self.assertEqual([r['seq'] for r in rows if r['name']=='cam_wrist'],[1,2,3])
        self.assertTrue(all('jpeg_b64' not in r for r in rows))
        self.assertTrue(any(r.get('jpeg_bytes')==b'\xff\xd8wrist-1' for r in rows))
        self.assertEqual(json.loads(err.getvalue())['status'],'ok')
        self.assertEqual(hub.stop_calls,[True])
        self.assertTrue(set(arm.calls) <= {'power','snapshot'})

    def test_wire_and_pairing_switches_and_legacy_preflight(self):
        bridge = fixtures._import_live_bridge()
        for args,binary,early in [({},True,True),({'exact_pairing':True},True,False),
                                  ({'wire_format':'json'},False,False)]:
            with mock.patch.object(bridge,'preflight_remote_node',return_value=True) as pre, \
                    mock.patch.object(bridge.subprocess,'Popen') as proc:
                proc.return_value.poll.return_value = proc.return_value.wait.return_value = 0
                proc.return_value.returncode = 0
                self.assertEqual(bridge.run_bridge(seconds=5,observe_stationary_enabled=False,
                                                   wrist_transport='usb',**args),0)
                pre.assert_called_once_with(binary=binary)
                feed,remote = [call.args[0] for call in proc.call_args_list]
                self.assertEqual('binary' in feed,binary)
                self.assertNotIn('--observe-stationary-enabled',feed)
                self.assertEqual('wire_format:=binary' in remote[-1],binary)
                self.assertEqual('early_skew_ms:=' in remote[-1],early)
        with mock.patch.object(bridge,'preflight_remote_node',return_value=False), \
                mock.patch.object(bridge.subprocess,'Popen') as proc:
            self.assertNotEqual(bridge.run_bridge(seconds=5,observe_stationary_enabled=False,
                                                  wrist_transport='usb'),0)
            proc.assert_not_called()

    def test_single_gap_only_same_history_fresh_and_in_order(self):
        def frame(i):
            return fixtures.FakeFrame("cam_top", i, JPEG, (33*i+5)*10**6, 33*i*10**6)
        first, middle, newest = map(frame,(1,2,3))
        diag = live_feed._CameraDiagTracker()
        diag.record(1,first.received_ns,first.sent_ns,len(JPEG))
        lookup = live_feed._recent_usb_gap_frame
        fake = mock.Mock()
        fake.history.return_value=(first,middle,newest)
        self.assertIs(lookup(fake,newest,diag,105_000_000), middle)
        self.assertIsNone(lookup(fake,newest,diag,116_000_001))
        self.assertIsNone(lookup(fake,frame(3),diag,105_000_000))
        self.assertIsNone(lookup(fake,frame(4),diag,105_000_000))
        self.assertIsNone(lookup(object(),newest,diag,105_000_000))
        fake.history.return_value=(first,newest)
        self.assertIsNone(lookup(fake,newest,diag,105_000_000))
        for bad in (fixtures.FakeFrame("cam_wrist",2,JPEG,71_000_000,66_000_000),
                    fixtures.FakeFrame("cam_top",2,JPEG,71_000_000,None),
                    fixtures.FakeFrame("cam_top",2,JPEG,71_000_000,83_000_000),
                    fixtures.FakeFrame("cam_top",2,JPEG,37_000_000,30_000_000)):
            fake.history.return_value=(first,bad,newest)
            self.assertIsNone(lookup(fake,newest,diag,105_000_000))

    def test_usb_binary_sends_original_history_once_json_remains_latest_only(self):
        for mode in ('binary','json'):
            clock = fixtures.FakeClock()
            arm = fixtures.FakeArmDevice([fixtures.FakeSnapshot()])
            hub = fixtures.FakeDualUsbHubWithKwargStop([],fixtures._make_seq_frames('wrist',3,9_010_000_000))
            history = []
            def latest():
                if not history:
                    start = clock.clock_ns() - 71_000_000
                    for idx,offset in enumerate((0,33,66),1):
                        sent = start + offset*1_000_000
                        history.append(fixtures.FakeFrame('cam_top',idx,JPEG[:4]+bytes([idx])+JPEG[4:],sent+1_000_000,sent))
                    return history[0]
                return history[-1]
            hub.top_client.latest = latest
            hub.top_client.history = lambda:tuple(history)
            out = io.BytesIO() if mode=='binary' else io.StringIO()
            err = io.StringIO()
            rc = live_feed.main(['--live','--seconds','0.2','--wrist-transport','usb','--wire-format',mode],
                    deps=live_feed.HardwareDeps(fixtures._make_dual_ports,lambda **kw:hub,lambda:arm),
                    stdout=out,stderr=err,clock_ns=clock.clock_ns,sleep_fn=clock.sleep)
            self.assertEqual(rc,0,err.getvalue())
            stats = json.loads(err.getvalue())['diagnostics']['cam_top']
            if mode=='binary':
                rows = [v for v in wire.blocks(io.BytesIO(out.getvalue())) if v and v['name']=='cam_top']
                self.assertEqual([r['seq'] for r in rows],[1,2,3])
                self.assertEqual(rows[1]['jpeg_bytes'],history[1].jpeg)
                self.assertEqual(rows[1]['sent_ns'],history[1].sent_ns)
                self.assertEqual(rows[1]['received_ns'],history[1].received_ns)
                self.assertEqual((stats['missed_seq'],stats['recovered_from_history']),(0,1))
            else:
                self.assertEqual((stats['missed_seq'],stats['recovered_from_history']),(1,0))
                rows = map(json.loads,out.getvalue().splitlines())
                self.assertEqual([r['seq'] for r in rows if r['name']=='cam_top'],[1,3])
