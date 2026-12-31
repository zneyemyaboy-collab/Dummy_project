"""仅使用临时文件和合成数据，永远不申请硬件权限。"""
import json
import tempfile
import unittest
from pathlib import Path
from test_record_check import fixture,write_csv
import record_check as rc
import review_bench as rb

class Review(unittest.TestCase):
    def setUp(self):
        self.t=tempfile.TemporaryDirectory()
        self.folder=Path(self.t.name)
        data,meas=fixture([6])
        write_csv(self.folder/'capture.csv',rc.BUS_COLS,data)
        write_csv(self.folder/'sensor.csv',rc.OBS_COLS,meas)
    def tearDown(self):
        self.t.cleanup()
    def store(self,d):
        (self.folder/'session.json').write_text(json.dumps(d),encoding='utf8')
    def test_empty_templates_cannot_be_accepted(self):
        new=self.folder/'empty'
        rb.templates(new)
        with self.assertRaises(ValueError):rb.review(new)
    def test_missing_identity(self):
        data=rb.review(self.folder)
        self.assertTrue(data['metadata_notes'])
        self.assertFalse(data['hardware_release'])
        self.assertGreater(len(data['flagged_axes']),0)
    def test_no_clock_inference(self):
        self.store(dict(same_clock=True))
        with self.assertRaises(ValueError):rb.review(self.folder)
        self.store(dict(same_clock='false'))
        with self.assertRaises(ValueError):rb.review(self.folder)
    def test_invalid_axes(self):
        for axes in ([],[True],[1,1],[0],[7],[6.5],'all'):
            with self.assertRaises(ValueError):rb.verify_metadata(dict(axes=axes))
    def test_unknown_control_field(self):
        with self.assertRaises(ValueError):rb.verify_metadata(dict(hardware_release=True))
    def test_hash_unsupported(self):
        with self.assertRaises(ValueError):rb.verify_metadata(dict(drive_image_sha256={'1':'00'}))
        with self.assertRaises(ValueError):rb.verify_metadata(dict(axes=[1],drive_image_sha256={'2':'0'*64}))
    def test_missing_bytes_and_count(self):
        self.store(dict(axes=[6],drive_image_sha256={'6':'0'*64}))
        r=rb.review(self.folder)
        self.assertTrue(any('只读文件' in x for x in r['metadata_notes']))
        (self.folder/'J6.readback.bin').write_bytes(b'0')
        with self.assertRaises(ValueError):rb.review(self.folder)
    def test_oversight_always_required(self):
        b=self.folder/'J6.readback.bin'
        b.write_bytes(b'\0'*131072)
        self.store(dict(axes=[6],kind='field_record',time_alignment_evidence='synthetic',same_clock=True,
                  independent_sensor_record='synthetic',fixture_record='synthetic',
                  drive_image_sha256={'6':rc.digest(b)}))
        tmp=self.folder/'trials'
        r,a=rb.archive(self.folder,tmp)
        self.assertFalse(r['hardware_release'])
        self.assertTrue('人工核验' in r['verdict'])
        self.assertTrue((a/'结果.md').is_file())
        self.assertIn('仅分析文件',(a/'结果.md').read_text(encoding='utf8'))
        r,b2=rb.archive(self.folder,tmp)
        self.assertNotEqual(a,b2)
        b.write_bytes(b'x'*131072)
        with self.assertRaises(ValueError):rb.review(self.folder)
    def test_ambiguous_input(self):
        (self.folder/'capture.log').write_text('bad')
        with self.assertRaises(ValueError):rb.review(self.folder)
if __name__=='__main__':unittest.main()
