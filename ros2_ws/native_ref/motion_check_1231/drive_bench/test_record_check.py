"""In-memory or temporary file tests only. No hardware."""
from pathlib import Path
import csv
import math
import struct
import sys
import tempfile
import unittest
import json
from unittest.mock import patch
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import record_check as rc

def write_csv(path,fields,rows):
    with path.open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f);w.writerow(fields);w.writerows(rows)

def row(t,j,cmd,body,source='ref'):
    return [t,'fixture',f'{(j<<7)|cmd:03X}',len(body),body.hex(),source]

def switch(t,on):
    return row(t,0,1,struct.pack('<II',int(on),0))

def target(t,a,q=None,cap=None):
    i=a-1;v=rc.CEILING[i] if cap is None else cap
    p=(rc.REST[i] if q is None else q)-rc.REST[i]
    return row(t,a,7,struct.pack('<ff',p*rc.SIGN[i]*rc.GEAR[i]/360,v*rc.GEAR[i]/360))

def feedback(t,a,q=None,arrived=1,source='drive'):
    i=a-1
    p=(rc.REST[i] if q is None else q)-rc.REST[i]
    return row(t,a,0x23,struct.pack('<fB3x',p*rc.SIGN[i]*rc.GEAR[i]/360,arrived),source)

def fixture(axes=range(1,7)):
    board=[switch(10_000,True)]
    sensors=[]
    for t in range(15_000,60_000,5000):
        for a in axes:
            board.extend([target(t,a),feedback(t+1000,a)])
    board.append(switch(60_000,False))
    for t in range(0,101_000,5000):
        for a in axes:
            sensors.append([t,a,rc.REST[a-1],int(t>=60_000),int(t>=70_000),5.0])
    return sorted(board,key=lambda x:x[0]),sensors

class Files(unittest.TestCase):
    def setUp(self):
        self.d=tempfile.TemporaryDirectory()
        self.p=Path(self.d.name)/'sample.csv'
        self.obs=Path(self.d.name)/'observations.csv'
    def tearDown(self):
        self.d.cleanup()
    def check(self,rows,obs=None,axes=(6,),sync=True):
        write_csv(self.p,rc.BUS_COLS,rows)
        if obs:write_csv(self.obs,rc.OBS_COLS,obs)
        result=rc.analyze(self.p,self.obs if obs else None,bool(obs and sync),axes,'synthetic')
        self.assertFalse(result['hardware_release'])
        return result
    def test_clean_never_authorizes(self):
        data=self.check(*fixture(),axes=(1,2,3,4,5,6))
        self.assertEqual(len(data['axes']),6)
        for a in data['axes'].values():
            self.assertEqual(a['errors'],[])
            self.assertEqual(a['ref_frames'],9)
            self.assertEqual(a['feedback'],9)
            self.assertEqual(a['first_delay_us'],5000)
            self.assertEqual(a['max_ref_gap_us'],5000)
            self.assertEqual(a['first_reply_us'],1000)
            self.assertAlmostEqual(a['measurement']['first_command_difference_deg'],0)
            self.assertEqual(a['measurement']['stop_intervals'][0]['recorded_isolation_delay_us'],10_000)
    def test_scope_and_sign(self):
        for j in range(1,7):
            a=self.check([switch(0,1),target(1000,j,rc.REST[j-1]+.004)],axes=(j,))['axes'][str(j)]
            self.assertAlmostEqual(a['first_goal'],rc.REST[j-1]+.004,places=5)
            self.assertAlmostEqual(a['first_cap_dps'],rc.CEILING[j-1],places=5)
    def test_unknown_queries_are_not_replies(self):
        rows=[switch(0,1),target(10,6),feedback(20,6,source='unknown'),feedback(21,6,source='ref')]
        a=self.check(rows)['axes']['6']
        self.assertEqual((a['ambiguous'],a['feedback']),(1,0))
        self.assertIn('缺可区分来源的位置反馈',a['errors'])
    def test_candump_log(self):
        p=self.p.with_suffix('.log')
        rows=[switch(1000000,True),target(1000050,6),feedback(1000150,6)]
        p.write_text(''.join(f"({x[0]/1e6:.6f}) can0 {x[2]}#{x[4]}\n" for x in rows),encoding='utf8')
        res=rc.analyze(p,expected_axes=[6])
        self.assertEqual(res['duration_us'],150)
        a=res['axes']['6']
        self.assertEqual((a['first_delay_us'],a['feedback'],a['ambiguous']),(50,0,1))
        self.assertIn('发送来源不明',a['errors'])
    def test_malformed(self):
        for line in ['(0.100) can0 001#R','(0.1) can0 000000AA#00','(0.1) can0 800#00',
                     '(0.1) can0 00A##FF','(0.1) can0 001#4','(0.1) can0 002#zz',
                     '(0.1000000) can0 001#00','(0.1) can0 001#000000000000000000','']:
            with self.subTest(line=line),self.assertRaises(ValueError):
                p=self.p.with_suffix('.log');p.write_text(line);rc.analyze(p)
        for rows in [[switch(2,1),switch(1,0)],[switch(1,1),row(99,6,7,b'x')],
                     [switch(0,1),feedback(2100,6,arrived=5)],[switch(0,1),target(12,6,math.nan)],
                     [switch(0,1),target(21,6,cap=math.inf)],[row(0,0,1,b'\x02'*8)],
                     [[1,'fake','FFF',1,'00','unknown']],[[1,'fake','001',7,'a0','unknown']]]:
            with self.subTest(rows=rows),self.assertRaises(ValueError):self.check(rows)
    def test_mixed_interfaces(self):
        rows=[switch(0,1),target(10,6)]
        rows[1][1]='second'
        with self.assertRaises(ValueError):self.check(rows)
    def test_post_stop_and_repeat(self):
        a=self.check([switch(0,1),switch(1500,1),switch(3000,0),target(3200,6)])['axes']['6']
        self.assertEqual((a['after_stop'],a['repeated']),(1,1))
        for term in ('重复使能','停止后仍有位置帧','无对应使能的位置帧'):
            self.assertIn(term,a['errors'])
    def test_overlimit_and_stale(self):
        a=self.check([switch(0,1),target(25000,6,cap=2),target(50000,6),feedback(50001,6,1),
                      target(80000,6),switch(106000,0)])['axes']['6']
        for term in ('速度字段超出候选限速或无效','位置帧超时或重号时间','首帧时效缺失或超限',
                     '反馈首帧超时','到位标志与最近目标存在偏差','位置反馈在发帧结束前中断','停止前位置输出空档'):
            self.assertIn(term,a['errors'])
    def test_isolation_and_displacement(self):
        rows,obs=fixture([6])
        obs[2][2]=-.75
        obs[-1][2]=.375
        a=self.check(rows,obs)['axes']['6']
        self.assertIn('起始角度超出原检查范围',a['errors'])
        self.assertIn('非承重轴首帧与使能前实测角度不一致',a['errors'])
        self.assertAlmostEqual(a['measurement']['stop_intervals'][0]['largest_observed_angle_change_deg'],.375)
        no=self.check(rows,obs,sync=False)['axes']['6']
        self.assertIsNone(no['measurement']['first_command_difference_deg'])
        self.assertIn('总线与测量时基未确认',no['errors'])
    def test_incomplete_stop(self):
        rows,obs=fixture([6])
        for r in obs:r[4]=0;r[5]=''
        a=self.check(rows,obs)['axes']['6']
        self.assertIn('隔离信号缺失或未保持',a['errors'])
        self.assertIn('负载数据不完整',a['errors'])
    def test_sensor_clock_tamper(self):
        rows,obs=fixture([6])
        obs[3][0]=obs[2][0]
        with self.assertRaises(ValueError):self.check(rows,obs)
        obs[3][0]=15000;obs[5][2]=float('nan')
        with self.assertRaises(ValueError):self.check(rows,obs)
    def test_source_file_change(self):
        with patch.object(rc,'digest',side_effect=['start','start','changed']),self.assertRaisesRegex(ValueError,'输入文件发生变化'):
            self.check([switch(0,1)])
    def test_existing_result_not_replaced(self):
        rows,_=fixture([6])
        write_csv(self.p,rc.BUS_COLS,rows)
        out=Path(self.d.name)/'report.json'
        out.write_text('preserved')
        import contextlib,io
        with patch.object(sys,'argv',['reader',str(self.p),'--out',str(out)]),contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            rc.main()
        self.assertEqual(out.read_text(),'preserved')

if __name__=='__main__':unittest.main()
