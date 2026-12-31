"""Windows only. Enumerate first; only read frames if --test-ace and exactly one named Insta360 Ace webcam exists.
No serial, motion, network or recording functions. A direct capture test is experimental.
"""
from __future__ import annotations
import argparse,re,subprocess,shutil,sys

def executable():
    exe=shutil.which('ffmpeg')
    if exe:return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:raise SystemExit('未找到 ffmpeg 或 imageio_ffmpeg，未测试。')
def run(args,timeout=12):
    try:
        p=subprocess.run([executable(),'-hide_banner','-nostdin',*args],
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    except subprocess.TimeoutExpired:raise SystemExit('检测超时，已停止。')
    return p.returncode,p.stdout.decode('utf8','replace'),p.stderr.decode('utf8','replace')
def devices(log):
    return re.findall(r'"([^"\r\n]+)"\s*\(video\)',log)
def match(names):
    possible=[s for s in names if re.search(r'insta\s*360',s,re.I) and re.search('ace',s,re.I) and not re.search(r'virtual|obs',s,re.I)]
    return possible[0] if len(possible)==1 else None
def probe(args):
    code,data,err=run([*args,'-map','0:v:0','-an','-t','4','-frames:v','120','-vf','scale=96:54,format=gray','-f','framemd5','-'])
    # Hashing is only for frame change detection; images are not written to disk.
    rows=[s.split(',')[-1].strip() for s in data.splitlines() if s and s[0].isdigit() and ',' in s]
    if code or not rows:raise SystemExit('未读取到有效帧。检查授权、占用和兼容性，不能据此推断相机已离线。')
    fmt=[s.strip()[:160] for s in err.splitlines() if 'Video:' in s and 'Stream #' in s]
    print('输入格式',fmt[0] if fmt else '未解析')
    print('样本帧数',len(rows),'缩略帧校验值种数',len(set(rows)),'。没有保存图片、视频或音频。')
    print('画面变化不保证时间戳有效，帧数不能证明长期运行或自动恢复。')
    return len(rows)
def main():
    arg=argparse.ArgumentParser()
    g=arg.add_mutually_exclusive_group()
    g.add_argument('--test-ace',action='store_true',help='明确选择后才尝试读取匹配的唯一 Ace 摄像头')
    g.add_argument('--self-test',action='store_true',help='使用合成图像，不访问相机')
    a=arg.parse_args()
    if a.self_test:
        d=devices('"HD Camera" (video)\n"Insta360 Ace Pro 2" (video)\n"Mic" (audio)')
        assert match(d)=='Insta360 Ace Pro 2' and match(d+d) is None and match(d[:1]) is None
        assert probe(['-f','lavfi','-i','testsrc=size=320x240:rate=30'])==120
        return
    if sys.platform!='win32':raise SystemExit('设备枚举只适用于 Windows。')
    code,_,err=run(['-list_devices','true','-f','dshow','-i','dummy'])
    names=devices(err)
    print('DirectShow 视频输入',names or '未发现或无法枚举')
    pick=match(names)
    if not pick:print('没有唯一的、明确命名的 Insta360 Ace 视频输入。不尝试打开其他设备。')
    elif not a.test_ace:print('候选',pick,'。当前仅列设备，没有打开相机。')
    else:probe(['-f','dshow','-i','video='+pick])
if __name__=='__main__':main()
