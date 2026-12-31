from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'native_ref'))
import live_bridge
if __name__=='__main__':
    live_bridge.LIVE_FEED_PATH=Path(__file__).resolve().with_name('original_feed.py')
    raise SystemExit(live_bridge.main())
