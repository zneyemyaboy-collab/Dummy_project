from source import *
import base64
src=ROOT/'src'
lib=PROJECT/'gripper_v4s_design/viewer_assets'
dat=json.loads((WORK/'evidence.json').read_text(encoding='utf8'))
tbl=''.join('<tr><td>%s</td><td>%.2f°</td><td>%.2f°</td><td>%.2f°</td></tr>'%(x['ack'][:8],x['pre'][1],x['post'][1],x['post'][2]) for x in dat['pairs'])
page=(src/'view.html').read_text(encoding='utf8')+'\n<script type="module">\n'+(src/'view.js').read_text(encoding='utf8')+'\n</script></body></html>'
page=page.replace('@PAIRS@',tbl).replace('@LICENSE@',(lib/'LICENSE').read_text(encoding='utf8')).replace('@DATA@',(WORK/'pack.b64').read_text()).replace('@THREE@',base64.b64encode((lib/'three.module.min.js').read_bytes()).decode())
(OUT/'Dummy-Dock-D1.html').write_text(page,encoding='utf8')
side=''
if (WORK/'side.png').exists():
    side=(src/'side_form.html').read_text(encoding='utf8').replace('@SIDE@',base64.b64encode((WORK/'side.png').read_bytes()).decode())
    (OUT/'D1-side-check.html').write_text(side,encoding='utf8')
print('offline file',len(page),'photo tool',len(side))
