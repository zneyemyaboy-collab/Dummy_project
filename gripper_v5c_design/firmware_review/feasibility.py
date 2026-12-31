"""Boundary cases from the chosen B05 geometry. Never use these as an actual motor rating."""
import math,re,hashlib,json,csv,itertools
from pathlib import Path
D=Path(__file__).resolve().parent;P=D.parent;V=P/'work/source_audit';G=D/'guarded'
def get(f):return json.loads(f.read_text('utf8'))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def write(f,data):f.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n','utf8')
def mem(report):
    loc=V/report['scratch']
    mp=(loc/'work/ref-build/Core-STM32F4-fw.map').read_text('utf8',errors='replace')
    area=mp[mp.index('\n.ccmram '):].split('_eccmram',1)[0]
    assert 'ucHeap' in area and '0x10000 ' in area
    txt=(loc/'work/logs/build-ref.txt').read_text('utf8',errors='replace')
    N=lambda tag:int(re.search(r'(?m)^\s*'+tag+r':\s+(\d+)\s+B ',txt)[1])
    assert N('FLASH')==report['image']['bytes']
    return dict(FLASH_bytes=N('FLASH'),RAM_bytes=N('RAM'),CCMRAM_reservation='65536 bytes, ucHeap',heap_high_water=None,whole_image_sha256=report['image']['sha256'])
def main():
    base=get(D/'rebuild.json');r=get(G/'integration.json')
    assert r['core_patch_sha256']==sha(G/'contact-review.patch') and r['patch_sha256']==sha(G/'REF-observe-review.patch')
    a,b=mem(base),mem(r);q={'original':a,'observer_candidate':b,'old_info_matches':base['matches_previously_built_byte_for_byte']}
    q.update({k+'_delta':b[k]-a[k]for k in ('FLASH_bytes','RAM_bytes')})
    assert q['FLASH_bytes_delta']==r['delta_bytes_from_observer'] and q['RAM_bytes_delta']==16
    manual=get(D/'evidence.json');assert manual['can_manuals']['2025']['pages_for']['38H']==[]and manual['can_manuals']['2026']['pages_for']['38H']==[40]
    q['board_assets']=[]
    for i,note in [(0,'CAN V1.0 front and back'),(4,'Product parameters, not CAN refresh'),(5,'CAN multiaxis diagram'),(8,'CAN MT sample, coil loop')]:
        f=V/f'skudoc_{i}.webp';refs=get(V/'skudoc_urls.json')
        q['board_assets'].append(dict(note=note,url=refs[f.name],sha256=sha(f)))
    q['source_limit']='Public product pictures on a separate listing. They do not identify a Taobao shipment.'
    mech=P/'standard_shaft/output';spec=(mech/'双短轨-试配清单.csv').read_text('utf-8-sig');assert '原模数 0.6、20 齿'in spec
    checks=get(mech/'checks.json');c=checks['clearance'];m=get(P/'simulation/results/electronics.json')['sense']
    q['pinion']={'module_mm':0.6,'teeth':20,'pitch_radius_mm':.6*20/2}
    radius=q['pinion']['pitch_radius_mm'];turn=4*math.pi*radius
    assert abs(m['travel_per_turn_mm']-turn)<1e-6
    assert abs(c['min_flat_geometric_envelope_at_L21']-9.938)<.001
    q['drive']={'mm_per_rev':turn,'mm_per_tick':turn/16384,'tolerance_38_ticks_mm':turn*38/16384,'fine_64_ticks_mm':turn*64/16384,
         'normal_240_ticks_mm':turn*240/16384,'hold_deadline_ms':1500,'true_force_or_mass_rating':None}
    q['geometry']={k:c[k]for k in ['shaft_plane_to_grub','min_flat_geometric_envelope_at_L21','TCP_origin_to_tip_mm']}
    q['geometry']['sweep_positions']=len(c['sweep']);q['geometry']['mesh_steps']=checks['tooth_check']['mesh_steps']
    assert not any(x['hits']for x in c['sweep'].values())
    results=[]
    for grams,mu,eff,acc,margin in itertools.product([20,50,100,150,200,250,300,500],[.2,.3,.4,.5,.6],[.6,.7,.8,.9],[0.,2.],[1.5,2.]):
        F=grams/1000*(9.80665+acc)*margin/(2*mu)
        torque=2*F*radius/eff
        # Invert using virtual work in SI. Valid only for a centered, purely vertical load.
        assert abs(torque*.001*eff*mu/(radius*.001*(9.80665+acc)*margin)*1000-grams)<1e-8
        results.append([grams,mu,eff,acc,margin,round(F,5),round(torque,5)])
    with (D/'双齿条夹持需求.csv').open('w',encoding='utf-8-sig',newline='')as f:
        w=csv.writer(f);w.writerow(['假设工件质量_g','假设静摩擦系数','假设有效效率','上行加速度_m_s2','假设设计系数','每侧所需正压力_N','所需持续轴端转矩_mN_m']);w.writerows(results)
    q['grip_cases']=len(results)
    q['example']=[r for r in results if r[0]in(50,100,200)and r[1]==.4 and r[2]==.8 and r[4]==2]
    q['nominal_mechanical_equation']='N_per_finger=S*m*(g+a)/(2*mu), T_mNm=2*N_per_finger*6mm/eff, no offset moment'
    q['limits']='No measured friction, motor torque, deflection, load rating, thermal limit, payload or safe operating profile.'
    write(D/'engineering.json',q)
    print(q['example'],q['geometry'],q['drive'])
if __name__=='__main__':main()
